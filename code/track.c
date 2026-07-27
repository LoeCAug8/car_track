#include "track.h"
#include "PID.h"
#include "vofa.h"
#include "Motor.h"
#include "MPU6050.h"

volatile float pos_out =0;
volatile int bas = 60;
float out1,out2;

pid_t speedL;
pid_t speedR;
pid_t pos;
pid_t turn;


/* -------- 8通道权重（左→右 = -7 ~ +7）--------
 * 误差 > 0：线偏右，偏左，需右转
 * 误差 < 0：线偏左，偏右，需左转          */
static const int8_t WEIGHT[GS08A_CHANNEL_NUM] = {-7, -5, -3, -1, 1, 3, 5, 7};
static float g_last_error = 0;
static uint8_t  g_line_count = 0;        // 当前帧黑线通道数

/* ==================== 转弯状态 ==================== */
#define TURN_DONE_ERR   5.0f             // 角度误差<此值 → 转弯完成
uint8_t is_turning = 0;                  // 0=循迹  1=转弯中（标志位锁定状态）

/* ==================== 初始化 ==================== */
void track_init(void)
{
    gs08ra_init();
    gs08ra_set_threshold(50);  // 二值化阈值，环境光强时可适当调高
}

/* ==================== Step1: 计算偏差 ==================== */
static int16_t track_get_error(void)
{
    int16_t weighted_sum = 0;
//    uint8_t line_count   = 0;
	g_line_count=0;
//    gs08ra_scan_read();         // 读取8路原始值并完成归一化+二值化

    for (uint8_t i = 0; i < GS08A_CHANNEL_NUM; i++)
    {
        if (gs08ra_bin_val[i] == LINE_VAL)  // 该通道压到黑线
        {
            weighted_sum += WEIGHT[i];
            g_line_count++;
        }
    }

    /* 全部丢线：维持上次误差（防止原地乱转） */
    if (g_line_count == 0)
        return (int16_t)g_last_error;
	g_last_error = weighted_sum;
    return weighted_sum;
}


/* ==================== Step3: 差速输出 ==================== */
static float clamp(float val, float lo, float hi)
{
    if (val > hi) return hi;
    if (val < lo) return lo;
    return val;
}

/* ==================== 角度归一化到 [-180, +180] ==================== */
/* 解决 yaw 在 ±180° 边界跳变导致误差突变的问题 */
static float angle_wrap(float ang)
{
    while (ang >  180.0f) ang -= 360.0f;
    while (ang < -180.0f) ang += 360.0f;
    return ang;
}

/* 锁定的目标航向角（绝对值，不做归一化）。
 * turn_cal 检测到路口时写入，speed_cal / turn_cal 都基于它算环形误差。
 * 与 turn.target 分开：turn.target 只作 PID 的临时输入，不存航向 */
static float yaw_target = 0.0f;

/* ==================== 主循迹函数（while里调用）==================== */


void pos_cal()
{
	pos.target = 0;
	pos.now = track_get_error();
	
		
	pid_cal(&pos);
	pos.out=clamp(pos.out,-(float)150,(float)150);
	pos_out = pos.out;
	
	
}


void speed_cal()
{
	/* ============ 转弯模式：转向PID差速 ============ */
	if (is_turning)
	{
		/* ★ 关键：基于锁定的绝对航向 yaw_target 算环形误差，
		 *    归一化到[-180,180]，这样 yaw 跨±180°边界时误差不突变 */
		float err = angle_wrap(yaw_target - yaw);
		turn.target = err;   // 误差作为PID目标（临时输入）
		turn.now    = 0;     // now固定0，PID算的就是这个环形误差
		pid_cal(&turn);
		float turn_out = clamp(turn.out, -100.0f, 100.0f);

		/* 转向差速：以基础速度叠加转向量 */
		speedL.target = bas + turn_out;
		speedR.target = bas - turn_out;
	}
	/* ============ 循迹模式：位置PID差速 ============ */
	else
	{
		if      (pos.now > 0) { speedL.target = bas;           speedR.target = bas - pos_out; }
		else if (pos.now < 0) { speedL.target = bas + pos_out; speedR.target = bas;           }
		else                  { speedL.target = bas;           speedR.target = bas;           }
	}

	/* ============ 速度环（两种模式共用）============ */
	speedL.target = clamp(speedL.target, -150, 150);
	speedR.target = clamp(speedR.target, -150, 150);
	speedL.now = eL_f;
	speedR.now = eR_f;
	pid_cal(&speedL);
	pid_cal(&speedR);
	out1 = clamp(speedL.out, -800, 800);
	out2 = clamp(speedR.out, -800, 800);
	Load((int16_t)out1, (int16_t)out2);
}
/* ==================== 路口检测 + 转弯完成判断（10ms调用）====================

 * ========================================================================= */
void turn_cal(void)
{
	/* -------- 已在转弯：判断是否转到位 -------- */
	if (is_turning)
	{
		/* ★ 用归一化环形误差判断，绝不能用裸差值 */
		float err = angle_wrap(yaw_target - yaw);
		float abs_err = (err < 0) ? -err : err;
		if (abs_err < TURN_DONE_ERR)   // 转到位 → 退出转弯
		{
			is_turning = 0;
			g_last_error = 0;
		}
		return;   // 转弯期间不再检测新路口
	}

	/* -------- 循迹中：检测直角路口 -------- */
	/* 右转路口：右侧(6,7)有线，左侧(0,1,2)无线 */
	if (gs08ra_bin_val[0]==0 && gs08ra_bin_val[1]==0  &&
	    gs08ra_bin_val[6]==1 && gs08ra_bin_val[7]==1)
	{
		is_turning  = 1;
		yaw_target  = angle_wrap(yaw + 110.0f);   // ★ 锁定绝对目标航向并归一化
		turn.iout   = 0;  turn.out = 0;           // 清PID历史
		turn.error[0] = turn.error[1] = turn.error[2] = 0;
	}
	/* 左转路口：左侧(0,1)有线，右侧(5,6,7)无线 */
	else if ( gs08ra_bin_val[6]==0 && gs08ra_bin_val[7]==0 &&
	         gs08ra_bin_val[0]==1 && gs08ra_bin_val[1]==1)
	{
		is_turning  = 1;
		yaw_target  = angle_wrap(yaw - 100.0f);   // ★ 锁定绝对目标航向并归一化
		turn.iout   = 0;  turn.out = 0;
		turn.error[0] = turn.error[1] = turn.error[2] = 0;
	}
}