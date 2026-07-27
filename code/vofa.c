#include "vofa.h"
#include "MPU6050.h"
#include "PID.h"
#include "zf_driver_delay.h"
#include "track.h"
#include "zf_device_gs08ra.h"
#include "BMI088.h"

volatile int eL=0;
volatile int eR=0;
volatile float roll = 0.0f;
volatile float pitch =0.0f;
volatile float yaw = 0.0f;
volatile float gyro_x = 0.0f;
int err = 20;

void show()
{
    printf("%.2f,%.2f,%d\n", eL_f, eR_f, bas);
}
/**
 * @brief  1ms 定时器回调（PIT_TIM_G7）
 * @note   以 1000Hz 触发，与 MPU6050 采样率一致
 *         仅做 I2C 读取，无浮点运算，耗时约 200µs
 *         读完后置 g_mpu_buf.ready = 1，供 10ms 回调消费
 */
void my_1ms_mpu_cb(uint32_t state, void *ptr)
{
    float p, r, y;                      // 普通局部变量，避免 volatile 传参警告

    BMI088_AttitudeUpdate(0.005f);      // 5ms 更新一次姿态
    BMI088_GetAttitude(&p, &r, &y);     // 取到局部变量
    pitch = p;                          // 再写回 volatile 全局变量
    roll  = r;
    yaw   = y;

	  gs08ra_scan_read_it();
		speed_cal();
}



volatile float eL_f = 0.0f;
volatile float eR_f = 0.0f;



void my_10ms_timer_cb(uint32_t state, void *ptr)
{
    /* 读取转速并扣除零偏 */
    eL_f =  motor_get_speed_rpm(MOTOR_LEFT) ;
    eR_f = -motor_get_speed_rpm(MOTOR_RIGHT);

	pos_cal();
	turn_cal();
}