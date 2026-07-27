/*********************************************************************************************************************
* MSPM0G3507 Opensource Library 即（MSPM0G3507 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 MSPM0G3507 开源库的一部分
*
* MSPM0G3507 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          Motor
* 公司名称          成都逐飞科技有限公司
* 适用平台          MSPM0G3507
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2025-06-26        SeekFree            520减速电机 + TB6612FNG 驱动
*********************************************************************************************************************/
/********************************************************************************************************************
* 接线定义：
*                  ------------------------------------
*                  TB6612FNG 引脚       MSPM0G3507 引脚
*                  PWMA                 MOTOR_PWMA_PIN    (A0)
*                  PWMB                 MOTOR_PWMB_PIN    (A1)
*                  AIN1                 MOTOR_AIN1_PIN    (A17)
*                  AIN2                 MOTOR_AIN2_PIN    (A16)
*                  BIN1                 MOTOR_BIN1_PIN    (B4)
*                  BIN2                 MOTOR_BIN2_PIN    (B1)
*                  STBY                 上拉到 3V3 (硬件)
*                  ------------------------------------
*                  左编码器 A 相         MOTOR_L_ENCA_PIN  (A12)
*                  左编码器 B 相         MOTOR_L_ENCB_PIN  (A13)
*                  右编码器 A 相         MOTOR_R_ENCA_PIN  (B22)
*                  右编码器 B 相         MOTOR_R_ENCB_PIN  (B23)
*                  ------------------------------------
********************************************************************************************************************/

#ifndef __MOTOR_H
#define __MOTOR_H

#include "zf_common_typedef.h"
#include "zf_driver_gpio.h"
#include "zf_driver_pwm.h"
#include "zf_driver_exti.h"
#include "zf_driver_pit.h"

/* ========================== 引脚配置（可修改）=============================== */

/* ---- TB6612FNG 控制引脚 ---- */
#define MOTOR_PWMA_PIN          ( A0  )     /**< A 通道 PWM (左电机)    */
#define MOTOR_PWMB_PIN          ( A1  )     /**< B 通道 PWM (右电机)    */
#define MOTOR_AIN1_PIN          ( A17 )     /**< A 通道方向控制 1       */
#define MOTOR_AIN2_PIN          ( A16 )     /**< A 通道方向控制 2       */
#define MOTOR_BIN1_PIN          ( B4  )     /**< B 通道方向控制 1       */
#define MOTOR_BIN2_PIN          ( B1  )     /**< B 通道方向控制 2       */

/* ---- 编码器引脚 ---- */
#define MOTOR_L_ENCA_PIN        ( A12 )     /**< 左编码器 A 相          */
#define MOTOR_L_ENCB_PIN        ( A13 )     /**< 左编码器 B 相          */
#define MOTOR_R_ENCA_PIN        ( B22 )     /**< 右编码器 A 相          */
#define MOTOR_R_ENCB_PIN        ( B23 )     /**< 右编码器 B 相          */

/* ---- PWM 通道枚举（与引脚对应）---- */
#define MOTOR_PWMA_CHANNEL      PWM_TIM_A0_CH0_A0   /**< PA0: TIMA0 CH0 */
#define MOTOR_PWMB_CHANNEL      PWM_TIM_A0_CH1_A1   /**< PA1: TIMA0 CH1 */

/* ========================== 电机参数宏 ==================================== */

#define MOTOR_PWM_MAX               ( 1000 )    /**< PWM 满占空比 (用户侧)  */
#define MOTOR_GEAR_RATIO            ( 30   )    /**< 减速比                 */
#define MOTOR_WHEEL_DIAMETER_MM     ( 65.0f)    /**< 轮胎直径 (mm)          */
#define MOTOR_ENCODER_PPR           ( 11   )    /**< 编码器每转脉冲数        */
#define MOTOR_PWM_FREQ              ( 20000)    /**< PWM 频率 (Hz)          */
#define MOTOR_SPEED_SAMPLE_MS       ( 10   )    /**< 速度采样周期 (ms)      */

/* 预计算常数：m/s = delta * MOTOR_SPEED_COEFF */
#define MOTOR_COUNTS_PER_REV        (MOTOR_ENCODER_PPR * 4)                        /**< 4x 解码后每转计数值  */
#define MOTOR_SPEED_COEFF_MS        (MOTOR_WHEEL_DIAMETER_MM * 3.14159265f         \
                                     / MOTOR_COUNTS_PER_REV / MOTOR_GEAR_RATIO     \
                                     * 1000.0f / MOTOR_SPEED_SAMPLE_MS / 1000.0f)  /**< count→m/s 系数       */
#define MOTOR_SPEED_COEFF_RPM       (60000.0f / MOTOR_COUNTS_PER_REV               \
                                     / MOTOR_GEAR_RATIO                            \
                                     / MOTOR_SPEED_SAMPLE_MS)                      /**< count→rpm 系数       */

/* ========================== 枚举定义 ====================================== */

/** @brief 电机编号 */
typedef enum {
    MOTOR_LEFT  = 0,    /**< 左电机 (TB6612 A 通道) */
    MOTOR_RIGHT = 1,    /**< 右电机 (TB6612 B 通道) */
    MOTOR_NUM   = 2,
} motor_index_enum;

/** @brief 电机型号（空载转速不同）*/
typedef enum {
    MOTOR_320RPM = 0,   /**< 空载转速 320 rpm */
    MOTOR_333RPM = 1,   /**< 空载转速 333 rpm */
} motor_type_enum;

/** @brief 电机运转方向 */
typedef enum {
    MOTOR_CW    = 0,    /**< 正转 (CW)    */
    MOTOR_CCW   = 1,    /**< 反转 (CCW)   */
    MOTOR_BRAKE = 2,    /**< 短路刹车     */
    MOTOR_STOP  = 3,    /**< 惰行停止     */
} motor_direction_enum;

/** @brief 编码器通道标识（用于中断回调识别）*/
typedef enum {
    ENCODER_CH_A = 0,   /**< A 相 */
    ENCODER_CH_B = 1,   /**< B 相 */
} encoder_channel_enum;

/* ========================== 结构体定义 ==================================== */

/** @brief 编码器引脚信息（传递给 EXTI 回调）*/
typedef struct {
    motor_index_enum    motor;      /**< 所属电机编号      */
    encoder_channel_enum channel;   /**< A 相 还是 B 相    */
} encoder_pin_info_t;

/** @brief 电机运行状态 */
typedef struct {
    int32_t     encoder_count;      /**< 编码器累积计数值 (ISR 更新)     */
    int32_t     encoder_last;       /**< 上一次采样时的计数值             */
    int32_t     encoder_delta;      /**< 两次采样间的计数差               */
    float       speed_rpm;          /**< 输出轴转速 (rpm)                 */
    float       speed_ms;           /**< 轮子线速度 (m/s)                 */
    uint16_t    pwm_duty;           /**< 当前 PWM 占空比 (0~1000)        */
    uint16_t    no_load_rpm;        /**< 空载转速 (根据型号设定)           */
} motor_state_t;

/* ========================== API 函数声明 =================================== */

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      电机初始化
// 参数说明      motor_index     电机编号 (MOTOR_LEFT / MOTOR_RIGHT)
// 参数说明      motor_type      电机型号 (MOTOR_320RPM / MOTOR_333RPM)
// 返回参数      void
// 使用示例      motor_init(MOTOR_LEFT, MOTOR_320RPM);
// 备注信息      每个电机需单独调用一次初始化
//              首次调用时会初始化编码器 EXTI 和 PIT 速度采样定时器
//-------------------------------------------------------------------------------------------------------------------
void motor_init(motor_index_enum motor_index, motor_type_enum motor_type);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      设置电机 PWM 占空比
// 参数说明      motor_index     电机编号 (MOTOR_LEFT / MOTOR_RIGHT)
// 参数说明      duty            占空比 (0 ~ MOTOR_PWM_MAX=1000)
// 返回参数      void
// 使用示例      motor_set_duty(MOTOR_LEFT, 500);  // 50% 占空比
// 备注信息      内部自动将 0~1000 映射到库的 0~PWM_DUTY_MAX
//-------------------------------------------------------------------------------------------------------------------
void motor_set_duty(motor_index_enum motor_index, uint16_t duty);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      设置电机运转方向/模式
// 参数说明      motor_index     电机编号 (MOTOR_LEFT / MOTOR_RIGHT)
// 参数说明      dir             方向 (MOTOR_CW / MOTOR_CCW / MOTOR_BRAKE / MOTOR_STOP)
// 返回参数      void
// 使用示例      motor_set_direction(MOTOR_LEFT, MOTOR_CW);
// 备注信息      基于 TB6612FNG H-SW 模式真值表控制 IN1/IN2
//-------------------------------------------------------------------------------------------------------------------
void motor_set_direction(motor_index_enum motor_index, motor_direction_enum dir);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      读取编码器原始累积计数值
// 参数说明      motor_index     电机编号 (MOTOR_LEFT / MOTOR_RIGHT)
// 返回参数      int32_t         编码器累积计数值 (4x 解码)
// 使用示例      raw = motor_get_encoder_raw(MOTOR_LEFT);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
int32_t motor_get_encoder_raw(motor_index_enum motor_index);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      读取电机输出轴转速 (rpm)
// 参数说明      motor_index     电机编号 (MOTOR_LEFT / MOTOR_RIGHT)
// 返回参数      float           输出轴转速 (rpm)
// 使用示例      rpm = motor_get_speed_rpm(MOTOR_LEFT);
// 备注信息      由 PIT 定时器周期性更新，读取的是最近一次采样的计算结果
//-------------------------------------------------------------------------------------------------------------------
float motor_get_speed_rpm(motor_index_enum motor_index);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      读取轮子线速度 (m/s)
// 参数说明      motor_index     电机编号 (MOTOR_LEFT / MOTOR_RIGHT)
// 返回参数      float           线速度 (m/s)
// 使用示例      ms = motor_get_speed_ms(MOTOR_LEFT);
// 备注信息      由 PIT 定时器周期性更新，读取的是最近一次采样的计算结果
//-------------------------------------------------------------------------------------------------------------------
float motor_get_speed_ms(motor_index_enum motor_index);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介      速度更新函数 (在 PIT 中断回调中调用)
// 参数说明      state           定时器状态 (PIT 回调参数，未使用)
// 参数说明      ptr             用户参数指针 (未使用)
// 返回参数      void
// 使用示例      pit_ms_init(PIT_TIM_G12, MOTOR_SPEED_SAMPLE_MS, motor_speed_update, NULL);
// 备注信息     内部函数，由 PIT 中断自动调用，每 MOTOR_SPEED_SAMPLE_MS 毫秒执行一次
//-------------------------------------------------------------------------------------------------------------------
void motor_speed_update(uint32_t state, void *ptr);

/* ========================== 简化接口 ======================================== */
// Load:  正值正转，负值反转，范围 -MOTOR_PWM_MAX ~ +MOTOR_PWM_MAX
// Limit: 输出限幅
// Stop:  倾角超出 range 时停车，返回 1 表示已触发
void    Load (int motor1, int motor2);
void    Limit(int *motorA, int *motorB);
uint8_t Stop (float angle, float med, float range);

#endif /* __MOTOR_H */