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

#include "Motor.h"

/* ========================== 内部常量 ======================================== */

/** @brief 电机空载转速表 (rpm)，按 motor_type_enum 索引 */
static const uint16_t g_no_load_rpm_table[] = {
    320,    /**< MOTOR_320RPM */
    333,    /**< MOTOR_333RPM */
};

/** @brief 各电机对应的 PWM 通道 */
static const pwm_channel_enum g_pwm_channels[MOTOR_NUM] = {
    MOTOR_PWMA_CHANNEL,     /**< MOTOR_LEFT  → TIMA0 CH0 (A0) */
    MOTOR_PWMB_CHANNEL,     /**< MOTOR_RIGHT → TIMA0 CH1 (A1) */
};

/** @brief 各电机对应的 IN1 引脚 */
static const gpio_pin_enum g_in1_pins[MOTOR_NUM] = {
    MOTOR_AIN1_PIN,         /**< MOTOR_LEFT  → A17 */
    MOTOR_BIN1_PIN,         /**< MOTOR_RIGHT → B4  */
};

/** @brief 各电机对应的 IN2 引脚 */
static const gpio_pin_enum g_in2_pins[MOTOR_NUM] = {
    MOTOR_AIN2_PIN,         /**< MOTOR_LEFT  → A16 */
    MOTOR_BIN2_PIN,         /**< MOTOR_RIGHT → B1  */
};

/** @brief 各电机编码器引脚 [MOTOR_NUM][2] = { {A, B}, {A, B} } */
static const gpio_pin_enum g_encoder_pins[MOTOR_NUM][2] = {
    { MOTOR_L_ENCA_PIN, MOTOR_L_ENCB_PIN },     /**< MOTOR_LEFT  */
    { MOTOR_R_ENCA_PIN, MOTOR_R_ENCB_PIN },     /**< MOTOR_RIGHT */
};

/* ========================== 静态全局变量 ==================================== */

/** @brief 编码器 EXTI 回调参数（4 路编码器各一个）*/
static encoder_pin_info_t g_encoder_info[4] = {
    { MOTOR_LEFT,  ENCODER_CH_A },      /**< L_ENCA (A12) */
    { MOTOR_LEFT,  ENCODER_CH_B },      /**< L_ENCB (A13) */
    { MOTOR_RIGHT, ENCODER_CH_A },      /**< R_ENCA (B22) */
    { MOTOR_RIGHT, ENCODER_CH_B },      /**< R_ENCB (B23) */
};

/** @brief 编码器 EXTI 引脚列表 */
static const gpio_pin_enum g_encoder_exti_pins[4] = {
    MOTOR_L_ENCA_PIN,                   /**< A12 */
    MOTOR_L_ENCB_PIN,                   /**< A13 */
    MOTOR_R_ENCA_PIN,                   /**< B22 */
    MOTOR_R_ENCB_PIN,                   /**< B23 */
};

/** @brief 电机状态数组 (volatile: encoder_count 在 ISR 中修改) */
static volatile motor_state_t g_motor_state[MOTOR_NUM];

/** @brief 是否已完成首次初始化 (PIT 只启动一次) */
static uint8_t g_motor_init_done = 0;

/* ========================== 编码器 EXTI 中断回调 ============================ */

/**
 * @brief  编码器正交解码 ISR
 * @param  state 触发边沿 (EXTI 回调参数)
 * @param  ptr   编码器引脚信息指针 (encoder_pin_info_t *)
 * @note   4x 解码算法：
 *         - A 相边沿: A==B → +1, A!=B → -1
 *         - B 相边沿: A==B → -1, A!=B → +1
 *         该算法等效于完整 4x 解码状态机，实现四倍频
 */
static void encoder_isr(uint32_t state, void *ptr)
{
    encoder_pin_info_t *info = (encoder_pin_info_t *)ptr;
    uint8_t motor  = (uint8_t)info->motor;
    uint8_t ch     = (uint8_t)info->channel;

    /* 读取当前 A / B 相电平 */
    uint8_t a = gpio_get_level(g_encoder_pins[motor][ENCODER_CH_A]);
    uint8_t b = gpio_get_level(g_encoder_pins[motor][ENCODER_CH_B]);

    /* 正交解码：根据触发通道决定 +/- 方向 */
    if (ch == ENCODER_CH_A)
    {
        /* A 相变化 */
        g_motor_state[motor].encoder_count += (a == b) ? 1 : -1;
    }
    else
    {
        /* B 相变化 */
        g_motor_state[motor].encoder_count += (a == b) ? -1 : 1;
    }
}

/* ========================== PIT 速度更新回调 ================================ */

/**
 * @brief  速度计算 PIT 回调
 * @param  state PIT 回调参数 (未使用)
 * @param  ptr   用户参数指针 (未使用)
 * @note   每 MOTOR_SPEED_SAMPLE_MS 毫秒执行一次，差分编码器计数值计算速度
 *         rpm = delta / (PPR*4) / gear_ratio * 60000 / SAMPLE_MS
 *         m/s = rpm * pi * wheel_diameter / 60000
 */
void motor_speed_update(uint32_t state, void *ptr)
{
    uint8_t i;

    for (i = 0; i < MOTOR_NUM; i++)
    {
        int32_t count;
        int32_t delta;

        /* 原子读取编码器计数值 (32-bit 读取在 Cortex-M0+ 上为原子操作) */
        count = g_motor_state[i].encoder_count;
        delta = count - g_motor_state[i].encoder_last;
        g_motor_state[i].encoder_last  = count;
        g_motor_state[i].encoder_delta = delta;

        /* 速度换算 */
        g_motor_state[i].speed_rpm = (float)delta * MOTOR_SPEED_COEFF_RPM;
        g_motor_state[i].speed_ms  = (float)delta * MOTOR_SPEED_COEFF_MS;
    }
}

/* ========================== 电机初始化 ====================================== */

/**
 * @brief  电机初始化
 * @param  motor_index 电机编号 (MOTOR_LEFT / MOTOR_RIGHT)
 * @param  motor_type  电机型号 (MOTOR_320RPM / MOTOR_333RPM)
 * @note   每个电机需单独调用一次。
 *         首次调用时同时初始化编码器 EXTI 中断和 PIT 速度采样定时器。
 *         PWM 频率 = MOTOR_PWM_FREQ (20kHz)，初始占空比 = 0。
 */
void motor_init(motor_index_enum motor_index, motor_type_enum motor_type)
{
    /* ---- 清零电机状态 ---- */
    g_motor_state[motor_index].encoder_count = 0;
    g_motor_state[motor_index].encoder_last  = 0;
    g_motor_state[motor_index].encoder_delta = 0;
    g_motor_state[motor_index].speed_rpm     = 0.0f;
    g_motor_state[motor_index].speed_ms      = 0.0f;
    g_motor_state[motor_index].pwm_duty      = 0;
    g_motor_state[motor_index].no_load_rpm   = g_no_load_rpm_table[motor_type];

    /* ---- 初始化 TB6612 控制 GPIO (推挽输出, 初始低电平 = 惰行停止) ---- */
    gpio_init(g_in1_pins[motor_index], GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(g_in2_pins[motor_index], GPO, GPIO_LOW, GPO_PUSH_PULL);

    /* ---- 初始化 PWM (频率 20kHz, 初始占空比 0) ---- */
    pwm_init(g_pwm_channels[motor_index], MOTOR_PWM_FREQ, 0);

    /* ======== 以下操作仅首次初始化时执行 ======== */
    if (g_motor_init_done)
    {
        return;
    }
    g_motor_init_done = 1;

    /* ---- 初始化 4 路编码器 EXTI 双边沿中断 ---- */
    {
        uint8_t i;
        for (i = 0; i < 4; i++)
        {
            /* 引脚配置为上拉输入 (编码器为开漏/推挽输出) */
            gpio_init(g_encoder_exti_pins[i], GPI, 0, GPI_PULL_UP);
            /* 注册双边沿中断，触发回调 encoder_isr */
            exti_init(g_encoder_exti_pins[i], EXTI_TRIGGER_BOTH,
                      encoder_isr, (void *)&g_encoder_info[i]);
        }
    }

    /* ---- 启动 PIT 速度采样定时器 ---- */
    pit_ms_init(PIT_TIM_G12, MOTOR_SPEED_SAMPLE_MS, motor_speed_update, NULL);
}

/* ========================== 电机控制 API ==================================== */

/**
 * @brief  设置电机 PWM 占空比
 * @param  motor_index 电机编号
 * @param  duty        占空比 (0 ~ MOTOR_PWM_MAX = 1000)
 * @note   内部线性映射到库的 0 ~ PWM_DUTY_MAX (10000)
 */
void motor_set_duty(motor_index_enum motor_index, uint16_t duty)
{
    if (duty > MOTOR_PWM_MAX)
    {
        duty = MOTOR_PWM_MAX;
    }

    g_motor_state[motor_index].pwm_duty = duty;

    /* 映射: duty(0~1000) → library_duty(0~10000) */
    pwm_set_duty(g_pwm_channels[motor_index], (uint32_t)duty * 10);
}

/* ========================== 简化接口 ======================================== */

/**
 * @brief  直接给有符号占空比驱动双电机（正转/反转自动判断）
 * @param  motor1  左电机占空比，范围 -MOTOR_PWM_MAX ~ +MOTOR_PWM_MAX
 * @param  motor2  右电机占空比，范围 -MOTOR_PWM_MAX ~ +MOTOR_PWM_MAX
 * @note   正值正转，负值反转，0 停止，无需手动设置方向
 */
void Load(int motor1, int motor2)
{
    /* 左电机 */
    if (motor1 > 0)
    {
        motor_set_direction(MOTOR_LEFT, MOTOR_CW);
        motor_set_duty(MOTOR_LEFT, (uint16_t)motor1);
    }
    else if (motor1 < 0)
    {
        motor_set_direction(MOTOR_LEFT, MOTOR_CCW);
        motor_set_duty(MOTOR_LEFT, (uint16_t)(-motor1));
    }
    else
    {
        motor_set_direction(MOTOR_LEFT, MOTOR_STOP);
        motor_set_duty(MOTOR_LEFT, 0);
    }

    /* 右电机 */
    if (motor2 > 0)
    {
        motor_set_direction(MOTOR_RIGHT, MOTOR_CW);
        motor_set_duty(MOTOR_RIGHT, (uint16_t)motor2);
    }
    else if (motor2 < 0)
    {
        motor_set_direction(MOTOR_RIGHT, MOTOR_CCW);
        motor_set_duty(MOTOR_RIGHT, (uint16_t)(-motor2));
    }
    else
    {
        motor_set_direction(MOTOR_RIGHT, MOTOR_STOP);
        motor_set_duty(MOTOR_RIGHT, 0);
    }
}

/**
 * @brief  输出限幅，防止超出电机最大占空比
 * @param  motorA  左电机输出指针
 * @param  motorB  右电机输出指针
 */
void Limit(int *motorA, int *motorB)
{
    if (*motorA >  MOTOR_PWM_MAX) { *motorA =  MOTOR_PWM_MAX; }
    if (*motorA < -MOTOR_PWM_MAX) { *motorA = -MOTOR_PWM_MAX; }
    if (*motorB >  MOTOR_PWM_MAX) { *motorB =  MOTOR_PWM_MAX; }
    if (*motorB < -MOTOR_PWM_MAX) { *motorB = -MOTOR_PWM_MAX; }
}

/**
 * @brief  倾角保护，超出安全角度立即停车
 * @param  angle    当前倾角（°）
 * @param  med      平衡角（°）
 * @param  range    安全范围（°），超出则停车，建议 30~45
 * @retval 1 = 已触发保护停车，0 = 正常
 */
uint8_t Stop(float angle, float med, float range)
{
    float diff = angle - med;
    if (diff < 0) { diff = -diff; }   /* 取绝对值 */

    if (diff > range)
    {
        Load(0, 0);
        return 1;
    }
    return 0;
}

/**
 * @brief  设置电机运转方向 / 模式
 * @param  motor_index 电机编号
 * @param  dir         方向 (MOTOR_CW / MOTOR_CCW / MOTOR_BRAKE / MOTOR_STOP)
 * @note   基于 TB6612FNG H-SW 模式真值表:
 *         CW:   IN1=H, IN2=L
 *         CCW:  IN1=L, IN2=H
 *         BRAKE:IN1=H, IN2=H (短路刹车)
 *         STOP: IN1=L, IN2=L (惰行停止 / 滑行)
 *         STBY 引脚在硬件上已上拉到 3V3，始终使能。
 */
void motor_set_direction(motor_index_enum motor_index, motor_direction_enum dir)
{
    gpio_pin_enum in1 = g_in1_pins[motor_index];
    gpio_pin_enum in2 = g_in2_pins[motor_index];

    switch (dir)
    {
    case MOTOR_CW:
        gpio_high(in1);
        gpio_low(in2);
        break;

    case MOTOR_CCW:
        gpio_low(in1);
        gpio_high(in2);
        break;

    case MOTOR_BRAKE:
        gpio_high(in1);
        gpio_high(in2);
        break;

    case MOTOR_STOP:
    default:
        gpio_low(in1);
        gpio_low(in2);
        break;
    }
}

/* ========================== 编码器 / 速度读取 API =========================== */

/**
 * @brief  读取编码器原始累积计数值 (4x 解码)
 * @param  motor_index 电机编号
 * @retval 编码器累积计数值
 */
int32_t motor_get_encoder_raw(motor_index_enum motor_index)
{
    return g_motor_state[motor_index].encoder_count;
}

/**
 * @brief  读取电机输出轴转速 (rpm)
 * @param  motor_index 电机编号
 * @retval 输出轴转速 (rpm)
 * @note   由 PIT 定时器每 MOTOR_SPEED_SAMPLE_MS ms 更新一次
 */
float motor_get_speed_rpm(motor_index_enum motor_index)
{
    return g_motor_state[motor_index].speed_rpm;
}

/**
 * @brief  读取轮子线速度 (m/s)
 * @param  motor_index 电机编号
 * @retval 线速度 (m/s)
 * @note   由 PIT 定时器每 MOTOR_SPEED_SAMPLE_MS ms 更新一次
 */
float motor_get_speed_ms(motor_index_enum motor_index)
{
    return g_motor_state[motor_index].speed_ms;
}