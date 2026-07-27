/*********************************************************************************************************************
* 文件名称          MPU6050
* 适用平台          MSPM0G3507
*
* 接线定义：
*   SCL → B02 (软件 I2C)
*   SDA → B03 (软件 I2C)
*   AD0 → GND (地址 0x68)
*
* 架构：
*   1ms  PIT → MPU6050_ReadRawIT()       仅 I2C 读原始数据，存入 g_mpu_buf
*   10ms PIT → MPU6050_UpdateAttitude()  从缓冲区取数做互补滤波，无 I2C 等待
*********************************************************************************************************************/

#include "MPU6050.h"
#include "zf_driver_delay.h"

#define YAW_SCALE 0.5172f;

/* ========================== 全局变量定义 ==================================== */
soft_iic_info_struct        mpu6050_iic;
volatile mpu6050_attitude_t g_attitude = {0.0f, 0.0f, 0.0f};
volatile mpu6050_raw_buf_t  g_mpu_buf  = {{0}, {0}, 0};

static uint8_t g_init_done = 0;   /* 首帧初始化标志 */

/* 零偏（Calibrate 后生效，单位：°/s 和 g）*/
static float g_gyro_offset[3]  = {-3.0f, 0.0f, 0.0f};
static float g_accel_offset[3] = {0.0f, 0.0f, 0.0f};

/* ========================== 寄存器操作 ====================================== */

void MPU6050_WriteReg(uint8_t reg, uint8_t data)
{
    soft_iic_write_8bit_register(&mpu6050_iic, reg, data);
}

uint8_t MPU6050_ReadReg(uint8_t reg)
{
    return soft_iic_read_8bit_register(&mpu6050_iic, reg);
}

void MPU6050_ReadMulti(uint8_t reg, uint8_t *buf, uint8_t len)
{
    soft_iic_read_8bit_registers(&mpu6050_iic, reg, buf, len);
}

/* ========================== 原始数据读取（保留供调试用）===================== */

void MPU6050_ReadAll(int16_t *accel, int16_t *gyro)
{
    uint8_t buf[14];
    MPU6050_ReadMulti(MPU6050_ACCEL_XOUT_H, buf, 14);
    accel[0] = (int16_t)((buf[0]  << 8) | buf[1]);
    accel[1] = (int16_t)((buf[2]  << 8) | buf[3]);
    accel[2] = (int16_t)((buf[4]  << 8) | buf[5]);
    gyro[0]  = (int16_t)((buf[8]  << 8) | buf[9]);
    gyro[1]  = (int16_t)((buf[10] << 8) | buf[11]);
    gyro[2]  = (int16_t)((buf[12] << 8) | buf[13]);
}

/* ========================== 非阻塞读取（1ms PIT 调用）======================= */

/**
 * @brief  在 1ms 定时中断 my_1ms_mpu_cb() 中调用
 *         只做 I2C 读，无浮点，耗时约 200µs
 */
void MPU6050_ReadRawIT(void)
{
    uint8_t buf[14];
    MPU6050_ReadMulti(MPU6050_ACCEL_XOUT_H, buf, 14);

    /* 先写数据，最后置 ready，保证读端看到完整数据 */
    g_mpu_buf.accel[0] = (int16_t)((buf[0]  << 8) | buf[1]);
    g_mpu_buf.accel[1] = (int16_t)((buf[2]  << 8) | buf[3]);
    g_mpu_buf.accel[2] = (int16_t)((buf[4]  << 8) | buf[5]);
    g_mpu_buf.gyro[0]  = (int16_t)((buf[8]  << 8) | buf[9]);
    g_mpu_buf.gyro[1]  = (int16_t)((buf[10] << 8) | buf[11]);
    g_mpu_buf.gyro[2]  = (int16_t)((buf[12] << 8) | buf[13]);
    g_mpu_buf.ready    = 1;
}

/* ========================== 初始化 ========================================== */

/**
 * @retval 0 成功，1 WHO_AM_I 校验失败
 */
uint8_t MPU6050_Init(void)
{
    soft_iic_init(&mpu6050_iic, MPU6050_ADDR, MPU6050_IIC_DELAY,
                  MPU6050_SCL_PIN, MPU6050_SDA_PIN);
    system_delay_ms(100);

    if (MPU6050_ReadReg(MPU6050_WHO_AM_I) != 0x68) {
        return 1;
    }

    MPU6050_WriteReg(MPU6050_PWR_MGMT_1,  0x01);   /* 唤醒，陀螺 X 轴时钟     */
    system_delay_ms(10);
    MPU6050_WriteReg(MPU6050_SMPLRT_DIV,  0x01);   /* 采样率 1000Hz            */
    MPU6050_WriteReg(MPU6050_CONFIG,       0x01);   /*               */
    MPU6050_WriteReg(MPU6050_GYRO_CONFIG,  MPU6050_GYRO_FS_500);   /* ±500°/s  */
    MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, MPU6050_ACCEL_FS_2G);   /* ±2g      */

    g_attitude.roll  = 0.0f;
    g_attitude.pitch = 0.0f;
    g_attitude.yaw   = 0.0f;
    g_mpu_buf.ready  = 0;
    g_init_done      = 0;

    return 0;
}

/* ========================== 互补滤波姿态解算（10ms PIT 调用）================ */

/**
 * @brief  最简互补滤波
 * @param  dt  采样周期（秒），10ms 回调传 0.01f
 *
 *   Roll  = α*(Roll  + Gx*dt) + (1-α)*atan2(Ay, Az)
 *   Pitch = α*(Pitch + Gy*dt) + (1-α)*atan2(-Ax, √(Ay²+Az²))
 *   Yaw   = Yaw + Gz*dt   （纯陀螺积分）
 *
 *   α = MPU6050_COMP_ALPHA = 0.98
 *   α 越大越信任陀螺（动态好），越小越信任加速度计（静态稳）
 */
void MPU6050_UpdateAttitude(float dt)
{
    float ax, ay, az, gx, gy, gz;
    float roll_acc, pitch_acc;

    if (!g_mpu_buf.ready) { return; }   /* 无新数据则跳过 */

    /* 换算为物理量并扣除零偏（±500°/s，±2g）*/
    ax = g_mpu_buf.accel[0] / 16384.0f - g_accel_offset[0];
    ay = g_mpu_buf.accel[1] / 16384.0f - g_accel_offset[1];
    az = g_mpu_buf.accel[2] / 16384.0f - g_accel_offset[2];
    gx = g_mpu_buf.gyro[0]  / 65.5f    - g_gyro_offset[0];
    gy = g_mpu_buf.gyro[1]  / 65.5f    - g_gyro_offset[1];
    gz = g_mpu_buf.gyro[2]  / 65.5f    - g_gyro_offset[2];
    g_mpu_buf.ready = 0;                  /* 标记已消费 */

    /* 加速度计解算倾角 */
    roll_acc  = atan2f(ay, az) * 57.2957795f;
    pitch_acc = atan2f(-ax, sqrtf(ay*ay + az*az)) * 57.2957795f;

    /* 首帧：直接用加速度计初始化，避免从 0 跳变 */
    if (!g_init_done) {
        g_attitude.roll  = roll_acc;
        g_attitude.pitch = pitch_acc;
        g_attitude.yaw   = 0.0f;
        g_init_done = 1;
        return;
    }

    /* 互补滤波 */
    g_attitude.roll  = 0.98f * (g_attitude.roll  + gx * dt) + 0.02f * roll_acc;
    g_attitude.pitch = 0.98f * (g_attitude.pitch + gy * dt) + 0.02f * pitch_acc;
    g_attitude.yaw  += gz * dt*YAW_SCALE;

    /* Yaw 归一化到 [-180, +180] */
    if      (g_attitude.yaw >  180.0f) { g_attitude.yaw -= 360.0f; }
    else if (g_attitude.yaw < -180.0f) { g_attitude.yaw += 360.0f; }
}

/* ========================== 读取姿态角 ====================================== */

void MPU6050_GetAttitude(float *roll, float *pitch, float *yaw)
{
    if (roll)  { *roll  = g_attitude.roll;  }
    if (pitch) { *pitch = g_attitude.pitch; }
    if (yaw)   { *yaw   = g_attitude.yaw;   }
}

void MPU6050_ResetYaw(void)
{
    g_attitude.yaw = 0.0f;
}

/* ========================== 零偏校准 ======================================== */

/**
 * @brief  静止水平放置后调用，采集 samples 帧取均值作为零偏
 * @param  samples  采样次数，建议 200~500
 */
void MPU6050_Calibrate(uint16_t samples)
{
    int32_t  gyro_sum[3]  = {0, 0, 0};
    int32_t  accel_sum[3] = {0, 0, 0};
    int16_t  accel_raw[3], gyro_raw[3];
    uint16_t i;

    if (samples == 0) { return; }

    /* 丢弃前 10 帧，等待传感器稳定 */
    for (i = 0; i < 10; i++) {
        MPU6050_ReadAll(accel_raw, gyro_raw);
        system_delay_ms(2);
    }

    for (i = 0; i < samples; i++) {
        MPU6050_ReadAll(accel_raw, gyro_raw);
        accel_sum[0] += accel_raw[0];
        accel_sum[1] += accel_raw[1];
        accel_sum[2] += accel_raw[2];
        gyro_sum[0]  += gyro_raw[0];
        gyro_sum[1]  += gyro_raw[1];
        gyro_sum[2]  += gyro_raw[2];
        system_delay_ms(2);
    }

    /* 陀螺仪零偏（°/s）*/
    g_gyro_offset[0] = (gyro_sum[0] / (int32_t)samples) / 65.5f ;
    g_gyro_offset[1] = (gyro_sum[1] / (int32_t)samples) / 65.5f;
    g_gyro_offset[2] = (gyro_sum[2] / (int32_t)samples) / 65.5f;

    /* 加速度计零偏（水平时 az ≈ +1g，其余轴 ≈ 0）*/
    g_accel_offset[0] = (accel_sum[0] / (int32_t)samples) / 16384.0f;
    g_accel_offset[1] = (accel_sum[1] / (int32_t)samples) / 16384.0f;
    g_accel_offset[2] = (accel_sum[2] / (int32_t)samples) / 16384.0f - 1.0f;

    /* 重置首帧标志，让姿态角重新用校准后的加速度计初始化 */
    g_init_done     = 0;
    g_mpu_buf.ready = 0;
}

/**
 * @brief  清零所有零偏
 */
void MPU6050_ResetCalibration(void)
{
    g_gyro_offset[0]  = 0.0f; g_gyro_offset[1]  = 0.0f; g_gyro_offset[2]  = 0.0f;
    g_accel_offset[0] = 0.0f; g_accel_offset[1] = 0.0f; g_accel_offset[2] = 0.0f;
    g_init_done = 0;
}
