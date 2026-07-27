/*********************************************************************************************************************
* 文件名称          MPU6050
* 适用平台          MSPM0G3507
*
* 接线定义：
*   SCL → B02 (软件 I2C)
*   SDA → B03 (软件 I2C)
*   AD0 → GND (地址 0x68)
*********************************************************************************************************************/

#ifndef __MPU6050_H
#define __MPU6050_H

#include "zf_common_typedef.h"
#include "zf_driver_soft_iic.h"
#include <math.h>

/* ========================== 软件 I2C 引脚配置 =============================== */
#define MPU6050_SCL_PIN         ( B2  )     /* SCL → B02                       */
#define MPU6050_SDA_PIN         ( B3  )     /* SDA → B03                       */
#define MPU6050_IIC_DELAY       ( 20  )     /* 数值越小速率越快                 */

/* ========================== I2C 地址 ======================================= */
#define MPU6050_ADDR            0x68        /* AD0 接 GND                      */

/* ========================== 寄存器地址 ====================================== */
#define MPU6050_SMPLRT_DIV      0x19
#define MPU6050_CONFIG          0x1A
#define MPU6050_GYRO_CONFIG     0x1B
#define MPU6050_ACCEL_CONFIG    0x1C
#define MPU6050_PWR_MGMT_1      0x6B
#define MPU6050_WHO_AM_I        0x75
#define MPU6050_ACCEL_XOUT_H    0x3B
#define MPU6050_TEMP_OUT_H      0x41
#define MPU6050_GYRO_XOUT_H     0x43

/* ========================== 量程配置值 ====================================== */
#define MPU6050_GYRO_FS_500     0x08    /* ±500°/s → 灵敏度 65.5  LSB/°/s    */
#define MPU6050_ACCEL_FS_2G     0x00    /* ±2g     → 灵敏度 16384 LSB/g      */

/* ========================== 姿态角结构体 ==================================== */
/**
 * Roll  (翻滚角) 绕 X 轴，向右倾为正
 * Pitch (俯仰角) 绕 Y 轴，前倾为正
 * Yaw   (偏航角) 绕 Z 轴，顺时针为正（纯陀螺积分，长期漂移）
 */
typedef struct {
    float roll;
    float pitch;
    float yaw;
} mpu6050_attitude_t;

/* ========================== 非阻塞原始缓冲区 ================================ */
/**
 * 1ms PIT 写入，10ms PIT 消费
 * ready: 1=有新数据  0=已被消费
 */
typedef struct {
    int16_t accel[3];   /* AX AY AZ 原始值 */
    int16_t gyro[3];    /* GX GY GZ 原始值 */
    uint8_t ready;
} mpu6050_raw_buf_t;

/* ========================== 全局变量声明 ==================================== */
extern soft_iic_info_struct        mpu6050_iic;
extern volatile mpu6050_attitude_t g_attitude;  /* 姿态角（°），10ms 刷新    */
extern volatile mpu6050_raw_buf_t  g_mpu_buf;   /* 原始缓冲，1ms 刷新        */

/* ========================== API ============================================= */
uint8_t MPU6050_Init(void);                          /* 初始化                */
void    MPU6050_ReadRawIT(void);                     /* 1ms 中断调用          */
void    MPU6050_UpdateAttitude(float dt);            /* 10ms 中断调用         */
void    MPU6050_GetAttitude(float *roll, float *pitch, float *yaw);
void    MPU6050_ResetYaw(void);

/* 零偏校准（静止水平放置后调用，samples 建议 200~500）*/
void    MPU6050_Calibrate(uint16_t samples);
void    MPU6050_ResetCalibration(void);

/* 寄存器 / 原始数据（调试用）*/
void    MPU6050_ReadAll(int16_t *accel, int16_t *gyro);
void    MPU6050_WriteReg(uint8_t reg, uint8_t data);
uint8_t MPU6050_ReadReg(uint8_t reg);
void    MPU6050_ReadMulti(uint8_t reg, uint8_t *buf, uint8_t len);

#endif /* __MPU6050_H */
