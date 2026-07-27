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
* 文件名称          BMI088
* 公司名称          成都逐飞科技有限公司
* 适用平台          MSPM0G3507
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2026-07-22        -                   基于 MPU6050 封装风格 移植 (硬件 SPI 双片选)
*********************************************************************************************************************/
/********************************************************************************************************************
* 接线定义：
*                  ------------------------------------
*                  模块管脚            单片机管脚
*                  SCK / SCL           查看 BMI088.h 中 BMI088_SPI_SCK_PIN  宏定义  (B18)
*                  MOSI / SDA / SDI    查看 BMI088.h 中 BMI088_SPI_MOSI_PIN 宏定义  (A14)
*                  MISO / SDO          查看 BMI088.h 中 BMI088_SPI_MISO_PIN 宏定义  (B19)
*                  CSB1 (加速度计片选) 查看 BMI088.h 中 BMI088_CSB1_PIN     宏定义  (A02)
*                  CSB2 (陀螺仪片选)   查看 BMI088.h 中 BMI088_CSB2_PIN     宏定义  (B00)
*                  VCC                 3.3V电源
*                  GND                 电源地
*                  ------------------------------------
* 说明：BMI088 内部为加速度计、陀螺仪两颗独立芯片，共用一条 SPI 总线，各自拥有独立片选。
*       加速度计的 SPI 读时序在地址字节后会多返回 1 个 dummy 字节，陀螺仪则没有，本驱动已处理。
********************************************************************************************************************/

#ifndef __BMI088_H
#define __BMI088_H

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"

/* ========================== 硬件 SPI 引脚 / 参数配置 ======================== */
#define BMI088_SPI_INDEX        ( SPI_0            )                         // 使用 SPI0
#define BMI088_SPI_SCK_PIN      ( SPI0_SCK_B18     )                         // SCK  引脚 B18
#define BMI088_SPI_MOSI_PIN     ( SPI0_MOSI_A14    )                         // MOSI 引脚 A14
#define BMI088_SPI_MISO_PIN     ( SPI0_MISO_B19    )                         // MISO 引脚 B19
#define BMI088_CSB1_PIN         ( A2               )                         // 加速度计片选 CSB1 (GPIO 手动控制)
#define BMI088_CSB2_PIN         ( B0               )                         // 陀螺仪片选   CSB2 (GPIO 手动控制)
#define BMI088_SPI_SPEED        ( 10 * 1000 * 1000 )                         // SPI 时钟, BMI088 最高 10MHz, 连线较长时可适当降低
#define BMI088_COM_WAIT_MS      ( 50               )                         // 上电稳定等待时间 (ms)

/* ========================== 加速度计寄存器 ================================== */
#define BMI088_ACC_CHIP_ID          0x00        /**< 加速度计 ID 寄存器 上电默认 0x1E */
#define BMI088_ACC_ERR_REG          0x02
#define BMI088_ACC_STATUS           0x03
#define BMI088_ACC_X_LSB            0x12        /**< 加速度数据起始 (连续 6 字节 LSB 在前) */
#define BMI088_ACC_X_MSB            0x13
#define BMI088_ACC_Y_LSB            0x14
#define BMI088_ACC_Y_MSB            0x15
#define BMI088_ACC_Z_LSB            0x16
#define BMI088_ACC_Z_MSB            0x17
#define BMI088_ACC_INT_STAT_1       0x1D
#define BMI088_ACC_TEMP_MSB         0x22        /**< 温度数据高字节 */
#define BMI088_ACC_TEMP_LSB         0x23        /**< 温度数据低字节 */
#define BMI088_ACC_CONF             0x40        /**< ODR / 带宽配置 */
#define BMI088_ACC_RANGE            0x41        /**< 量程配置 */
#define BMI088_ACC_INT1_IO_CTRL     0x53
#define BMI088_ACC_INT_MAP_DATA     0x58
#define BMI088_ACC_SELF_TEST        0x6D
#define BMI088_ACC_PWR_CONF         0x7C        /**< 电源配置 0x00=正常 0x03=挂起 */
#define BMI088_ACC_PWR_CTRL         0x7D        /**< 电源开关 0x04=开 0x00=关 */
#define BMI088_ACC_SOFTRESET        0x7E        /**< 软复位 写 0xB6 */

/* ========================== 陀螺仪寄存器 ==================================== */
#define BMI088_GYRO_CHIP_ID         0x00        /**< 陀螺仪 ID 寄存器 上电默认 0x0F */
#define BMI088_GYRO_RATE_X_LSB      0x02        /**< 角速度数据起始 (连续 6 字节 LSB 在前) */
#define BMI088_GYRO_RATE_X_MSB      0x03
#define BMI088_GYRO_RATE_Y_LSB      0x04
#define BMI088_GYRO_RATE_Y_MSB      0x05
#define BMI088_GYRO_RATE_Z_LSB      0x06
#define BMI088_GYRO_RATE_Z_MSB      0x07
#define BMI088_GYRO_INT_STAT_1      0x0A
#define BMI088_GYRO_RANGE           0x0F        /**< 量程配置 */
#define BMI088_GYRO_BANDWIDTH       0x10        /**< ODR / 带宽配置 */
#define BMI088_GYRO_LPM1            0x11        /**< 电源模式 0x00=正常 */
#define BMI088_GYRO_SOFTRESET       0x14        /**< 软复位 写 0xB6 */
#define BMI088_GYRO_INT_CTRL        0x15

/* ========================== 常量定义 ======================================== */
#define BMI088_ACC_CHIP_ID_VALUE    0x1E        /**< 加速度计 WHO_AM_I 期望值 */
#define BMI088_GYRO_CHIP_ID_VALUE   0x0F        /**< 陀螺仪   WHO_AM_I 期望值 */
#define BMI088_SOFTRESET_VALUE      0xB6        /**< 软复位命令 */

/* ---- 加速度计量程 (写入 ACC_RANGE) ---- */
#define BMI088_ACC_RANGE_3G         0x00
#define BMI088_ACC_RANGE_6G         0x01
#define BMI088_ACC_RANGE_12G        0x02
#define BMI088_ACC_RANGE_24G        0x03
/* ---- 加速度计灵敏度 LSB/g = 32768 / (2^(range+1) * 1.5) ---- */
#define BMI088_ACC_LSB_3G           10922.667f
#define BMI088_ACC_LSB_6G           5461.333f
#define BMI088_ACC_LSB_12G          2730.667f
#define BMI088_ACC_LSB_24G          1365.333f

/* ---- 加速度计 ODR / 带宽 (写入 ACC_CONF, bit[7:4]=带宽 bit[3:0]=ODR) ---- */
#define BMI088_ACC_BWP_OSR4         0x80
#define BMI088_ACC_BWP_OSR2         0x90
#define BMI088_ACC_BWP_NORMAL       0xA0
#define BMI088_ACC_ODR_12_5HZ       0x05
#define BMI088_ACC_ODR_25HZ         0x06
#define BMI088_ACC_ODR_50HZ         0x07
#define BMI088_ACC_ODR_100HZ        0x08
#define BMI088_ACC_ODR_200HZ        0x09
#define BMI088_ACC_ODR_400HZ        0x0A
#define BMI088_ACC_ODR_800HZ        0x0B
#define BMI088_ACC_ODR_1600HZ       0x0C

/* ---- 陀螺仪量程 (写入 GYRO_RANGE) ---- */
#define BMI088_GYRO_RANGE_2000      0x00
#define BMI088_GYRO_RANGE_1000      0x01
#define BMI088_GYRO_RANGE_500       0x02
#define BMI088_GYRO_RANGE_250       0x03
#define BMI088_GYRO_RANGE_125       0x04
/* ---- 陀螺仪灵敏度 LSB/(°/s) = 32768 / 量程 ---- */
#define BMI088_GYRO_LSB_2000        16.384f
#define BMI088_GYRO_LSB_1000        32.768f
#define BMI088_GYRO_LSB_500         65.536f
#define BMI088_GYRO_LSB_250         131.072f
#define BMI088_GYRO_LSB_125         262.144f

/* ---- 陀螺仪 ODR / 带宽 (写入 GYRO_BANDWIDTH) ---- */
#define BMI088_GYRO_ODR_2000_BW_532 0x00
#define BMI088_GYRO_ODR_2000_BW_230 0x01
#define BMI088_GYRO_ODR_1000_BW_116 0x02
#define BMI088_GYRO_ODR_400_BW_47   0x03
#define BMI088_GYRO_ODR_200_BW_23   0x04
#define BMI088_GYRO_ODR_100_BW_12   0x05
#define BMI088_GYRO_ODR_200_BW_64   0x06
#define BMI088_GYRO_ODR_100_BW_32   0x07

/* ========================== 用户默认配置 (可按需修改) ======================= */
#define BMI088_ACC_RANGE_SET        BMI088_ACC_RANGE_6G                      // 加速度计量程 ±6g
#define BMI088_ACC_LSB              BMI088_ACC_LSB_6G                        // 需与上面量程保持一致
#define BMI088_ACC_CONF_SET         ( BMI088_ACC_BWP_NORMAL | BMI088_ACC_ODR_200HZ )    // 正常带宽 + 200Hz ODR (0xA9)

#define BMI088_GYRO_RANGE_SET       BMI088_GYRO_RANGE_2000                   // 陀螺仪量程 ±2000°/s
#define BMI088_GYRO_LSB             BMI088_GYRO_LSB_2000                     // 需与上面量程保持一致
#define BMI088_GYRO_BW_SET          BMI088_GYRO_ODR_1000_BW_116              // 1000Hz ODR / 116Hz 带宽

#define BMI088_FILTER_FS            200.0f                                   // 低通滤波假定的采样率(Hz)，应与实际读取频率接近

/* ========================== API 函数声明 ==================================== */
/* ---- 初始化 (返回 0 成功, 1 陀螺仪通信失败, 2 加速度计通信失败) ---- */
uint8_t BMI088_Init(void);

/* ---- 寄存器操作层 ---- */
void    BMI088_Acc_WriteReg(uint8_t reg, uint8_t data);
uint8_t BMI088_Acc_ReadReg(uint8_t reg);
void    BMI088_Acc_ReadMulti(uint8_t reg, uint8_t *buf, uint8_t len);
void    BMI088_Gyro_WriteReg(uint8_t reg, uint8_t data);
uint8_t BMI088_Gyro_ReadReg(uint8_t reg);
void    BMI088_Gyro_ReadMulti(uint8_t reg, uint8_t *buf, uint8_t len);

/* ---- 原始数据读取 ---- */
void    BMI088_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az);
void    BMI088_ReadGyro(int16_t *gx, int16_t *gy, int16_t *gz);
void    BMI088_ReadAll(int16_t *accel, int16_t *gyro);

/* ---- 处理后数据 (物理量换算) ---- */
void    BMI088_GetAccel(float *ax, float *ay, float *az);       // 单位 g
void    BMI088_GetGyro(float *gx, float *gy, float *gz);        // 单位 °/s
float   BMI088_GetTemp(void);                                   // 单位 °C
void    BMI088_GetAll(float *accel, float *gyro, float *temp);  // temp 可传 NULL

/* ---- 零偏校准 / 低通滤波 ---- */
void    BMI088_Calibrate(uint16_t samples);
void    BMI088_ResetCalibration(void);
void    BMI088_SetFilterCutoff(float cutoff_hz);
void    BMI088_DisableFilter(void);
/* ========================== 姿态解算 (Mahony 互补滤波) ====================== */
/* 说明：BMI088 无磁力计，pitch/roll 由加速度计长期修正、陀螺仪短期跟随，
 *       yaw 仅靠陀螺仪积分，无绝对参考，会随时间缓慢漂移。            */

/* Mahony 滤波增益 (可按需调整：Kp 越大越信任加速度计，收敛快但抖动大) */
#define BMI088_AHRS_KP              ( 2.0f )                    /**< 比例增益 */
#define BMI088_AHRS_KI              ( 0.005f )                  /**< 积分增益 (补偿陀螺零漂) */

/* ---- 姿态角结构体 (单位：度) ---- */
typedef struct
{
    float pitch;                                               /**< 俯仰角 (绕 X 轴) */
    float roll;                                                /**< 横滚角 (绕 Y 轴) */
    float yaw;                                                 /**< 偏航角 (绕 Z 轴，仅陀螺积分) */
} bmi088_attitude_t;

/* ---- 姿态解算 API ---- */
void    BMI088_AttitudeInit(void);                             /**< 复位姿态 (四元数归零 + 积分清零) */
void    BMI088_AttitudeUpdate(float dt);                       /**< 姿态更新，dt 为距上次调用的时间(秒) */
void    BMI088_GetAttitude(float *pitch, float *roll, float *yaw);  /**< 读取当前姿态角 (度) */



#endif /* __BMI088_H */