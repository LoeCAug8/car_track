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
*                  SCK                 查看 BMI088.h 中 BMI088_SPI_SCK_PIN  宏定义  (B18)
*                  MOSI                查看 BMI088.h 中 BMI088_SPI_MOSI_PIN 宏定义  (A14)
*                  MISO                查看 BMI088.h 中 BMI088_SPI_MISO_PIN 宏定义  (B19)
*                  CSB1                查看 BMI088.h 中 BMI088_CSB1_PIN     宏定义  (A02, 加速度计片选)
*                  CSB2                查看 BMI088.h 中 BMI088_CSB2_PIN     宏定义  (B00, 陀螺仪片选)
*                  VCC                 3.3V电源
*                  GND                 电源地
*                  ------------------------------------
********************************************************************************************************************/

#include "BMI088.h"
#include "zf_driver_delay.h"

/* SPI 读写方向位: 地址最高位 1=读 0=写 */
#define BMI088_SPI_READ_BIT     ( 0x80 )
#define BMI088_SPI_WRITE_MASK   ( 0x7F )

/* ========================== 校准与滤波内部状态 ============================== */
static float g_gyro_offset[3]   = {0.0f, 0.0f, 0.0f};   /**< 陀螺仪零偏 (°/s) */
static float g_accel_offset[3]  = {0.0f, 0.0f, 0.0f};   /**< 加速度计零偏 (g) */

static float g_accel_filt[3]        = {0.0f, 0.0f, 0.0f};   /**< 加速度滤波输出记忆 */
static float g_gyro_filt[3]         = {0.0f, 0.0f, 0.0f};   /**< 陀螺仪滤波输出记忆 */
static uint8_t g_accel_filt_rdy[3]  = {0, 0, 0};            /**< 加速度各轴滤波器是否已初始化 */
static uint8_t g_gyro_filt_rdy[3]   = {0, 0, 0};            /**< 陀螺仪各轴滤波器是否已初始化 */
static float g_filter_alpha         = 1.0f;                 /**< 滤波系数 (1.0=不过滤) */

/* ========================== 低通滤波器 ====================================== */

/**
 * @brief  一阶低通滤波器（指数平滑）
 * @param  state 滤波器状态（上一帧输出，输入/输出）
 * @param  ready 该通道是否已用首帧数据初始化（输入/输出）
 * @param  input 当前原始输入值
 * @retval 滤波后输出值
 * @note   若滤波器未启用（alpha >= 1.0），直接返回 input
 */
static float BMI088_ApplyFilter(float *state, uint8_t *ready, float input)
{
    if (g_filter_alpha >= 1.0f) {
        *state = input;
        *ready = 0;
        return input;
    }
    /* 首次调用用输入值初始化状态，避免从 0 爬坡 */
    if (!*ready) {
        *state = input;
        *ready = 1;
        return input;
    }
    *state = g_filter_alpha * input + (1.0f - g_filter_alpha) * (*state);
    return *state;
}

/**
 * @brief  复位所有通道的滤波器状态（下次读取时重新用首帧数据初始化）
 */
static void BMI088_ResetFilterState(void)
{
    g_accel_filt_rdy[0] = g_accel_filt_rdy[1] = g_accel_filt_rdy[2] = 0;
    g_gyro_filt_rdy[0]  = g_gyro_filt_rdy[1]  = g_gyro_filt_rdy[2]  = 0;
}

/* ========================== 寄存器操作层 ==================================== */
/*
 * 说明：SeekFree 的 SPI 驱动不自动控制片选 (SPI_CTRL_CS 为空宏)，
 *      因此这里用 GPIO 手动拉低/拉高 CSB1 / CSB2 来选中对应的芯片。
 *      加速度计 SPI 读：地址字节之后会先返回 1 个 dummy 字节，需丢弃；
 *      陀螺仪   SPI 读：无 dummy 字节，紧跟地址即为有效数据。
 */

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     向加速度计指定寄存器写入单字节数据
// 参数说明     reg             寄存器地址
// 参数说明     data            写入数据
// 返回参数     void
// 使用示例     BMI088_Acc_WriteReg(BMI088_ACC_PWR_CTRL, 0x04);
//-------------------------------------------------------------------------------------------------------------------
void BMI088_Acc_WriteReg(uint8_t reg, uint8_t data)
{
    gpio_low(BMI088_CSB1_PIN);
    spi_write_8bit(BMI088_SPI_INDEX, reg & BMI088_SPI_WRITE_MASK);
    spi_write_8bit(BMI088_SPI_INDEX, data);
    gpio_high(BMI088_CSB1_PIN);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从加速度计指定寄存器读取单字节数据
// 参数说明     reg             寄存器地址
// 返回参数     uint8_t         读取到的数据
// 使用示例     uint8_t id = BMI088_Acc_ReadReg(BMI088_ACC_CHIP_ID);
// 备注信息     加速度计读时序在地址字节后有 1 个 dummy 字节，本函数已自动丢弃
//-------------------------------------------------------------------------------------------------------------------
uint8_t BMI088_Acc_ReadReg(uint8_t reg)
{
    uint8_t data;

    gpio_low(BMI088_CSB1_PIN);
    spi_write_8bit(BMI088_SPI_INDEX, reg | BMI088_SPI_READ_BIT);
    spi_read_8bit(BMI088_SPI_INDEX);                    // 丢弃 dummy 字节
    data = spi_read_8bit(BMI088_SPI_INDEX);             // 有效数据
    gpio_high(BMI088_CSB1_PIN);

    return data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从加速度计指定寄存器连续读取多字节数据
// 参数说明     reg             起始寄存器地址
// 参数说明     *buf            接收缓冲区指针
// 参数说明     len             读取字节数
// 返回参数     void
// 使用示例     BMI088_Acc_ReadMulti(BMI088_ACC_X_LSB, buf, 6);
//-------------------------------------------------------------------------------------------------------------------
void BMI088_Acc_ReadMulti(uint8_t reg, uint8_t *buf, uint8_t len)
{
    gpio_low(BMI088_CSB1_PIN);
    spi_write_8bit(BMI088_SPI_INDEX, reg | BMI088_SPI_READ_BIT);
    spi_read_8bit(BMI088_SPI_INDEX);                    // 丢弃 dummy 字节
    spi_read_8bit_array(BMI088_SPI_INDEX, buf, len);    // 连续读取
    gpio_high(BMI088_CSB1_PIN);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     向陀螺仪指定寄存器写入单字节数据
// 参数说明     reg             寄存器地址
// 参数说明     data            写入数据
// 返回参数     void
// 使用示例     BMI088_Gyro_WriteReg(BMI088_GYRO_RANGE, 0x00);
//-------------------------------------------------------------------------------------------------------------------
void BMI088_Gyro_WriteReg(uint8_t reg, uint8_t data)
{
    gpio_low(BMI088_CSB2_PIN);
    spi_write_8bit(BMI088_SPI_INDEX, reg & BMI088_SPI_WRITE_MASK);
    spi_write_8bit(BMI088_SPI_INDEX, data);
    gpio_high(BMI088_CSB2_PIN);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从陀螺仪指定寄存器读取单字节数据
// 参数说明     reg             寄存器地址
// 返回参数     uint8_t         读取到的数据
// 使用示例     uint8_t id = BMI088_Gyro_ReadReg(BMI088_GYRO_CHIP_ID);
// 备注信息     陀螺仪读时序无 dummy 字节
//-------------------------------------------------------------------------------------------------------------------
uint8_t BMI088_Gyro_ReadReg(uint8_t reg)
{
    uint8_t data;

    gpio_low(BMI088_CSB2_PIN);
    spi_write_8bit(BMI088_SPI_INDEX, reg | BMI088_SPI_READ_BIT);
    data = spi_read_8bit(BMI088_SPI_INDEX);
    gpio_high(BMI088_CSB2_PIN);

    return data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     从陀螺仪指定寄存器连续读取多字节数据
// 参数说明     reg             起始寄存器地址
// 参数说明     *buf            接收缓冲区指针
// 参数说明     len             读取字节数
// 返回参数     void
// 使用示例     BMI088_Gyro_ReadMulti(BMI088_GYRO_RATE_X_LSB, buf, 6);
//-------------------------------------------------------------------------------------------------------------------
void BMI088_Gyro_ReadMulti(uint8_t reg, uint8_t *buf, uint8_t len)
{
    gpio_low(BMI088_CSB2_PIN);
    spi_write_8bit(BMI088_SPI_INDEX, reg | BMI088_SPI_READ_BIT);
    spi_read_8bit_array(BMI088_SPI_INDEX, buf, len);
    gpio_high(BMI088_CSB2_PIN);
}

/* ========================== 传感器原始数据读取 ============================== */

/**
 * @brief  读取三轴加速度原始数据
 * @note   BMI088 加速度数据为 16bit 有符号，LSB 在前 MSB 在后
 */
void BMI088_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];

    BMI088_Acc_ReadMulti(BMI088_ACC_X_LSB, buf, 6);
    *ax = (int16_t)((buf[1] << 8) | buf[0]);
    *ay = (int16_t)((buf[3] << 8) | buf[2]);
    *az = (int16_t)((buf[5] << 8) | buf[4]);
}

/**
 * @brief  读取三轴陀螺仪原始数据
 * @note   BMI088 角速度数据为 16bit 有符号，LSB 在前 MSB 在后
 */
void BMI088_ReadGyro(int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6];

    BMI088_Gyro_ReadMulti(BMI088_GYRO_RATE_X_LSB, buf, 6);
    *gx = (int16_t)((buf[1] << 8) | buf[0]);
    *gy = (int16_t)((buf[3] << 8) | buf[2]);
    *gz = (int16_t)((buf[5] << 8) | buf[4]);
}

/**
 * @brief  一次性读取加速度 + 陀螺仪全部原始数据
 * @param  accel 加速度数组 [ax, ay, az]（输出）
 * @param  gyro  陀螺仪数组 [gx, gy, gz]（输出）
 */
void BMI088_ReadAll(int16_t *accel, int16_t *gyro)
{
    BMI088_ReadAccel(&accel[0], &accel[1], &accel[2]);
    BMI088_ReadGyro(&gyro[0], &gyro[1], &gyro[2]);
}

/* ========================== 初始化 ========================================== */

/**
 * @brief  初始化 BMI088
 * @retval 0 成功，1 陀螺仪 WHO_AM_I 校验失败，2 加速度计 WHO_AM_I 校验失败
 * @note   依次完成：硬件 SPI 初始化 → 双片选 GPIO 初始化 →
 *         陀螺仪(软复位/校验/量程/带宽/工作模式) → 加速度计(切 SPI/软复位/校验/上电/量程/带宽)
 */
uint8_t BMI088_Init(void)
{
    /* ---- 1. 硬件 SPI 初始化 (SPI0, 模式0, 不使用硬件片选) ---- */
    spi_init(BMI088_SPI_INDEX, SPI_MODE0, BMI088_SPI_SPEED,
             BMI088_SPI_SCK_PIN, BMI088_SPI_MOSI_PIN, BMI088_SPI_MISO_PIN, SPI_CS_NULL);

    /* ---- 2. 两路片选引脚初始化为推挽输出, 空闲高电平 ---- */
    gpio_init(BMI088_CSB1_PIN, GPO, 1, GPO_PUSH_PULL);              // 加速度计片选
    gpio_init(BMI088_CSB2_PIN, GPO, 1, GPO_PUSH_PULL);              // 陀螺仪片选

    system_delay_ms(BMI088_COM_WAIT_MS);                           // 上电稳定

    /* ==================== 陀螺仪初始化 ==================== */
    BMI088_Gyro_WriteReg(BMI088_GYRO_SOFTRESET, BMI088_SOFTRESET_VALUE);   // 软复位
    system_delay_ms(30);

    if (BMI088_Gyro_ReadReg(BMI088_GYRO_CHIP_ID) != BMI088_GYRO_CHIP_ID_VALUE) {
        return 1;                                                  // 陀螺仪通信失败
    }

    BMI088_Gyro_WriteReg(BMI088_GYRO_RANGE,     BMI088_GYRO_RANGE_SET);    // 量程
    BMI088_Gyro_WriteReg(BMI088_GYRO_BANDWIDTH, BMI088_GYRO_BW_SET);       // ODR / 带宽
    BMI088_Gyro_WriteReg(BMI088_GYRO_LPM1,      0x00);                     // 正常工作模式
    system_delay_ms(10);

    /* ==================== 加速度计初始化 ==================== */
    /* 上电后加速度计默认为 I2C 模式，先做一次 SPI 读产生 CSB1 上升沿以切换到 SPI 模式 (首次读数无意义) */
    BMI088_Acc_ReadReg(BMI088_ACC_CHIP_ID);
    system_delay_ms(1);

    BMI088_Acc_WriteReg(BMI088_ACC_SOFTRESET, BMI088_SOFTRESET_VALUE);     // 软复位
    system_delay_ms(50);

    /* 软复位后加速度计再次回到 I2C 模式，需再来一次 dummy 读切换回 SPI */
    BMI088_Acc_ReadReg(BMI088_ACC_CHIP_ID);
    system_delay_ms(1);

    if (BMI088_Acc_ReadReg(BMI088_ACC_CHIP_ID) != BMI088_ACC_CHIP_ID_VALUE) {
        return 2;                                                  // 加速度计通信失败
    }

    BMI088_Acc_WriteReg(BMI088_ACC_PWR_CTRL, 0x04);                // 打开加速度计
    system_delay_ms(50);
    BMI088_Acc_WriteReg(BMI088_ACC_PWR_CONF, 0x00);                // 退出挂起, 进入正常模式
    system_delay_ms(10);
    BMI088_Acc_WriteReg(BMI088_ACC_CONF,  BMI088_ACC_CONF_SET);    // ODR / 带宽
    BMI088_Acc_WriteReg(BMI088_ACC_RANGE, BMI088_ACC_RANGE_SET);   // 量程
    system_delay_ms(10);

    return 0;
}

/* ========================== 处理后数据获取（物理量换算）====================== */

/**
 * @brief  获取三轴加速度值（单位：g）
 */
void BMI088_GetAccel(float *ax, float *ay, float *az)
{
    int16_t raw[3];

    BMI088_ReadAccel(&raw[0], &raw[1], &raw[2]);

    /* 换算物理量 + 扣除零偏 */
    *ax = raw[0] / BMI088_ACC_LSB - g_accel_offset[0];
    *ay = raw[1] / BMI088_ACC_LSB - g_accel_offset[1];
    *az = raw[2] / BMI088_ACC_LSB - g_accel_offset[2];

    /* 低通滤波 */
    *ax = BMI088_ApplyFilter(&g_accel_filt[0], &g_accel_filt_rdy[0], *ax);
    *ay = BMI088_ApplyFilter(&g_accel_filt[1], &g_accel_filt_rdy[1], *ay);
    *az = BMI088_ApplyFilter(&g_accel_filt[2], &g_accel_filt_rdy[2], *az);
}

/**
 * @brief  获取三轴陀螺仪值（单位：°/s）
 */
void BMI088_GetGyro(float *gx, float *gy, float *gz)
{
    int16_t raw[3];

    BMI088_ReadGyro(&raw[0], &raw[1], &raw[2]);

    /* 换算物理量 + 扣除零偏 */
    *gx = raw[0] / BMI088_GYRO_LSB - g_gyro_offset[0];
    *gy = raw[1] / BMI088_GYRO_LSB - g_gyro_offset[1];
    *gz = raw[2] / BMI088_GYRO_LSB - g_gyro_offset[2];

    /* 低通滤波 */
    *gx = BMI088_ApplyFilter(&g_gyro_filt[0], &g_gyro_filt_rdy[0], *gx);
    *gy = BMI088_ApplyFilter(&g_gyro_filt[1], &g_gyro_filt_rdy[1], *gy);
    *gz = BMI088_ApplyFilter(&g_gyro_filt[2], &g_gyro_filt_rdy[2], *gz);
}

/**
 * @brief  获取温度值（单位：°C）
 * @note   温度来自加速度计芯片，换算：T = temp_int11 * 0.125 + 23.0
 */
float BMI088_GetTemp(void)
{
    uint8_t buf[2];
    uint16_t temp_uint11;
    int16_t  temp_int11;

    BMI088_Acc_ReadMulti(BMI088_ACC_TEMP_MSB, buf, 2);            // buf[0]=MSB, buf[1]=LSB
    temp_uint11 = (uint16_t)((buf[0] << 3) | (buf[1] >> 5));
    if (temp_uint11 > 1023) {
        temp_int11 = (int16_t)temp_uint11 - 2048;
    } else {
        temp_int11 = (int16_t)temp_uint11;
    }

    return (float)temp_int11 * 0.125f + 23.0f;
}

/**
 * @brief  一次性获取全部处理后数据（推荐）
 * @param  accel 加速度数组 [ax, ay, az]（单位 g）（输出）
 * @param  gyro  陀螺仪数组 [gx, gy, gz]（单位 °/s）（输出）
 * @param  temp  温度值（单位 °C）（输出，可为 NULL 表示不需要）
 */
void BMI088_GetAll(float *accel, float *gyro, float *temp)
{
    int16_t araw[3], graw[3];

    BMI088_ReadAccel(&araw[0], &araw[1], &araw[2]);
    BMI088_ReadGyro(&graw[0], &graw[1], &graw[2]);

    /* 加速度换算 + 扣除零偏 + 低通滤波 */
    accel[0] = BMI088_ApplyFilter(&g_accel_filt[0], &g_accel_filt_rdy[0], araw[0] / BMI088_ACC_LSB - g_accel_offset[0]);
    accel[1] = BMI088_ApplyFilter(&g_accel_filt[1], &g_accel_filt_rdy[1], araw[1] / BMI088_ACC_LSB - g_accel_offset[1]);
    accel[2] = BMI088_ApplyFilter(&g_accel_filt[2], &g_accel_filt_rdy[2], araw[2] / BMI088_ACC_LSB - g_accel_offset[2]);

    /* 陀螺仪换算 + 扣除零偏 + 低通滤波 */
    gyro[0]  = BMI088_ApplyFilter(&g_gyro_filt[0], &g_gyro_filt_rdy[0], graw[0] / BMI088_GYRO_LSB - g_gyro_offset[0]);
    gyro[1]  = BMI088_ApplyFilter(&g_gyro_filt[1], &g_gyro_filt_rdy[1], graw[1] / BMI088_GYRO_LSB - g_gyro_offset[1]);
    gyro[2]  = BMI088_ApplyFilter(&g_gyro_filt[2], &g_gyro_filt_rdy[2], graw[2] / BMI088_GYRO_LSB - g_gyro_offset[2]);

    /* 温度换算（可选，温度不参与滤波） */
    if (temp != NULL) {
        *temp = BMI088_GetTemp();
    }
}

/* ========================== 零偏校准 ========================================== */

/**
 * @brief  零偏校准
 * @param  samples 采样次数（建议 100~500）
 * @note   调用时传感器必须保持静止、水平放置！
 *         采集 samples 组数据取平均作为零偏，az 水平放置时应为 +1.0g，多余部分视为零偏。
 */
void BMI088_Calibrate(uint16_t samples)
{
    int32_t gyro_sum[3]  = {0, 0, 0};
    int32_t accel_sum[3] = {0, 0, 0};
    int16_t accel_raw[3], gyro_raw[3];
    uint16_t i;

    if (samples == 0) return;

    /* 丢弃前 10 组数据，等待传感器稳定 */
    for (i = 0; i < 10; i++) {
        BMI088_ReadAll(accel_raw, gyro_raw);
    }

    /* 累加 samples 组原始数据 */
    for (i = 0; i < samples; i++) {
        BMI088_ReadAll(accel_raw, gyro_raw);
        accel_sum[0] += accel_raw[0];
        accel_sum[1] += accel_raw[1];
        accel_sum[2] += accel_raw[2];
        gyro_sum[0]  += gyro_raw[0];
        gyro_sum[1]  += gyro_raw[1];
        gyro_sum[2]  += gyro_raw[2];
    }

    /* 求平均 → 换算物理量 → 得到零偏 */
    g_gyro_offset[0]  = (gyro_sum[0] / (int32_t)samples) / BMI088_GYRO_LSB;
    g_gyro_offset[1]  = (gyro_sum[1] / (int32_t)samples) / BMI088_GYRO_LSB;
    g_gyro_offset[2]  = (gyro_sum[2] / (int32_t)samples) / BMI088_GYRO_LSB;

    g_accel_offset[0] = (accel_sum[0] / (int32_t)samples) / BMI088_ACC_LSB;
    g_accel_offset[1] = (accel_sum[1] / (int32_t)samples) / BMI088_ACC_LSB;
    /* az 水平放置时应为 +1.0g，多余部分视为零偏 */
    g_accel_offset[2] = (accel_sum[2] / (int32_t)samples) / BMI088_ACC_LSB - 1.0f;

    /* 校准后重新初始化滤波器状态，避免旧数据污染 */
    BMI088_ResetFilterState();
}

/**
 * @brief  重置校准数据（清零所有零偏）
 */
void BMI088_ResetCalibration(void)
{
    g_gyro_offset[0]  = 0.0f;
    g_gyro_offset[1]  = 0.0f;
    g_gyro_offset[2]  = 0.0f;
    g_accel_offset[0] = 0.0f;
    g_accel_offset[1] = 0.0f;
    g_accel_offset[2] = 0.0f;

    BMI088_ResetFilterState();
}

/* ========================== 动态低通滤波 ====================================== */

/**
 * @brief  设置一阶低通滤波器截止频率
 * @param  cutoff_hz 截止频率（Hz），设为 0 或负数关闭滤波
 * @note   采样率 fs 由 BMI088_FILTER_FS 指定，α = dt / (dt + 1/(2π·fc))
 */
void BMI088_SetFilterCutoff(float cutoff_hz)
{
    float dt, tau, nyquist_half;

    if (cutoff_hz <= 0.0f) {
        g_filter_alpha = 1.0f;                                     // 关闭滤波
        return;
    }

    /* 钳位截止频率 [1, fs/2] Hz（超过奈奎斯特的一半无意义） */
    nyquist_half = BMI088_FILTER_FS / 2.0f;
    if (cutoff_hz > nyquist_half) cutoff_hz = nyquist_half;
    if (cutoff_hz < 1.0f)         cutoff_hz = 1.0f;

    dt  = 1.0f / BMI088_FILTER_FS;
    tau = 1.0f / (2.0f * 3.14159265f * cutoff_hz);
    g_filter_alpha = dt / (dt + tau);

    /* 钳位 alpha [0.01, 1.0] */
    if (g_filter_alpha < 0.01f) g_filter_alpha = 0.01f;
    if (g_filter_alpha > 1.0f)  g_filter_alpha = 1.0f;

    /* 更改截止频率后重新初始化滤波器 */
    BMI088_ResetFilterState();
}

/**
 * @brief  关闭滤波，恢复原始输出
 */
void BMI088_DisableFilter(void)
{
    g_filter_alpha = 1.0f;
    BMI088_ResetFilterState();
}
/* ========================== 姿态解算 (Mahony 互补滤波) ====================== */
/*
 * 算法说明：
 *   BMI088 只有加速度计 + 陀螺仪，没有磁力计。
 *   - pitch / roll：加速度计能测出重力方向，作为长期绝对参考修正陀螺积分漂移；
 *   - yaw：没有磁力计提供水平面绝对参考，只能对陀螺 Z 轴角速度积分，
 *          因此 yaw 会随时间缓慢漂移（这是无磁 IMU 的固有限制，非 bug）。
 *   使用 Mahony 互补滤波：用加速度计测得的重力方向与四元数预测的重力方向叉乘，
 *   得到误差，经 PI 控制器反馈修正陀螺读数，再用修正后的角速度更新四元数。
 */

#define BMI088_DEG2RAD          ( 0.017453293f )                /* π/180 */
#define BMI088_RAD2DEG          ( 57.29577951f )                /* 180/π */

/* 姿态四元数 (q0=w, q1=x, q2=y, q3=z)，初始为单位四元数 */
static float g_q0 = 1.0f, g_q1 = 0.0f, g_q2 = 0.0f, g_q3 = 0.0f;
/* 误差积分项 (Ki 反馈用，补偿陀螺零漂) */
static float g_exInt = 0.0f, g_eyInt = 0.0f, g_ezInt = 0.0f;
/* 缓存的姿态角 (度) */
static float g_pitch = 0.0f, g_roll = 0.0f, g_yaw = 0.0f;

/**
 * @brief  快速平方根倒数 (1/sqrt(x))，用于向量归一化
 */
static float BMI088_InvSqrt(float x)
{
    return 1.0f / sqrtf(x);
}

/**
 * @brief  复位姿态：四元数恢复单位阵，误差积分与缓存角清零
 * @note   开始姿态解算前调用一次；建议先静止校准 (BMI088_Calibrate) 再复位。
 */
void BMI088_AttitudeInit(void)
{
    g_q0 = 1.0f; g_q1 = 0.0f; g_q2 = 0.0f; g_q3 = 0.0f;
    g_exInt = 0.0f; g_eyInt = 0.0f; g_ezInt = 0.0f;
    g_pitch = 0.0f; g_roll = 0.0f; g_yaw = 0.0f;
}

/**
 * @brief  姿态更新（Mahony 互补滤波），需周期性调用
 * @param  dt 距上次调用的时间间隔（单位：秒），例如 200Hz 调用时传 0.005f
 * @note   内部自行读取加速度计(g) 与陀螺仪(°/s)，更新四元数并解算 pitch/roll/yaw。
 *         调用周期应尽量稳定，dt 越准姿态越准。
 */
void BMI088_AttitudeUpdate(float dt)
{
    float ax, ay, az;                       /* 加速度 (g) */
    float gx, gy, gz;                       /* 角速度 (rad/s) */
    float norm;
    float vx, vy, vz;                       /* 四元数预测的重力方向 */
    float ex, ey, ez;                       /* 加速度测量与预测的误差 */
    float q0 = g_q0, q1 = g_q1, q2 = g_q2, q3 = g_q3;
    float halfT = 0.5f * dt;

    if (dt <= 0.0f) return;

    /* 1. 读取传感器：加速度单位 g，陀螺 °/s 转 rad/s */
    BMI088_GetAccel(&ax, &ay, &az);
    BMI088_GetGyro(&gx, &gy, &gz);
    gx *= BMI088_DEG2RAD;
    gy *= BMI088_DEG2RAD;
    gz *= BMI088_DEG2RAD;

    /* 2. 加速度计归一化 (仅当模长有效时才用于修正，避免除零/剧烈运动干扰) */
    norm = ax * ax + ay * ay + az * az;
    if (norm > 1e-6f)
    {
        norm = BMI088_InvSqrt(norm);
        ax *= norm; ay *= norm; az *= norm;

        /* 3. 由当前四元数推算重力方向 (机体系下重力单位向量) */
        vx = 2.0f * (q1 * q3 - q0 * q2);
        vy = 2.0f * (q0 * q1 + q2 * q3);
        vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        /* 4. 测量重力方向与预测方向的叉乘 = 姿态误差 */
        ex = (ay * vz - az * vy);
        ey = (az * vx - ax * vz);
        ez = (ax * vy - ay * vx);

        /* 5. 误差积分 (Ki 补偿陀螺零漂) */
        g_exInt += ex * BMI088_AHRS_KI * dt;
        g_eyInt += ey * BMI088_AHRS_KI * dt;
        g_ezInt += ez * BMI088_AHRS_KI * dt;

        /* 6. PI 反馈修正陀螺读数 */
        gx += BMI088_AHRS_KP * ex + g_exInt;
        gy += BMI088_AHRS_KP * ey + g_eyInt;
        gz += BMI088_AHRS_KP * ez + g_ezInt;
    }

    /* 7. 一阶龙格库塔积分更新四元数
     *    ★ 必须先缓存旧值，四个分量同时用旧值更新，不能边算边覆盖 */
    {
        float o0 = q0, o1 = q1, o2 = q2, o3 = q3;
        q0 += (-o1 * gx - o2 * gy - o3 * gz) * halfT;
        q1 += ( o0 * gx + o2 * gz - o3 * gy) * halfT;
        q2 += ( o0 * gy - o1 * gz + o3 * gx) * halfT;
        q3 += ( o0 * gz + o1 * gy - o2 * gx) * halfT;
    }

    /* 8. 四元数归一化 */
    norm = BMI088_InvSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    g_q0 = q0 * norm;
    g_q1 = q1 * norm;
    g_q2 = q2 * norm;
    g_q3 = q3 * norm;

    /* 9. 四元数转欧拉角 (单位：度) */
    g_pitch = asinf(-2.0f * (g_q1 * g_q3 - g_q0 * g_q2)) * BMI088_RAD2DEG;
    g_roll  = atan2f(2.0f * (g_q0 * g_q1 + g_q2 * g_q3),
                     g_q0 * g_q0 - g_q1 * g_q1 - g_q2 * g_q2 + g_q3 * g_q3) * BMI088_RAD2DEG;
    g_yaw   = atan2f(2.0f * (g_q1 * g_q2 + g_q0 * g_q3),
                     g_q0 * g_q0 + g_q1 * g_q1 - g_q2 * g_q2 - g_q3 * g_q3) * BMI088_RAD2DEG;
}

/**
 * @brief  读取当前姿态角（单位：度）
 * @param  pitch 俯仰角 (绕 X 轴，[-90, +90])，可为 NULL
 * @param  roll  横滚角 (绕 Y 轴，[-180, +180])，可为 NULL
 * @param  yaw   偏航角 (绕 Z 轴，[-180, +180]，仅陀螺积分会漂移)，可为 NULL
 * @note   数值由最近一次 BMI088_AttitudeUpdate 更新，本函数只读缓存不访问硬件。
 */
void BMI088_GetAttitude(float *pitch, float *roll, float *yaw)
{
    if (pitch != NULL) *pitch = g_pitch;
    if (roll  != NULL) *roll  = g_roll;
    if (yaw   != NULL) *yaw   = g_yaw;
}