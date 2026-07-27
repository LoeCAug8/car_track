#ifndef  _VOFA_H
#define  _VOFA_H
#include "zf_common_typedef.h"
#include "zf_common_debug.h"
#include <string.h>
#include "math.h"
#include <stdio.h>
#include "zf_driver_uart.h"
#include <stdarg.h>
#include "Motor.h"
extern volatile int   eL;
extern volatile int   eR;
extern volatile float eL_f;   /* 左轮转速低通滤波输出 (rpm) */
extern volatile float eR_f;   /* 右轮转速低通滤波输出 (rpm) */
extern volatile float roll;
extern volatile float pitch;
extern volatile float yaw;
extern volatile float gyro_x ;
void show(void);

void encoder_calibrate(uint16_t samples);
void my_10ms_timer_cb(uint32_t state, void *ptr);
void my_1ms_mpu_cb(uint32_t state, void *ptr);
#endif