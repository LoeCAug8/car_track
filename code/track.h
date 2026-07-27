#ifndef _TARCK_H
#define _TARCK_H
#include <stdint.h>
#include "zf_common_typedef.h"
#include "zf_common_headfile.h"
#include "PID.h"
extern  pid_t pos;
extern  pid_t speedL;
extern  pid_t speedR;
extern  pid_t turn;
extern volatile float pos_out;
extern volatile int bas; 
extern volatile float angle_target ;
extern uint8_t isturning;
/* 黑线对应的二值化值
 * ADC值低 → 归一化值小 → 二值化为 0 → 黑线 = 0
 * 若循迹时方向相反，改为 1 */
#define LINE_VAL        0
void track_init(void);

void pos_cal(void);
void speed_cal(void);
void turn_cal(void);

/* ============================================================ */
#endif
