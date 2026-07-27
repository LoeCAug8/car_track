#ifndef PID_H
#define PID_H
#include <stdint.h>
#include "zf_common_typedef.h"




enum
{
  POSITION_PID,  // 位置式
  DELTA_PID,         // 增量式
};
typedef struct
{
	float target;	
	float now;
	float error[3];		
	float p,i,d;
	float pout, dout, iout;
	float out;   
	
	uint32_t pid_mode;

}pid_t;



void pid_init(pid_t *pid, uint32_t mode, float p, float i, float d); // 用于定义pid部分，pid模式，PID值
void pid_cal(pid_t *pid); // 需要pid的target和now，输出一个PID调节值


#endif