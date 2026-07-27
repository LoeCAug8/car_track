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
* 文件名称          mian
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          MDK 5.37
* 适用平台          MSPM0G3507
* 店铺链接          https://seekfree.taobao.com/
* 
* 修改记录
* 日期              作者                备注
* 2025-06-1         SeekFree            first version
********************************************************************************************************************/

#include "zf_common_headfile.h"
// 打开新的工程或者工程移动了位置务必执行以下操作
// 第一步 关闭上面所有打开的文件
// 第二步 project->clean  等待下方进度条走完

// *************************** 例程测试说明 ***************************
// 1.核心板烧录完成本例程，完成上电
// 
// 2.可以看到核心板上蓝色 LED 闪烁
// 
// 3.可以通过在线调试的方式查看gpio_status变量 来查看当前A30引脚的状态

float yaw1 =0.0;

int main (void)
{
    clock_init(SYSTEM_CLOCK_80M);   // 时钟配置及系统初始化<务必保留>
    debug_init();					// 调试串口信息初始化
	  key_init(5);
	  MPU6050_Init();
		MPU6050_Calibrate(200);
	  BMI088_Init();
	  BMI088_SetFilterCutoff(50.0f);
  	BMI088_Calibrate(300);
	  BMI088_AttitudeInit();
	  track_init();
	  uart_init(UART_2,115200, UART2_TX_B15,UART2_RX_B16);
	
		motor_init(MOTOR_LEFT,MOTOR_333RPM);
		motor_init(MOTOR_RIGHT,MOTOR_333RPM);
		pid_init(&speedL,DELTA_PID,18.0,0.5,0.0);
		pid_init(&speedR,DELTA_PID,18.0,0.5,0.0);
	  pid_init(&pos,POSITION_PID,-10.0,0.0,-1.5);
		pid_init(&turn,POSITION_PID,-1.0,0.0,-0.08);
		pit_ms_init(PIT_TIM_G8,10,my_10ms_timer_cb,NULL);
		pit_ms_init(PIT_TIM_G7,5,my_1ms_mpu_cb,NULL);


	
		tft169_init();
		tft169_clear();	
		tft169_set_color(RGB565_BLACK,RGB565_WHITE);
    while(true)
    {    

					show();
// 				gs08ra_scan_read();

//		  tft169_show_string(10,10,"raw");
//			tft169_show_int(80,10,gs08ra_raw_val[0],4);                           
//		  tft169_show_string(10,30,"deal");
//			tft169_show_int(80,30,gs08ra_deal_val[0],4);                           
//			tft169_show_string(10,50,"bin");
			tft169_show_int(10,50,gs08ra_bin_val[0],4);  
			tft169_show_int(30,50,gs08ra_bin_val[1],4);  
			tft169_show_int(50,50,gs08ra_bin_val[2],4);  
			tft169_show_int(70,50,gs08ra_bin_val[3],4);  
			tft169_show_int(90,50,gs08ra_bin_val[4],4);  
			tft169_show_int(110,50,gs08ra_bin_val[5],4);  
			tft169_show_int(130,50,gs08ra_bin_val[6],4);  
			tft169_show_int(150,50,gs08ra_bin_val[7],4);

//			Load(800,800);
			key_scanner();
			if( KEY_SHORT_PRESS == key_get_state(KEY_1))
			{
				bas +=10;
				key_clear_state(KEY_1);
			}
			if( KEY_SHORT_PRESS == key_get_state(KEY_4))
			{
				bas -=10;
				key_clear_state(KEY_4);
			}
			
//		  tft169_show_string(10,10,"EnL");
//			tft169_show_float(80,10,eL_f,4,4);
//		  tft169_show_string(10,30,"EnR");
//			tft169_show_float(80,30,eR_f,4,4);
//			tft169_show_string(10,10,"bas");
//			tft169_show_int(80,10,bas,4);                           
//			
//			tft169_show_string(10,70,"Pitch");
//			tft169_show_float(80,70,pitch,4,4);
//			
			tft169_show_string(10,140,"Yaw");
			tft169_show_float(80,140,yaw1,4,4);
//			
//			tft169_show_string(10,120,"ROLL");
//			tft169_show_float(80,120,roll,4,4);   
//			
//			tft169_show_string(10,140,"gyro_x");
//			tft169_show_float(80,140,gyro_x,4,4); 
//        // 此处编写需要循环执行的代码
    }
}

