/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2019,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		isr
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ3184284598)
 * @version    		查看doc内version文件 版本说明
 * @Software 		IAR 8.3 or MDK 5.28
 * @Target core		NXP RT1064DVL6A
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2019-04-30
 ********************************************************************************************************************/

#include "zf_common_headfile.h"

#ifndef _isr_h
#define _isr_h

// 编码器读数
extern volatile int16 encoder_data_1;
extern volatile int16 encoder_data_2;
/* Signed sum of both wheel counts; read with interrupts masked. */
extern volatile int64_t encoder_sum_counts;
/* Set by PIT after five stationary samples with target speed zero. */
extern volatile uint8 motors_stopped;
/* Caller holds the interrupt mask or executes in PIT; zero duration cancels. */
void Motor_SetReverseStop(uint32 duration_ms);
extern volatile uint8 zebra_stop_waiting;
/* Caller masks interrupts. Starts the forward-delay/reverse/stop sequence once. */
uint8 Motor_StartZebraStop(void);
extern int16 encoder_data_3;
extern int16 encoder_data_4;

#endif
