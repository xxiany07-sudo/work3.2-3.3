#ifndef __SERVO_DRIVER_H
#define __SERVO_DRIVER_H

#include "main.h"

/* 底层只有四个动作：起 PWM、写脉宽、读当前脉宽、停 PWM。
 * 限速不在这里做 —— 上层要慢就自己把小步算好，一拍调用一次 Servo_SetPulse。 */
void     Servo_Init(uint16_t start_us);    /* 启动 PWM，并给出第一帧脉宽 */
void     Servo_SetPulse(uint16_t us);      /* 立即改脉宽（会跳变） */
uint16_t Servo_GetPulse(void);             /* 当前脉宽 */
void     Servo_Stop(void);                 /* 停 PWM，舵机失力不动 */

#endif
