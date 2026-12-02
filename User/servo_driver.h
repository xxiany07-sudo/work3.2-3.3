#ifndef __SERVO_DRIVER_H
#define __SERVO_DRIVER_H

#include "main.h"

/*
 * 一个 TIM3 带两路舵机，两路共用 50Hz 时基，1 count = 1us：
 *   TIM_CHANNEL_1 / PA6 -> 夹爪
 *   TIM_CHANNEL_2 / PA7 -> 云台
 * 所有函数第一个参数都是通道号，其余完全一样。
 *
 * 限速不在这里做 —— 上层要慢就自己把小步算好，一拍调用一次 Servo_SetPulse。
 */
void     Servo_Init(uint32_t ch, uint16_t start_us);  /* 启动该通道 PWM，并给出第一帧脉宽 */
void     Servo_SetPulse(uint32_t ch, uint16_t us);    /* 立即改脉宽（会跳变） */
uint16_t Servo_GetPulse(uint32_t ch);                 /* 当前脉宽 */
void     Servo_Stop(uint32_t ch);                     /* 停该通道 PWM，舵机失力不动 */

#endif
