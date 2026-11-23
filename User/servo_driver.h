#ifndef __SERVO_DRIVER_H
#define __SERVO_DRIVER_H

#include "main.h"

void     Servo_Init(uint16_t start_us);    /* 启动 PWM，并给出初始脉宽 */
void     Servo_SetPulse(uint16_t us);      /* 立即改脉宽（会跳变） */
uint16_t Servo_GetPulse(void);             /* 当前脉宽 */
void     Servo_RampTo(uint16_t target_us); /* 设定目标，由 Servo_Update 逐拍逼近 */
uint8_t  Servo_IsSettled(void);            /* 1=已经到目标 */
void     Servo_Update(void);               /* 每 10ms 调一次，推进斜坡 */

#endif
