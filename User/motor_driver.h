#ifndef __MOTOR_DRIVER_H
#define __MOTOR_DRIVER_H

#include "main.h"

void     Motor_Init(void);              /* 使能 TB6612，启动 PWM 与编码器 */
void     Motor_SetDuty(int32_t duty);   /* -899 ~ +899，正值 = 车前进，内部翻极性 */
int16_t  Motor_ReadDelta(void);         /* 读本拍增量（counts/10ms），原始符号 */
int32_t  Motor_GetPosition(void);       /* 累计位置（counts，原始符号，未过 ENC_SIGN） */
void     Motor_ResetPosition(void);     /* 位置清零 */
void     Motor_Brake(void);             /* 滑行停止：两路输入拉低，输出高阻 */
void     Motor_ShortBrake(void);        /* 短路制动：两路输入拉高，绕组短接，停得快 */

#endif
