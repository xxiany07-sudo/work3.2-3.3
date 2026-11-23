#ifndef __MOTOR_DRIVER_H
#define __MOTOR_DRIVER_H

#include "main.h"

void     Motor_Init(void);              /* 使能 TB6612，启动 PWM 与编码器 */
void     Motor_SetDuty(int32_t duty);   /* -899 ~ +899，内部处理方向 */
int16_t  Motor_ReadDelta(void);         /* 读本拍增量（counts/10ms），由内部累加 */
int32_t  Motor_GetPosition(void);       /* 累计位置（counts，原始方向） */
void     Motor_ResetPosition(void);     /* 位置清零 */
void     Motor_Brake(void);             /* 滑行停止 */

#endif
