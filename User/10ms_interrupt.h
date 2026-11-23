#ifndef __TICK_10MS_INTERRUPT_H
#define __TICK_10MS_INTERRUPT_H

#include "main.h"

void     Tick10ms_Init(void);       /* 启动 TIM4，开始产生 10ms 节拍 */
uint8_t  Tick10ms_IsReady(void);    /* 本拍是否已到（1=到） */
void     Tick10ms_Clear(void);      /* 处理完清标志 */
uint32_t Tick10ms_GetTick(void);    /* 上电以来的拍数 */

#endif
