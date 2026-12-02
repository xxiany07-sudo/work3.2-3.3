#ifndef __PLATFORM_H
#define __PLATFORM_H

#include "main.h"

/*
 * 云台舵机（TIM3_CH2 / PA7）
 *
 * 只有一个目标位置：650us = 转 180 度放下砝码。
 * 上电不给信号（Platform_Init 只清计数、不启动 PWM），
 * 机构保持原位；走到"放下"那一步才第一次输出脉宽。
 *
 * 和夹爪一样，直接写 CCR，没有斜坡、没有状态机。
 * 额外的工作是按 10ms 节拍自己数两条时间线，跨状态不清零：
 *   Move -> 数 RUN 拍 -> 断电 -> 再数 AFTER_CUT 拍 -> IsSettled() 变 1
 * 所以它和 MG513 可以完全并行，谁先完成都不影响。
 */
void    Platform_Init(void);      /* 只清计数，不给舵机信号 */
void    Platform_Move(void);      /* 给 650us，并把两条计时清零重来 */
void    Platform_Update(void);    /* 每 10ms 调一次，纯数拍 */
uint8_t Platform_IsRun(void);     /* 1 = 转的时间够了 */
uint8_t Platform_IsSettled(void); /* 1 = 已断电且断电后静置够，可以松爪 */
void    Platform_Stop(void);      /* 停 PWM，云台舵机失力 */

#endif
