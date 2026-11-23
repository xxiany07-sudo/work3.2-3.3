#ifndef __DEBUG_PRINT_H
#define __DEBUG_PRINT_H

#include "main.h"

/*
 * 调参用的串口波形输出（VOFA+ FireWater 协议）
 *
 * 每 DEBUG_PERIOD_TICKS 拍（默认 100 ms）打印一行：
 *   目标mm, 反馈mm, 外环输出, 内环反馈, 内环输出
 * VOFA+ 里数据引擎选 FireWater，就能看到 5 条曲线。
 *
 * DEBUG_ENABLE = 0 时全部编译成空函数，不占 flash、不占串口。
 */

void Debug_Init(void);
void Debug_Update(void);      /* 每 10 ms 在主循环里调一次 */

#endif
