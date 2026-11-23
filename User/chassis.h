#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "main.h"

/* 调参用的快照：一次读走双环的全部关键量，避免分多次读时数据不同步 */
typedef struct
{
    float target_mm;    /* 外环目标（mm） */
    float pos_mm;       /* 外环反馈（mm） */
    float pos_out;      /* 外环输出 = 速度指令（counts/10ms） */
    float spd_fdb;      /* 内环反馈（counts/10ms） */
    float spd_out;      /* 内环输出 = 占空比 CCR */
} ChassisDebug_t;

void    Chassis_Init(void);
void    Chassis_MoveToMm(float mm);     /* 设定目标位置（mm） */
void    Chassis_Stop(void);             /* 立即停 */
void    Chassis_Update(void);           /* 每 10ms 调一次：读编码器 + 双环 + 出占空比 */
uint8_t Chassis_IsArrived(void);        /* 1=到位（连续 N 拍在容差内） */
float   Chassis_GetPosMm(void);         /* 当前位置（mm） */
int32_t Chassis_GetPosCounts(void);     /* 当前位置（counts） */
void    Chassis_GetDebug(ChassisDebug_t *d);   /* 调参快照 */

#endif
