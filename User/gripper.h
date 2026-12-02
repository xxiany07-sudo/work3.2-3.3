#ifndef __GRIPPER_H
#define __GRIPPER_H

#include "main.h"

/*
 * 夹爪舵机（TIM3_CH1 / PA6）
 *
 * 只有两个动作，直接写 CCR，不做斜坡、不做状态机：
 *   松开 = GRIPPER_OPEN_US   1800us（实测）
 *   夹紧 = GRIPPER_CLOSE_US  1600us（实测）
 *
 * 为什么不做斜坡：
 *   两个位置只差 200us（约 27 度），行程短，而且爪上有砝码压着，
 *   舵机本来就转不快，再拆步反而增加代码却没有实际收益。
 */
void    Gripper_Init(void);     /* 按 SERVO_SLEEP_EN 决定上电给信号还是休眠 */
void    Gripper_Open(void);     /* 1800us，爪子张开（休眠时是空函数） */
void    Gripper_Close(void);    /* 1600us，爪子合拢（休眠时是空函数） */

/* 休眠开关：停掉 PWM，舵机失力不动，也不耗电。
 * 单独调 MG513 双环时用它，让车只剩下底盘在动作。 */
void    Gripper_Sleep(void);    /* 停 PWM，舵机彻底不动 */
void    Gripper_Wake(void);     /* 重新起 PWM，回到松开位置 */
uint8_t Gripper_IsAsleep(void); /* 1 = 当前处于休眠 */

#endif
