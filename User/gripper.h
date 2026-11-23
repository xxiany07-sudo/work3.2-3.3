#ifndef __GRIPPER_H
#define __GRIPPER_H

#include "main.h"

void    Gripper_Init(void);     /* 上电张开 */
void    Gripper_Open(void);     /* 张开 */
void    Gripper_Close(void);    /* 夹紧 */
uint8_t Gripper_IsBusy(void);   /* 1=还在动，或还没等够稳定时间 */
void    Gripper_Update(void);   /* 每 10ms 调一次 */

#endif
