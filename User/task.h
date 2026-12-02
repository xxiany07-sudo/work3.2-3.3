#ifndef __TASK_H
#define __TASK_H

#include "main.h"

typedef enum
{
    TASK_IDLE = 0,      /* 待机 */
    TASK_GRIP_OPEN,     /* 上电先保持松开约 1s，等机构稳定 */
    TASK_GRIP_CLOSE,    /* 夹紧砝码，并等爪子夹到位 */
    TASK_MOVE_PLACE,    /* 前进 27cm 到置物点 */
    TASK_PLATFORM,      /* 云台舵机转到 650us（180 度） */
    TASK_DROP,          /* 夹爪松开 1800us，放下砝码 */
    TASK_MOVE_HOME,     /* 退回起点 27cm */
    TASK_DONE,          /* 完成 */
    TASK_ERROR          /* 超时/异常 */
} TaskState_t;

void        Task_Init(void);
void        Task_Start(void);
void        Task_Update(void);      /* 每 10ms 调一次 */
TaskState_t Task_GetState(void);

#endif
