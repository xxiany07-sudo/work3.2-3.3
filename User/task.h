#ifndef __TASK_H
#define __TASK_H

#include "main.h"

typedef enum
{
    TASK_IDLE = 0,      /* 待机 */
    TASK_MOVE_PICK,     /* 走到取货位 */
    TASK_GRIP,          /* 夹紧 */
    TASK_MOVE_PLACE,    /* 走到置物位 */
    TASK_RELEASE,       /* 松开 */
    TASK_MOVE_HOME,     /* 返回起点 */
    TASK_DONE,          /* 完成 */
    TASK_ERROR          /* 超时/异常 */
} TaskState_t;

void        Task_Init(void);
void        Task_Start(void);
void        Task_Update(void);      /* 每 10ms 调一次 */
TaskState_t Task_GetState(void);

#endif
