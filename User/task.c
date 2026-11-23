#include "task.h"
#include "car_config.h"
#include "10ms_interrupt.h"
#include "chassis.h"
#include "gripper.h"
#include "debug_print.h"

static TaskState_t s_state   = TASK_IDLE;
static uint8_t     s_entered = 0;    /* 当前状态的进入动作是否已执行 */
static uint32_t    s_ticks   = 0;    /* 在本状态停留了多少拍 */

/* 切换状态：清进入标志，超时计数归零 */
static void Task_Enter(TaskState_t st)
{
    s_state   = st;
    s_entered = 0;
    s_ticks   = 0;
}

/*
 * 状态机主体。
 * 每个状态只做一件事，并且必须有一个明确的完成判据：
 *   位置到了 / 动作做完了 / 超时了。
 * 不允许用 HAL_Delay 死等，否则整个系统的时间基准就断了。
 */
static void Task_Run(void)
{
    switch (s_state)
    {
    case TASK_IDLE:
        break;

    case TASK_MOVE_PICK:
        if (!s_entered)
        {
            s_entered = 1;
            Chassis_MoveToMm(SITE_PICK_MM);
        }
        if (Chassis_IsArrived())
        {
            Task_Enter(TASK_GRIP);
        }
        break;

    case TASK_GRIP:
        if (!s_entered)
        {
            s_entered = 1;
            Gripper_Close();
        }
        if (!Gripper_IsBusy())
        {
            Task_Enter(TASK_MOVE_PLACE);
        }
        break;

    case TASK_MOVE_PLACE:
        if (!s_entered)
        {
            s_entered = 1;
            Chassis_MoveToMm(SITE_PLACE_MM);
        }
        if (Chassis_IsArrived())
        {
            Task_Enter(TASK_RELEASE);
        }
        break;

    case TASK_RELEASE:
        if (!s_entered)
        {
            s_entered = 1;
            Gripper_Open();
        }
        if (!Gripper_IsBusy())
        {
            Task_Enter(TASK_MOVE_HOME);
        }
        break;

    case TASK_MOVE_HOME:
        if (!s_entered)
        {
            s_entered = 1;
            Chassis_MoveToMm(SITE_HOME_MM);
        }
        if (Chassis_IsArrived())
        {
            Task_Enter(TASK_DONE);
        }
        break;

    case TASK_DONE:
        if (!s_entered)
        {
            s_entered = 1;
            Chassis_Stop();
        }
        break;

    case TASK_ERROR:
        if (!s_entered)
        {
            s_entered = 1;
            Chassis_Stop();     /* 急停，夹爪保持当前状态不动作 */
        }
        break;

    default:
        Task_Enter(TASK_ERROR);
        break;
    }
}

void Task_Init(void)
{
    Tick10ms_Init();
    Chassis_Init();
    Gripper_Init();
    Debug_Init();

    s_state   = TASK_IDLE;
    s_entered = 0;
    s_ticks   = 0;
}

void Task_Start(void)
{
    Task_Enter(TASK_MOVE_PICK);
}

void Task_Update(void)
{
    /* 先让两个执行器各推进一拍，再判状态 */
    Chassis_Update();
    Gripper_Update();

    Task_Run();

    s_ticks++;

    /* 任何状态停太久都判超时，防止电机堵转/机械卡死时一直耗着 */
    if (s_ticks > STATE_TIMEOUT_TICKS)
    {
        if (s_state != TASK_DONE && s_state != TASK_ERROR && s_state != TASK_IDLE)
        {
            Task_Enter(TASK_ERROR);
        }
    }

    /* 放在最后：本拍的位置、速度、占空比都已经是最新的 */
    Debug_Update();
}

TaskState_t Task_GetState(void)
{
    return s_state;
}
