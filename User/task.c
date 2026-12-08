#include "task.h"
#include "car_config.h"
#include "10ms_interrupt.h"
#include "chassis.h"
#include "gripper.h"
#include "platform.h"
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
 *
 * 当前流程（砝码一开始就在爪上的起始位置，所以没有取货动作）：
 *   GRIP_OPEN(松开保持1s) -> GRIP_CLOSE(夹紧+等到位)
 *   -> MOVE_PLACE(270mm) -> PLATFORM(云台转650) -> DROP(松爪) -> MOVE_HOME(0) -> DONE
 */
static void Task_Run(void)
{
    switch (s_state)
    {
    case TASK_IDLE:
        break;

    case TASK_GRIP_OPEN:
        if (!s_entered)
        {
            s_entered = 1;
            Gripper_Open();         /* 2200us，确保上电是全开状态 */
        }
        /* 张开后先停 1s：等机构停稳、也给人一个"要开始动了"的提示 */
        if (s_ticks >= GRIPPER_OPEN_HOLD_TICKS)
        {
            Task_Enter(TASK_GRIP_CLOSE);
        }
        break;

    case TASK_GRIP_CLOSE:
        if (!s_entered)
        {
            s_entered = 1;
            Gripper_Close();        /* 2000us，夹住砝码 */
        }
        /* 等爪子真正夹稳再发车，否则起步的冲击会把砝码甩出去 */
        if (s_ticks >= GRIPPER_SETTLE_TICKS)
        {
            Task_Enter(TASK_MOVE_PLACE);
        }
        break;

    case TASK_MOVE_PLACE:
        if (!s_entered)
        {
            s_entered = 1;
            Chassis_MoveToMm(SITE_PLACE_MM);

#if PLATFORM_PARALLEL_EN
            /* 并行：发车这一拍就把云台放出去，车走的这几秒里它自己转完、
             * 自己断电、自己静置。车到位时通常已经全部完成。 */
            Platform_Move();
#endif
        }
        if (Chassis_IsArrived())
        {
            Task_Enter(TASK_PLATFORM);
        }
        break;

    case TASK_PLATFORM:
        /* 进入这个状态 = MG513 已经到位（条件一满足）。
         * 但不代表能松爪：还要等云台"断电 + 断电后静置 1s"做完（条件二）。
         * 这两个条件是 AND 关系，缺一不可，所以这里只判 IsSettled()。
         *
         * 云台的计时在 platform.c 里自己数，跨状态不清零：
         *   并行时它可能在行车途中就断电静置完了 —— 那就一拍通过；
         *   车比云台快时它就还没完 —— 这里就会继续等，不会提前松。 */
#if !PLATFORM_PARALLEL_EN
        /* 串行模式：云台到这一步才开始转 */
        if (!s_entered)
        {
            s_entered = 1;
            Platform_Move();
        }
#endif
        if (Platform_IsSettled())
        {
            Task_Enter(TASK_DROP);
        }
        break;

    case TASK_DROP:
        if (!s_entered)
        {
            s_entered = 1;
            Gripper_Release();      /* 2100us，张开到放下位，砝码落下 */
        }
        /* 张开需要时间，等 GRIPPER_SETTLE_TICKS 拍（500ms）再返程。
         * 舵机休眠时爪子根本不会动，这一等没意义，直接返程 */
        if (Gripper_IsAsleep() || s_ticks >= GRIPPER_SETTLE_TICKS)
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
            Chassis_Stop();     /* 急停，舵机保持当前状态不动作 */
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
    Platform_Init();
    Debug_Init();

    s_state   = TASK_IDLE;
    s_entered = 0;
    s_ticks   = 0;
}

void Task_Start(void)
{
    if (Gripper_IsAsleep())
    {
        /* 舵机休眠：跳过夹爪两步，上电直接发车，整台车只剩 MG513 在动 */
        Task_Enter(TASK_MOVE_PLACE);
    }
    else
    {
        /* 正常流程：先保持松开 1s，再夹紧，夹住了才发车 */
        Task_Enter(TASK_GRIP_OPEN);
    }
}

void Task_Update(void)
{
    /* 先让执行器推进一拍，再判状态 */
    Chassis_Update();
    Platform_Update();      /* 云台的计时（并行时从发车那拍就开始数） */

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
