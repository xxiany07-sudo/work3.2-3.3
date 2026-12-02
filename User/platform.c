#include "platform.h"
#include "car_config.h"
#include "servo_driver.h"

/*
 * 云台舵机（TIM3_CH2 / PA7）
 *
 * 只有一个目标位置 PLATFORM_DROP_US = 650us，就是"转 180 度放下"。
 * 和夹爪一样简单：没有斜坡、没有状态机，Move 一次就给 650。
 *
 * 和夹爪唯一的区别是"上电不给信号"：
 *   Platform_Init 什么都不做，PWM 不启动，
 *   所以上电时云台机构完全不动，它停在哪就是哪。
 *
 * 这里额外做一件事：整条时间线自己数，不依赖状态机的 s_ticks。
 *
 *   0                     PLATFORM_RUN_TICKS            +AFTER_CUT_TICKS
 *   |--- 给 650，等它转 -----------------|-- 断电，等它落稳 --|
 *                                        ^                    ^
 *                                    Platform_Stop()    IsSettled() = 1
 *
 * 这样云台的动作和 MG513 可以彻底并行：谁先完成都行，
 * 车到位时只需要问一句 Platform_IsSettled()，不用再从头计时。
 *
 * 引脚 PA7 和 PWM 模式由 CubeMX 生成（TIM3 Channel2 = PWM Generation CH2），
 * 这里不用重复配置。
 */

/*
 * 云台真正干活的条件：功能启用 且 没被"舵机总休眠"关掉。
 * SERVO_SLEEP_EN = 1 时（调底盘用），这一路和夹爪一起彻底静音：
 * 不给信号、不动作、不抢 5V，状态机在 TASK_PLATFORM 当拍就过。
 */
#define PLATFORM_ACTIVE   (PLATFORM_EN && !SERVO_SLEEP_EN)

#define PLATFORM_CH   TIM_CHANNEL_2

static uint8_t  s_started   = 0;   /* 1 = PWM 已经起过了 */
static uint8_t  s_counting  = 0;   /* 1 = 还在等它转 */
static uint8_t  s_run_done  = 0;   /* 1 = 转的时间够了 */
static uint8_t  s_cut       = 0;   /* 1 = 已经断电 */
static uint32_t s_ticks     = 0;   /* Move 之后过了多少拍 */
static uint32_t s_cut_ticks = 0;   /* 断电之后又过了多少拍 */

void Platform_Init(void)
{
    /* 不给舵机任何信号，机构保持原位（休眠时也走这里，效果一样） */
    s_started   = 0;
    s_counting  = 0;
    s_run_done  = 0;
    s_cut       = 0;
    s_ticks     = 0;
    s_cut_ticks = 0;
}

/*
 * 转到"放下"位置（650us），并把时间线清零重来。
 * 第一次调用才启动 PWM，之后只改 CCR —— 这样从上电到这一步之前，
 * 云台一直是完全没有信号的失力状态。
 *
 * 并行模式下这一步在发车那一拍就调，车还在走，云台已经开始转了。
 */
void Platform_Move(void)
{
#if PLATFORM_ACTIVE
    s_ticks     = 0;
    s_cut_ticks = 0;
    s_run_done  = 0;
    s_cut       = 0;
    s_counting  = 1;

    if (!s_started)
    {
        s_started = 1;
        Servo_Init(PLATFORM_CH, PLATFORM_DROP_US);
    }
    else
    {
        Servo_SetPulse(PLATFORM_CH, PLATFORM_DROP_US);
    }
#endif
}

/* 每 10ms 调一次：数转的时间，到点断电，再数断电后的静置时间 */
void Platform_Update(void)
{
#if !PLATFORM_ACTIVE
    return;
#else
    /* 第一段：等它转 */
    if (s_counting)
    {
        s_ticks++;
        if (s_ticks >= PLATFORM_RUN_TICKS)
        {
            s_counting = 0;     /* 停止计数，避免无限增长 */
            s_run_done = 1;

#if PLATFORM_CUT_EN
            Platform_Stop();    /* 转够了就断电，不等 MG513 到位 */
#endif
        }
    }

    /* 第二段：断电后静置（只有断过电才开始数） */
    if (s_cut)
    {
        s_cut_ticks++;
    }
#endif
}

/* 1 = 转的时间够了 */
uint8_t Platform_IsRun(void)
{
#if PLATFORM_ACTIVE
    return s_run_done;
#else
    return 1;
#endif
}

/*
 * 1 = 云台这边彻底完事了，可以松爪。
 *   断电模式：已经断电，并且断电后静置够 PLATFORM_AFTER_CUT_TICKS
 *   不断电模式：只要转的时间够了
 *   云台没启用 / 舵机休眠：永远是 1（状态机当拍放行）
 */
uint8_t Platform_IsSettled(void)
{
#if !PLATFORM_ACTIVE
    return 1;
#elif !PLATFORM_CUT_EN
    return s_run_done;
#else
    return (s_cut && (s_cut_ticks >= PLATFORM_AFTER_CUT_TICKS)) ? 1u : 0u;
#endif
}

/*
 * 断电：停掉 PWM，舵机不再出力。
 * 好处是不发热、不耗电、不和夹爪抢 5V；
 * 代价是没有保持力，机构会被砝码或弹簧带着走。
 */
void Platform_Stop(void)
{
    Servo_Stop(PLATFORM_CH);
    s_started = 0;          /* 下次 Platform_Move 要重新起 PWM */

    if (!s_cut)             /* 只记第一次，重复调用不重置静置计时 */
    {
        s_cut       = 1;
        s_cut_ticks = 0;
    }
}
