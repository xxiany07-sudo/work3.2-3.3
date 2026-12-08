#include "gripper.h"
#include "car_config.h"
#include "servo_driver.h"

/*
 * 夹爪舵机（TIM3_CH1 / PA6）就这么简单：给一个脉宽，它自己转过去。
 * 没有目标值、没有斜坡、没有忙等待 —— 上层要开就调 Open，要合就调 Close。
 *
 * 额外加了一个"休眠"状态：
 *   休眠时完全不输出 PWM，舵机失力、不动作、不耗电、不抢 5V。
 *   单独调 MG513 或单独调云台的时候用它把夹爪这一路摘出去，
 *   免得它在关键时刻抖一下，或者把降压模块的电压拉塌。
 */

#define GRIPPER_CH   TIM_CHANNEL_1

static uint8_t s_asleep = 0;    /* 1 = 休眠，所有舵机动作都是空转 */

void Gripper_Init(void)
{
#if SERVO_SLEEP_EN
    /* 休眠模式：上电就不给信号，舵机保持失力状态 */
    s_asleep = 1;
    Servo_Stop(GRIPPER_CH);
#else
    /* 正常模式：上电给"松开"值，让舵机停在机械原位。
     * 爪子本来就是张开的，这一帧几乎不动；
     * 给信号而不是干脆不给，是为了让它有保持力，不会被震动带跑。 */
    s_asleep = 0;
    Servo_Init(GRIPPER_CH, GRIPPER_OPEN_US);
#endif
}

/* 进入休眠：停 PWM，舵机立刻失力停住 */
void Gripper_Sleep(void)
{
    s_asleep = 1;
    Servo_Stop(GRIPPER_CH);
}

/* 退出休眠：重新起 PWM，回到松开位置 */
void Gripper_Wake(void)
{
    if (!s_asleep)
    {
        return;
    }
    s_asleep = 0;
    Servo_Init(GRIPPER_CH, GRIPPER_OPEN_US);
}

uint8_t Gripper_IsAsleep(void)
{
    return s_asleep;
}

void Gripper_Open(void)
{
    if (s_asleep)
    {
        return;
    }
    Servo_SetPulse(GRIPPER_CH, GRIPPER_OPEN_US);
}

/* 放下砝码：只张到 2100，不到全开 2200。
 * 开口越小，砝码离开爪口时的姿态越稳，落点偏差越小。 */
void Gripper_Release(void)
{
    if (s_asleep)
    {
        return;
    }
    Servo_SetPulse(GRIPPER_CH, GRIPPER_RELEASE_US);
}

void Gripper_Close(void)
{
    if (s_asleep)
    {
        return;
    }
    Servo_SetPulse(GRIPPER_CH, GRIPPER_CLOSE_US);
}
