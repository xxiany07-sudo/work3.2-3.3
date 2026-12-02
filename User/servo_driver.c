#include "servo_driver.h"
#include "car_config.h"
#include "tim.h"

static uint16_t s_current = 0;

/* 舵机只认 500~2500us，超范围会被顶死，必须钳住 */
static uint16_t Servo_Clamp(uint16_t us)
{
    if (us < SERVO_MIN_US)
    {
        return SERVO_MIN_US;
    }
    if (us > SERVO_MAX_US)
    {
        return SERVO_MAX_US;
    }
    return us;
}

/*
 * 启动 50Hz PWM 并给出第一帧脉宽。
 * 注意：这里的 start_us 会立刻生效，舵机会直接跳过去。
 * 要做限速就别直接给目标值，上层自己拆成小步调 Servo_SetPulse。
 */
void Servo_Init(uint16_t start_us)
{
    uint16_t us = Servo_Clamp(start_us);

    s_current = us;

    /* 先写 CCR 再启动 PWM：反过来的话启动后第一个周期 CCR 还是 0，
     * 会输出一个 0us 脉冲，舵机可能抽一下 */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, us);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
}

/* 立即改脉宽（会跳变），只给限速逻辑一小步一小步调用 */
void Servo_SetPulse(uint16_t us)
{
    us = Servo_Clamp(us);
    s_current = us;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, us);
}

uint16_t Servo_GetPulse(void)
{
    return s_current;
}

/*
 * 停掉 PWM 输出。
 * 舵机收不到信号就失力，既不动作也不耗电、不抖，
 * 也不会去抢降压模块那点电流 —— 单独调底盘时用它把舵机彻底摘出去。
 * 注意：失力意味着它保持不住位置，会被砝码或弹簧带着走。
 */
void Servo_Stop(void)
{
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
}
