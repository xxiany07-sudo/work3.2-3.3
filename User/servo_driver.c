#include "servo_driver.h"
#include "car_config.h"
#include "tim.h"

static uint16_t s_current = 0;
static uint16_t s_target  = 0;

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

void Servo_Init(uint16_t start_us)
{
    uint16_t us = Servo_Clamp(start_us);

    s_current = us;
    s_target  = us;

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, us);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
}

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

void Servo_RampTo(uint16_t target_us)
{
    s_target = Servo_Clamp(target_us);
}

uint8_t Servo_IsSettled(void)
{
    return (uint8_t)(s_current == s_target);
}

/*
 * 舵机内部是纯 P 控制，指令给阶跃它会全速冲过去再甩回来。
 * 所以每次只走 SERVO_RAMP_US（25us ≈ 2.7 度），
 * 相当于用软件给它做了一条速度曲线。
 */
void Servo_Update(void)
{
    uint16_t next = s_current;

    if (s_target > s_current)
    {
        if ((uint16_t)(s_target - s_current) > SERVO_RAMP_US)
        {
            next = (uint16_t)(s_current + SERVO_RAMP_US);
        }
        else
        {
            next = s_target;
        }
    }
    else if (s_target < s_current)
    {
        if ((uint16_t)(s_current - s_target) > SERVO_RAMP_US)
        {
            next = (uint16_t)(s_current - SERVO_RAMP_US);
        }
        else
        {
            next = s_target;
        }
    }

    if (next != s_current)
    {
        Servo_SetPulse(next);
    }
}
