#include "servo_driver.h"
#include "car_config.h"
#include "tim.h"

/*
 * 一个 TIM3 带两路舵机：
 *   CH1 / PA6 -> 夹爪
 *   CH2 / PA7 -> 云台
 * 两路共用同一个时基（PSC=71, ARR=19999 -> 1 count = 1us，周期 20ms），
 * 所以只需要给每个通道传通道号，其余参数完全一样。
 */

#define SERVO_CH_NUM   4

static uint16_t s_current[SERVO_CH_NUM];

/* TIM_CHANNEL_1..4 的宏值是 0x00 / 0x04 / 0x08 / 0x0C，
 * 右移 2 位正好落到 0..3，拿它当下标，省掉一串 if */
static uint8_t Servo_Idx(uint32_t ch)
{
    uint8_t i = (uint8_t)(ch >> 2);
    return (i < SERVO_CH_NUM) ? i : 0;
}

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
 * 启动某一通道的 50Hz PWM 并给出第一帧脉宽。
 * 注意：这里的 start_us 会立刻生效，舵机会直接跳过去。
 * 要做限速就别直接给目标值，上层自己拆成小步调 Servo_SetPulse。
 */
void Servo_Init(uint32_t ch, uint16_t start_us)
{
    uint16_t us = Servo_Clamp(start_us);

    s_current[Servo_Idx(ch)] = us;

    /* 先写 CCR 再启动 PWM：反过来的话启动后第一个周期 CCR 还是 0，
     * 会输出一个 0us 脉冲，舵机可能抽一下 */
    __HAL_TIM_SET_COMPARE(&htim3, ch, us);
    HAL_TIM_PWM_Start(&htim3, ch);
}

/* 立即改脉宽（会跳变） */
void Servo_SetPulse(uint32_t ch, uint16_t us)
{
    us = Servo_Clamp(us);
    s_current[Servo_Idx(ch)] = us;
    __HAL_TIM_SET_COMPARE(&htim3, ch, us);
}

uint16_t Servo_GetPulse(uint32_t ch)
{
    return s_current[Servo_Idx(ch)];
}

/*
 * 停掉某一通道的 PWM 输出。
 * 舵机收不到信号就失力，既不动作也不耗电、不抖，
 * 也不会去抢降压模块那点电流 —— 单独调底盘时用它把舵机彻底摘出去。
 * 注意：失力意味着它保持不住位置，会被砝码或弹簧带着走。
 */
void Servo_Stop(uint32_t ch)
{
    HAL_TIM_PWM_Stop(&htim3, ch);
}
