#include "10ms_interrupt.h"
#include "car_config.h"
#include "tim.h"

static volatile uint8_t  s_ready = 0;
static volatile uint32_t s_tick  = 0;

void Tick10ms_Init(void)
{
    s_ready = 0;
    s_tick  = 0;
    HAL_TIM_Base_Start_IT(&htim4);
}

uint8_t Tick10ms_IsReady(void)
{
    return s_ready;
}

void Tick10ms_Clear(void)
{
    s_ready = 0;
}

uint32_t Tick10ms_GetTick(void)
{
    return s_tick;
}

/*
 * TIM4 更新中断（100Hz）
 * 这里只做一件事：置标志 + 计数。
 * 所有 PID、舵机斜坡、状态机都在主循环里跑，
 * 中断里写业务逻辑会拖长中断时间，还会和主循环抢变量。
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4)
    {
        s_ready = 1;
        s_tick++;
    }
}
