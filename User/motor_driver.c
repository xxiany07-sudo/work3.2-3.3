#include "motor_driver.h"
#include "car_config.h"
#include "tim.h"

static int32_t  s_position = 0;    /* 累计计数 */
static uint16_t s_last_cnt = 0;    /* 上一次 CNT，用于求增量 */

/* ------------------------------------------------------------------ */
/*  初始化                                                            */
/*  顺序很重要：先把输出全部拉低，再抬 STBY，避免上电瞬间电机窜一下    */
/* ------------------------------------------------------------------ */
void Motor_Init(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);

    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(&htim2, 0);

    s_position = 0;
    s_last_cnt = 0;
}

/* ------------------------------------------------------------------ */
/*  占空比 + 方向                                                      */
/*  上层约定：duty > 0 = 车前进，duty < 0 = 车后退，绝对值是 CCR      */
/*  硬件到底哪边算前进由 MOTOR_SIGN 决定，只在进函数这一下翻转，      */
/*  这样上层所有信号（目标/反馈/指令）都是同号的，VOFA 上不会有负数。  */
/* ------------------------------------------------------------------ */
void Motor_SetDuty(int32_t duty)
{
    duty *= MOTOR_SIGN;

    if (duty > PWM_MAX)
    {
        duty = PWM_MAX;
    }
    if (duty < PWM_MIN)
    {
        duty = PWM_MIN;
    }

    if (duty >= 0)
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
        duty = -duty;
    }

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)duty);
}

/* ------------------------------------------------------------------ */
/*  读增量                                                            */
/*  htim2 是 16 位且 ARR=65535，一直自由计数，跨 0 会跳变，           */
/*  所以要做一次 65536 环绕修正。                                      */
/*  每个控制周期必须调用且只调用一次，否则下一次增量会失真。           */
/* ------------------------------------------------------------------ */
int16_t Motor_ReadDelta(void)
{
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    int32_t  d   = (int32_t)now - (int32_t)s_last_cnt;

    if (d > 32767)
    {
        d -= 65536;
    }
    else if (d < -32768)
    {
        d += 65536;
    }

    s_last_cnt  = now;
    s_position += d;

    return (int16_t)d;
}

int32_t Motor_GetPosition(void)
{
    return s_position;
}

void Motor_ResetPosition(void)
{
    s_position = 0;
}

/* 两个方向脚都拉低 = 输出高阻，轮子自由滑行 */
void Motor_Brake(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
}

/*
 * 短路制动：AIN1 和 AIN2 同时拉高，TB6612 把电机两端短接。
 * 反电动势被自己吃掉，几十毫秒就停住，不会像滑行那样冲出去。
 * 定点任务必须用这个，否则 100mm/s 的余速能滑出几十毫米。
 */
void Motor_ShortBrake(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
}
