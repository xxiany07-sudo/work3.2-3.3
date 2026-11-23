#include "chassis.h"
#include "car_config.h"
#include "motor_driver.h"
#include "pid.h"

/*
 * 双环结构：位置环（外）-> 速度环（内）
 * 外环输出不是占空比，而是"这一拍该跑多少 count"，喂给内环当目标。
 * 单位链条：count(位置误差) -> count/10ms(速度指令) -> CCR(占空比)
 */

static PID_t   s_pos_pid;
static PID_t   s_spd_pid;

static int32_t s_target_counts = 0;
static uint8_t s_moving        = 0;    /* 1=正在走，0=停 */
static uint8_t s_arrived       = 1;    /* 1=已到位 */
static uint8_t s_hold_cnt      = 0;    /* 连续在容差内的拍数 */

static void PID_Reset(PID_t *pid)
{
    pid->fdb       = 0.0f;
    pid->ref       = 0.0f;
    pid->cur_error = 0.0f;
    pid->error[0]  = 0.0f;
    pid->error[1]  = 0.0f;
    pid->output    = 0.0f;
}

void Chassis_Init(void)
{
    /* 外环：位置 -> 速度指令，输出限幅决定巡航速度 */
    s_pos_pid.KP        = POS_KP;
    s_pos_pid.KI        = POS_KI;
    s_pos_pid.KD        = POS_KD;
    s_pos_pid.outputMax = SPEED_REF_MAX;
    s_pos_pid.outputMin = SPEED_REF_MIN;
    PID_Reset(&s_pos_pid);

    /* 内环：速度 -> 占空比 */
    s_spd_pid.KP        = SPD_KP;
    s_spd_pid.KI        = SPD_KI;
    s_spd_pid.KD        = SPD_KD;
    s_spd_pid.outputMax = (float)PWM_MAX;
    s_spd_pid.outputMin = (float)PWM_MIN;
    PID_Reset(&s_spd_pid);

    Motor_Init();

    s_target_counts = 0;
    s_moving        = 0;
    s_arrived       = 1;
    s_hold_cnt      = 0;
}

void Chassis_MoveToMm(float mm)
{
    s_target_counts = CHASSIS_SIGN * MM_TO_COUNTS(mm);

    /* 换目标时把两个环的积分和误差清掉，避免上一段的积累带过来 */
    PID_Reset(&s_pos_pid);
    PID_Reset(&s_spd_pid);

    s_moving   = 1;
    s_arrived  = 0;
    s_hold_cnt = 0;
}

void Chassis_Stop(void)
{
    s_moving  = 0;
    s_arrived = 1;          /* 让等待方不会再卡住 */
    Motor_Brake();
}

void Chassis_Update(void)
{
    /* 编码器每个周期都必须读一次，不管走不走，否则增量会丢 */
    int16_t delta = (int16_t)(CHASSIS_SIGN * Motor_ReadDelta());
    int32_t pos;

    if (!s_moving)
    {
        return;
    }

    pos = CHASSIS_SIGN * Motor_GetPosition();

    /* 外环：位置误差 -> 速度指令 */
    s_pos_pid.ref = (float)s_target_counts;
    s_pos_pid.fdb = (float)pos;
    PID_Calc(&s_pos_pid);

    /* 内环：速度指令 -> 占空比 */
    s_spd_pid.ref = s_pos_pid.output;
    s_spd_pid.fdb = (float)delta;
    PID_Calc(&s_spd_pid);

    {
        int32_t duty = (int32_t)s_spd_pid.output;
        int32_t err  = s_target_counts - pos;
        int32_t tol  = MM_TO_COUNTS(ARRIVE_TOL_MM);

        if (err <= tol && err >= -tol)
        {
            /* 进容差还不算到位，要连续几拍都在里面，防止高速穿过时误判 */
            if (++s_hold_cnt >= ARRIVE_CONFIRM_TICKS)
            {
                s_moving  = 0;
                s_arrived = 1;
                Motor_Brake();
                return;
            }
        }
        else
        {
            s_hold_cnt = 0;

            /* 死区补偿：PID 算出来的占空比推不动电机，补到能起步的值 */
            if (duty > 0 && duty < MOTOR_DEADZONE)
            {
                duty = MOTOR_DEADZONE;
            }
            else if (duty < 0 && duty > -MOTOR_DEADZONE)
            {
                duty = -MOTOR_DEADZONE;
            }
        }

        Motor_SetDuty(duty);
    }
}

uint8_t Chassis_IsArrived(void)
{
    return s_arrived;
}

float Chassis_GetPosMm(void)
{
    return COUNTS_TO_MM(CHASSIS_SIGN * Motor_GetPosition());
}

int32_t Chassis_GetPosCounts(void)
{
    return CHASSIS_SIGN * Motor_GetPosition();
}

/* 调参快照：把双环的四个关键量一次拷出去 */
void Chassis_GetDebug(ChassisDebug_t *d)
{
    d->target_mm = COUNTS_TO_MM(s_target_counts);
    d->pos_mm    = COUNTS_TO_MM(CHASSIS_SIGN * Motor_GetPosition());
    d->pos_out   = s_pos_pid.output;
    d->spd_fdb   = s_spd_pid.fdb;
    /* 停车时占空比已经是 0，别把最后一拍的残值打出去误导看曲线的人 */
    d->spd_out   = s_moving ? s_spd_pid.output : 0.0f;
}
