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
static int32_t s_last_duty     = 0;    /* 真正下发给电机的 CCR（含死区补偿后） */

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
    s_last_duty     = 0;
}

void Chassis_MoveToMm(float mm)
{
    /* 内部一律用「前进为正」的物理量，不再乘极性 */
    s_target_counts = MM_TO_COUNTS(mm);

    /* 换目标时把两个环的积分和误差清掉，避免上一段的积累带过来 */
    PID_Reset(&s_pos_pid);
    PID_Reset(&s_spd_pid);

    s_moving    = 1;
    s_arrived   = 0;
    s_hold_cnt  = 0;
    s_last_duty = 0;
}

void Chassis_Stop(void)
{
    s_moving    = 0;
    s_arrived   = 1;        /* 让等待方不会再卡住 */
    s_last_duty = 0;
    Motor_ShortBrake();
}

void Chassis_Update(void)
{
    /* 编码器每个周期都必须读一次，不管走不走，否则增量会丢 */
    int16_t delta = (int16_t)(ENC_SIGN * Motor_ReadDelta());
    int32_t pos;

    if (!s_moving)
    {
        return;
    }

    pos = ENC_SIGN * Motor_GetPosition();

    /* 外环：位置误差 -> 速度指令 */
    s_pos_pid.ref = (float)s_target_counts;
    s_pos_pid.fdb = (float)pos;
    PID_Calc(&s_pos_pid);

    /* 内环：速度指令 -> 占空比 */
    s_spd_pid.ref = s_pos_pid.output;
    s_spd_pid.fdb = (float)delta;
    PID_Calc(&s_spd_pid);

    {
        int32_t duty   = (int32_t)s_spd_pid.output;
        int32_t err    = s_target_counts - pos;
        int32_t tol    = MM_TO_COUNTS(ARRIVE_TOL_MM);
        int32_t need   = (err > 0) ? 1 : -1;    /* 车该往哪边开 */
        uint8_t pos_in = (err <= tol && err >= -tol) ? 1 : 0;
        uint8_t spd_in = (delta < ARRIVE_SPD_TOL && delta > -ARRIVE_SPD_TOL) ? 1 : 0;

        if (pos_in)
        {
            /* 一进容差立刻断动力，让它靠短路制动停在容差里。
             * 以前这里把内环输出照旧交给电机，车带着 100mm/s 冲出容差，
             * 下一拍误差反号、死区补偿又反向满推，追回来再冲出去——
             * 那个 100Hz 的剧烈抖动就是这么来的。 */
            if (spd_in)
            {
                if (++s_hold_cnt >= ARRIVE_CONFIRM_TICKS)
                {
                    s_moving    = 0;
                    s_arrived   = 1;
                    s_last_duty = 0;
                    Motor_ShortBrake();
                    return;
                }
            }
            else
            {
                /* 余速还高，先刹住，等它慢下来再数拍 */
                s_hold_cnt = 0;
            }

            s_last_duty = 0;
            Motor_ShortBrake();
            return;
        }

        s_hold_cnt = 0;

        /*
         * 死区补偿：PID 算出来的力度不够电机起动值时，直接抬到 MOTOR_DEADZONE。
         *
         * 判"推力够不够"必须比绝对值：duty 和 need 同号时 duty*need = |duty|。
         * 原来写的是 duty < MOTOR_DEADZONE，反方向时 duty 是负数，
         * 这个条件恒成立，于是任何负指令都被压低成 -150，
         * 返程全程只有 16.7% 占空比，车速上不去，PID 输出再大也没用。
         */
        if (duty * need > 0)
        {
            if (duty * need < MOTOR_DEADZONE)
            {
                duty = MOTOR_DEADZONE * need;
            }
        }

        s_last_duty = duty;
        Motor_SetDuty(duty);
    }
}

uint8_t Chassis_IsArrived(void)
{
    return s_arrived;
}

float Chassis_GetPosMm(void)
{
    return COUNTS_TO_MM(ENC_SIGN * Motor_GetPosition());
}

int32_t Chassis_GetPosCounts(void)
{
    return ENC_SIGN * Motor_GetPosition();
}

/* 调参快照：把双环的四个关键量一次拷出去 */
void Chassis_GetDebug(ChassisDebug_t *d)
{
    d->target_mm = COUNTS_TO_MM(s_target_counts);
    d->pos_mm    = COUNTS_TO_MM(ENC_SIGN * Motor_GetPosition());
    d->pos_out   = s_pos_pid.output;
    d->spd_fdb   = s_spd_pid.fdb;
    /* 第 5 通道给真正写进 TIM1 的 CCR（死区补偿之后），不是 PID 的输出。
     * 两者会差很多：PID 要 899、实际只给 150 的时候，
     * 打 PID 的值会让人误以为电机已经满占空比了。 */
    d->spd_out   = (float)s_last_duty;
}
