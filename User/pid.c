#include "pid.h"

void PID_Param_init(PID_t *pid)
{
    pid->KP = 4.0f;
    pid->KI = 4.4f;
    pid->KD = 0.8f;
    pid->fdb = 0.0f;
    pid->ref = 0.0f;
    pid->cur_error = 0.0f;
    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
    pid->output = 0.0f;
    pid->outputMax = 1000.0f;
    pid->outputMin = 0.0f;
}

void PID_Calc(PID_t *pid)
{
    pid->error[1] = pid->error[0];              /* 上一次误差 */
    pid->error[0] = pid->ref - pid->fdb;        /* 本次误差 */

    pid->cur_error += pid->error[0];            /* 积分累积 */

    pid->output = pid->KP * pid->error[0]
                + pid->KI * pid->cur_error
                + pid->KD * (pid->error[0] - pid->error[1]);

    /* 限幅 + 抗积分饱和：输出已经顶满，就把这次积分退回去 */
    if (pid->output > pid->outputMax)
    {
        pid->output = pid->outputMax;
        pid->cur_error -= pid->error[0];
    }
    if (pid->output < pid->outputMin)
    {
        pid->output = pid->outputMin;
        pid->cur_error -= pid->error[0];
    }
}
