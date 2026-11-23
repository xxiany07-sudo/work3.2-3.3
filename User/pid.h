#ifndef __PID_H
#define __PID_H

#include "main.h"

typedef struct
{
    float KP;
    float KI;
    float KD;
    float fdb;          /* 反馈值 */
    float ref;          /* 目标值 */
    float cur_error;    /* 积分累计 */
    float error[2];     /* error[0] 本次，error[1] 上次 */
    float output;
    float outputMax;
    float outputMin;
} PID_t;

void PID_Param_init(PID_t *pid);
void PID_Calc(PID_t *pid);

#endif
