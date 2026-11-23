#include "gripper.h"
#include "car_config.h"
#include "servo_driver.h"

static uint8_t s_settle = 0;    /* 到位后已经等了几拍 */

void Gripper_Init(void)
{
    Servo_Init(GRIPPER_OPEN_US);   /* 上电就张着嘴，不会夹着东西堵转 */
    s_settle = 0;
}

void Gripper_Open(void)
{
    Servo_RampTo(GRIPPER_OPEN_US);
    s_settle = 0;
}

void Gripper_Close(void)
{
    Servo_RampTo(GRIPPER_CLOSE_US);
    s_settle = 0;
}

uint8_t Gripper_IsBusy(void)
{
    if (!Servo_IsSettled())
    {
        return 1;
    }
    if (s_settle < GRIPPER_SETTLE_TICKS)
    {
        return 1;
    }
    return 0;
}

/*
 * 舵机不会告诉你它到没到，只能靠时间判断：
 * 先等斜坡走完，再多等 GRIPPER_SETTLE_TICKS 让爪子真的夹住/松开。
 */
void Gripper_Update(void)
{
    Servo_Update();

    if (Servo_IsSettled())
    {
        if (s_settle < GRIPPER_SETTLE_TICKS)
        {
            s_settle++;
        }
    }
    else
    {
        s_settle = 0;
    }
}
