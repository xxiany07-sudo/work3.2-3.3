#include "debug_print.h"
#include "car_config.h"
#include "chassis.h"

#if (DEBUG_ENABLE)

#include <stdio.h>

static uint8_t s_cnt = 0;      /* 节流计数器 */

void Debug_Init(void)
{
    s_cnt = 0;
}

/*
 * 格式和作业四 task1.1 一致：逗号分隔、\r\n 结尾。
 * 通道含义：
 *   1 位置目标 mm
 *   2 位置反馈 mm      —— 和通道 1 一起看到位/超调
 *   3 外环输出         —— 就是速度指令（counts/10ms），看减速曲线
 *   4 内环反馈         —— 实际速度（counts/10ms），看内环跟不跟得上
 *   5 内环输出         —— 占空比 CCR，看有没有顶到 899 饱和
 *
 * 打印是阻塞的：115200 下约 27 字符 ≈ 2.3 ms。
 * 所以只在每 DEBUG_PERIOD_TICKS 拍打一次，不要每拍都打。
 */
void Debug_Update(void)
{
    ChassisDebug_t d;

    if (++s_cnt < DEBUG_PERIOD_TICKS)
    {
        return;
    }
    s_cnt = 0;

    Chassis_GetDebug(&d);

    printf("%.1f,%.1f,%.2f,%.1f,%.0f\r\n",
           d.target_mm,
           d.pos_mm,
           d.pos_out,
           d.spd_fdb,
           d.spd_out);
}

#else   /* DEBUG_ENABLE == 0：留空壳，调用点不用改 */

void Debug_Init(void)
{
}

void Debug_Update(void)
{
}

#endif
