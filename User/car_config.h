#ifndef __CAR_CONFIG_H
#define __CAR_CONFIG_H

/*
 * ============================================================
 *  参数表：所有标定值只允许出现在这个文件里
 *  标定流程：改这里 -> 重新编译 -> 烧录，逻辑代码一行不用动
 * ============================================================
 */

/* ================= 1. 里程标定 ================= */
#define WHEEL_DIAMETER_MM        65.0f
#define ENCODER_COUNTS_PER_REV   1560.0f
#define PI_F                     3.14159265f

/* 每毫米多少 count：1560 / (3.14159 * 65) = 7.639 count/mm */
#define COUNTS_PER_MM   (ENCODER_COUNTS_PER_REV / (PI_F * WHEEL_DIAMETER_MM))

#define MM_TO_COUNTS(mm)   ((int32_t)((mm) * COUNTS_PER_MM))
#define COUNTS_TO_MM(c)    ((float)(c) / COUNTS_PER_MM)

/* 编码器方向：轮子向前转时位置变大填 +1，变小填 -1 */
#define CHASSIS_SIGN   (+1)

/* ================= 2. 站点位置（mm，上电处为 0） ================= */
#define SITE_HOME_MM     0.0f
#define SITE_PICK_MM     120.0f     /* TODO 实测取货台位置 */
#define SITE_PLACE_MM    560.0f     /* TODO 实测置物台位置 */

/* ================= 3. 位置环（外环） ================= */
#define POS_KP   0.02f
#define POS_KI   0.00f
#define POS_KD   0.01f

/* 位置环的输出单位是 counts/10ms，也就是速度指令
 * 8  -> 800 count/s -> 30 rpm
 * 16 -> 1600 count/s -> 60 rpm  */
#define SPEED_REF_MAX    16.0f
#define SPEED_REF_MIN   (-16.0f)

/* ================= 4. 速度环（内环） ================= */
#define SPD_KP   4.0f
#define SPD_KI   0.3f
#define SPD_KD   0.0f

#define PWM_MAX      899
#define PWM_MIN     (-899)

/* 死区补偿：PID 算出来太小推不动电机，补到这个值再输出
 * MG513 约 8%~10% 占空比才起步，899 * 0.09 = 80 */
#define MOTOR_DEADZONE   80

/* ================= 5. 到位判据 ================= */
#define ARRIVE_TOL_MM         1.5f
#define ARRIVE_CONFIRM_TICKS  3

/* ================= 6. 夹爪舵机 ================= */
#define SERVO_MIN_US           500
#define SERVO_MAX_US           2500
#define SERVO_RAMP_US          25      /* 每 10ms 变化多少 us */
#define GRIPPER_OPEN_US        1800    /* TODO 实测张开脉宽 */
#define GRIPPER_CLOSE_US       1200    /* TODO 实测夹紧脉宽 */
#define GRIPPER_SETTLE_TICKS   20      /* 到位后再等 200ms 让它真的到位 */

/* ================= 7. 时间 ================= */
#define TICK_MS               10
#define STATE_TIMEOUT_TICKS   1000     /* 单个状态超过 10s 判超时 */

/* ================= 8. 调参用的串口波形（VOFA+ FireWater） =================
 * 1 = 打开，每 DEBUG_PERIOD_TICKS 拍打印一行 "目标,反馈,外环,内环"；
 * 0 = 整个模块编译成空函数，不占 flash 也不占串口时间。
 * 调完参数记得改成 0 再烧最终版。 */
#define DEBUG_ENABLE          1
#define DEBUG_PERIOD_TICKS    10       /* 10 拍 = 100 ms = 10 Hz */

#endif
