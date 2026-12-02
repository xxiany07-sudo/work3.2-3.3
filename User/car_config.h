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

/*
 * ================= 极性（两个，互相独立）=================
 * 内部约定：所有位置、速度、指令一律「车前进 = 正」。
 * 硬件不听话的极性只在这两个宏里翻，逻辑代码里一个负号都不要写。
 *
 * ENC_SIGN   编码器：轮子向前转时原始计数变大填 +1，变小填 -1。
 *            只影响"反馈"，填错了位置会往反方向累加，车会飞出去。
 * MOTOR_SIGN 电机：占空比为正时车前进填 +1，车后退填 -1。
 *            只影响"输出"，填错了车会朝反方向跑。
 *
 * 注意：这两个是独立的。电机转向对，不代表编码器符号对；
 * 反过来也一样。改完只看 VOFA 第 2 通道是否往正方向涨。
 */
#define ENC_SIGN      (-1)
#define MOTOR_SIGN    (+1)

/* ================= 2. 站点位置（mm，上电处为 0） =================
 * 流程：张开 -> 夹紧 -> 前进到置物点放下 -> 退回起点。
 * 砝码一开始就在车上，不需要去取货台夹取，所以没有取货点。 */
#define SITE_HOME_MM     0.0f
#define SITE_PLACE_MM    290.0f     /* 前进 27cm */

/* ================= 3. 位置环（外环） ================= */
#define POS_KP   0.02f
#define POS_KI   0.00f
#define POS_KD   0.00f     /* 误差快速缩小时提前压低速度指令，抑制超调 */

/* 位置环的输出单位是 counts/10ms，也就是速度指令。
 * 换成 mm/s：乘 13.09（1 count = 0.1309 mm，再乘 100 把 10ms 换成 s）
 *   8 -> 105 mm/s
 *  10 -> 131 mm/s
 * 减速起点 = 限幅 / POS_KP：
 *  10/0.02 = 500 counts = 65 mm，120mm 的取货段刚好有足够减速区；
 *  原来给 16 时减速距离 105mm，等于全程满速冲过去，必超调。 */
#define SPEED_REF_MAX    20.0f
#define SPEED_REF_MIN   (-20.0f)

/* ================= 4. 速度环（内环） ================= */
#define SPD_KP   8.0f
#define SPD_KI   4.0f
#define SPD_KD   0.0f

#define PWM_MAX      899
#define PWM_MIN     (-899)

/* 死区补偿：PID 算出来太小推不动电机，补到这个值再输出
 * MG513 约 8%~10% 占空比才起步，899 * 0.09 = 80 */
#define MOTOR_DEADZONE   150

/* ================= 5. 到位判据 =================
 * 两条必须同时满足才算到位：
 *   1) 位置误差在 ARRIVE_TOL_MM 以内
 *   2) 本拍速度 |delta| < ARRIVE_SPD_TOL，也就是真的快停了
 *
 * 容差给 6mm 而不是 1.5mm：电机的低速能力约 100mm/s，一拍就走 1mm，
 * 想停在 1.5mm 里必然来回冲。6mm 对夹取任务完全够用（爪口有 40mm）。
 *
 * ARRIVE_SPD_TOL 单位是 counts/10ms：4 -> 约 52 mm/s。 */
#define ARRIVE_TOL_MM         4.0f
#define ARRIVE_SPD_TOL        4
#define ARRIVE_CONFIRM_TICKS  3

/* ================= 6. 舵机总开关（调试用） =================
 * SERVO_SLEEP_EN = 1：
 *   上电不给舵机信号，Gripper_Open/Close 变成空函数，
 *   状态机跳过夹爪两步、上电直接发车。
 *   车只剩 MG513 在动，方便在 VOFA 上单独看位置环/速度环，
 *   也不会出现舵机抢电流把降压模块拉塌、拖累底盘的情况。
 * SERVO_SLEEP_EN = 0：
 *   正常执行夹爪动作，正式跑比赛用这个。
 * 调完底盘一定要改回 0，否则比赛时爪子全程不动。 */
#define SERVO_SLEEP_EN         0

/* ================= 7. 夹爪舵机（TIM3_CH1 / PA6） =================
 * 只有两个位置，数值是实测出来的：
 *   1800us = 松开（爪子张开，砝码落下）
 *   1600us = 夹紧（爪子合拢，夹住砝码）
 *
 * 注意方向：数值小的是夹紧、数值大的是松开，跟直觉相反。
 * 1600 已经是"刚好夹住"的位置，不要再往小调，
 * 否则就是挤压砝码，最后顶死在机械限位上堵转。
 *
 * 直接写 CCR，不做斜坡：两个位置只差 200us（约 27 度），
 * 行程本来就短，再拆成小步没有实际收益。 */
#define SERVO_MIN_US           500
#define SERVO_MAX_US           2500

#define GRIPPER_OPEN_US        1800    /* 松开 */
#define GRIPPER_CLOSE_US       1600    /* 夹紧 */

#define GRIPPER_OPEN_HOLD_TICKS  100   /* 上电张开后先保持 1s，再开始夹紧 */
#define GRIPPER_SETTLE_TICKS     50    /* 每次爪子动作后等 500ms 让它走到位 */

/* ================= 8. 时间 ================= */
#define TICK_MS               10
#define STATE_TIMEOUT_TICKS   1000     /* 单个状态超过 10s 判超时 */

/* ================= 9. 调参用的串口波形（VOFA+ FireWater） =================
 * 1 = 打开，每 DEBUG_PERIOD_TICKS 拍打印一行 "目标,反馈,外环,内环"；
 * 0 = 整个模块编译成空函数，不占 flash 也不占串口时间。
 * 调完参数记得改成 0 再烧最终版。 */
#define DEBUG_ENABLE          1
#define DEBUG_PERIOD_TICKS    10       /* 10 拍 = 100 ms = 10 Hz */

#endif
