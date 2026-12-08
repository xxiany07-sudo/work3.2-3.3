#ifndef __CAR_CONFIG_H
#define __CAR_CONFIG_H

/*
 * ============================================================
 *  参数表：所有标定值只允许出现在这个文件里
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
 * 流程：张开 -> 夹紧 -> 前进到置物点放下 -> 退回起点。*/
#define SITE_HOME_MM     0.0f
#define SITE_PLACE_MM    285.0f     /* 前进 28.5  cm */

/* ================= 3. 位置环（外环） =================
 * 要消残余静差，用这两个手段，不要用位置环 I：
 *   1) 内环 SPD_KI 负责低速建立转速
 *   2) 死区补偿 MOTOR_DEADZONE 负责"推得动" */
#define POS_KP   0.06f
#define POS_KI   0.00f
#define POS_KD   0.00f     /* 误差快速缩小时提前压低速度指令，抑制超调 */

/* 位置环的输出单位是 counts/10ms，也就是速度指令。
 * 换成 mm/s：乘 13.09（1 count = 0.1309 mm，再乘 100 把 10ms 换成 s）
 *   8 -> 105 mm/s
 *  10 -> 131 mm/s
 * 减速起点 = 限幅 / POS_KP：
 *  10/0.02 = 500 counts = 65 mm，120mm 的取货段刚好有足够减速区；
 *  原来给 16 时减速距离 105mm，等于全程满速冲过去，必超调。 */
#define SPEED_REF_MAX    40.0f
#define SPEED_REF_MIN   (-40.0f)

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

/* ================= 6. 舵机总休眠开关（调试底盘用） =================
 * 这是"总开关"，同时管着两路舵机：
 *   夹爪  TIM3_CH1 / J7 / PA6
 *   云台  TIM3_CH2 / J8 / PA7
 *
 * SERVO_SLEEP_EN = 1：
 *   两路舵机全部静音 —— 不给信号、Open/Close/Move 全变空函数，
 *   状态机跳过"松开 1s + 夹紧"两步，云台那一步也当拍放行。
 *   整台车只剩 MG513 在动，方便在 VOFA 上单独看位置环/速度环，
 *   也不会出现舵机抢电流把降压模块拉塌、拖累底盘的情况。
 * SERVO_SLEEP_EN = 0：
 *   两路舵机正常动作，正式跑比赛用这个。
 * 调完底盘一定要改回 0，否则比赛时两台舵机全程不动。 */
#define SERVO_SLEEP_EN         0

/* ================= 7. 夹爪舵机（TIM3_CH1 / PA6） =================
 * 三个位置，数值都是实测出来的：
 *   2200us = 全开（上电初始化、以及夹爪休眠唤醒后回到这里）
 *   2000us = 夹紧（夹住砝码，行车全程保持）
 *   2100us = 放下（到置物台后张开到这个中间位，让砝码落下）
 *
 * 注意方向：数值小的是夹紧、数值大的是松开，跟直觉相反。
 * 2000 已经是"刚好夹住"的位置，不要再往小调，
 * 否则就是挤压砝码，最后顶死在机械限位上堵转。
 *
 * 为什么放下不用 2200 全开：
 *   爪口全开时开口最大，砝码落下的瞬间容易滚动/弹跳；
 *   2100 只开到"够砝码掉出去"的程度，落点更稳。 */
#define SERVO_MIN_US           500
#define SERVO_MAX_US           2500

#define GRIPPER_OPEN_US        2200    /* 全开：上电初始化用 */
#define GRIPPER_RELEASE_US     2100    /* 放下：到置物台后张开到这里 */
#define GRIPPER_CLOSE_US       2000    /* 夹紧：夹住砝码 */

#define GRIPPER_OPEN_HOLD_TICKS  100   /* 上电张开后先保持 1s，再开始夹紧 */
#define GRIPPER_SETTLE_TICKS     50    /* 每次爪子动作后等 500ms 让它走到位 */

/* ================= 8. 云台舵机（TIM3_CH2 / PA7） =================
 * 只有一个动作：转到 650us（实测的"转 180 度"位置）把砝码放下。
 * PLATFORM_EN = 1 启用云台；0 时 Platform_Move() 整个变成空函数，
 * 单独调任务一/调底盘时用它把云台摘出去。 */
#define PLATFORM_EN            1
#define PLATFORM_DROP_US       650     /* 云台转到 180 度的脉宽 */

/* 云台是否和 MG513 并行（车一边往前走，云台一边转）。
 * 1 = 并行：发车那一拍就给 650，车走 270mm 大约要 2s，
 *     走完时云台早就转完了（0.6s 左右），
 *     到位后只剩"断电 -> 等 1s -> 松爪"，整段省下 2s。
 * 0 = 串行（原行为）：车停稳后才开始转云台，转 2s 再断电等 1s。
 *
 * 注意：并行时云台机构在车还在走的阶段就已经伸到位了，
 *       要确认这个姿态不会蹭到轨道/置物台。会蹭就改回 0。 */
#define PLATFORM_PARALLEL_EN   1

/* 云台全程只按时间走，没有任何"到位判断"：
 *   给 650 -> 数够 PLATFORM_RUN_TICKS -> 断电 -> 再数够 PLATFORM_AFTER_CUT_TICKS -> 可以松爪
 * 两段计时都在 platform.c 里自己数，跨状态不清零，
 * 所以云台这套流程可以和 MG513 完全并行，谁先完成都行。
 *   200 拍 = 2s（180 度约 0.6s 转完，余量留得很足，宁可多等）
 *   100 拍 = 1s（断电后让它自己落稳） */
#define PLATFORM_RUN_TICKS        100
#define PLATFORM_AFTER_CUT_TICKS  100

/* 是否在云台动作结束后断电（停 PWM）。
 * 1 = 转够 PLATFORM_RUN_TICKS 就断电，再静置 PLATFORM_AFTER_CUT_TICKS(1s) 才算完成。
 *     断电早于 MG513 到位也没关系：松爪要等"车到位"和"云台静置完"两个条件同时成立。
 * 0 = 一直保持 650us 托着机构（这时只等 PLATFORM_RUN_TICKS，不数 1s）。 */
#define PLATFORM_CUT_EN   1

/* ================= 9. 时间 ================= */
#define TICK_MS               10
#define STATE_TIMEOUT_TICKS   1000     /* 单个状态超过 10s 判超时 */

/* ================= 10. 调参用的串口波形（VOFA+ FireWater） =================
 * 1 = 打开，每 DEBUG_PERIOD_TICKS 拍打印一行 "目标,反馈,外环,内环"；
 * 0 = 整个模块编译成空函数，不占 flash 也不占串口时间。
 * 调完参数记得改成 0 再烧最终版。 */
#define DEBUG_ENABLE          1
#define DEBUG_PERIOD_TICKS    10       /* 10 拍 = 100 ms = 10 Hz */

#endif
