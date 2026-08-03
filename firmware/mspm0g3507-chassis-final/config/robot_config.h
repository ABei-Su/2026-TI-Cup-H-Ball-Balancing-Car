#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* ======================== 控制周期与掉电恢复 ======================== */
/* 主控制周期，单位 us；5000 us = 5 ms。修改时必须同步检查硬件定时器。 */
#define CONTROL_PERIOD_US                       5000U
/* RUN_DATA formatting buffer; sized for the complete diagnostic record. */
#define RUN_DATA_LINE_BUFFER_SIZE               8192U
/* 主控制频率，单位 Hz；应始终等于 1000000 / CONTROL_PERIOD_US。 */
#define CONTROL_FREQUENCY_HZ                    200U
/* BOR 欠压复位后的保护等待时间，单位 ms；期间禁止车辆立即重新启动。 */
#define BOR_RECOVERY_GUARD_MS                   2000U

/* ======================== 电机 PWM、方向与底盘几何 ======================== */
/* 电机 PWM 周期计数；当前周期为 3200 个定时器计数。 */
#define MOTOR_PWM_PERIOD_TICKS                  3200U
/* PWM 最大有效计数，由周期减 1 自动计算，不建议单独修改。 */
#define MOTOR_PWM_MAX_TICKS                     (MOTOR_PWM_PERIOD_TICKS - 1U)
/* 开环调试允许的最大 PWM，防止测试时直接输出满占空比。 */
#define MOTOR_OPEN_LOOP_LIMIT_TICKS             1000U

/* 左电机方向反相：1=反相，0=不反相；应架空车轮确认。 */
#define LEFT_MOTOR_REVERSED                     0
/* 右电机方向反相：1=反相，0=不反相；上层正指令代表车辆前进。 */
#define RIGHT_MOTOR_REVERSED                    0
/* 左编码器方向反相：1=反相，0=不反相；车辆前进时计数应为正。 */
#define LEFT_ENCODER_REVERSED                   1
/* 右编码器方向反相：1=反相，0=不反相。 */
#define RIGHT_ENCODER_REVERSED                  0

/* 输出轴每转编码器计数：13 线 × 28 减速比 × A/B 上升沿 = 728。 */
#define FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV  728U
/* 驱动轮直径，单位 mm；用于把编码器计数换算为里程和线速度。 */
#define FOLLOWER_WHEEL_DIAMETER_MM              65U
/* 赛题里程换算统一使用的轮径别名；实车直线标定时优先修改原始轮径参数。 */
#define WHEEL_DIAMETER_MM                       FOLLOWER_WHEEL_DIAMETER_MM
/* 赛题里程换算统一使用的每轮计数别名；必须与实际编码器边沿计数方式一致。 */
#define ENCODER_COUNTS_PER_WHEEL_REV            FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV
/* 编码器距离二次标定比例的分子；距离偏小时增大该值。 */
#define ENCODER_DISTANCE_SCALE_NUM              1000U
/* 编码器距离二次标定比例的分母；距离偏大时增大该值。 */
#define ENCODER_DISTANCE_SCALE_DEN              1000U
/* 左右轮接地点中心距，单位 mm；用于差速与角速度换算。 */
#define FOLLOWER_TRACK_WIDTH_MM                 200L
/* 灰度传感器横排到驱动轴中点的前向距离，单位 mm。 */
#define LINE_SENSOR_FORWARD_OFFSET_MM           220U
/* 车体测试标记位于传感器横排后方的距离，单位 mm。 */
#define VEHICLE_TEST_MARK_BEHIND_SENSOR_MM      110U

/* ======================== 编码器速度与 Q8 定点格式 ======================== */
/* 轮速测量窗口，单位 ms；20 ms 在 200 Hz 控制下对应 4 个控制周期。 */
#define WHEEL_SPEED_WINDOW_MS                  20U
/* 轮速测量窗口对应的控制周期数；必须能够整除控制周期。 */
#define WHEEL_SPEED_WINDOW_TICKS               (WHEEL_SPEED_WINDOW_MS * 1000U / CONTROL_PERIOD_US)
/* 轮速轻量 IIR 除数；4 表示每周期吸收新测量差值的 1/4。 */
#define WHEEL_SPEED_IIR_DIVISOR                 4L
/* 速度定点数的小数位数；8 表示使用 Q8 格式。 */
#define SPEED_Q_SHIFT                           8U
/* Q8 中的 1.0，即 256；由 SPEED_Q_SHIFT 自动计算。 */
#define SPEED_Q_ONE                             (1L << SPEED_Q_SHIFT)
/* 单轮最大目标速度，Q8 编码器计数/周期；当前为 24.0。 */
#define FOLLOWER_TARGET_MAX_Q8                  (24L * SPEED_Q_ONE)

/* ======================== 左右轮速度 PI 与输出斜坡 ======================== */
/* 左轮速度 PI 比例增益，输入单位 mm/s；调大跟速更快，过大会振荡。 */
#define LEFT_SPEED_KP                           96L
/* 左轮速度 PI 积分增益；调大消除稳态误差更快，过大会积分振荡。 */
#define LEFT_SPEED_KI                            2L
/* 右轮速度 PI 比例增益。 */
#define RIGHT_SPEED_KP                          96L
/* 右轮速度 PI 积分增益。 */
#define RIGHT_SPEED_KI                           2L
/* PI 输出统一缩放除数。 */
#define SPEED_PI_SCALE                          256L
/* PI 闭环修正允许的最大 PWM 计数，限制反馈项而非总输出。 */
#define SPEED_PI_CORRECTION_LIMIT_TICKS         650L
/* PI 积分项绝对值上限，防止积分饱和。 */
#define SPEED_PI_INTEGRAL_LIMIT                 (600L * SPEED_PI_SCALE)
/*
 * 最新真车日志中连续 PWM=900 时稳定轮速约为 200~230 mm/s。
 * 调大将降低同一目标速度的前馈PWM，调小将更早报告硬件饱和。
 */
#define WHEEL_SPEED_AT_PWM900_MM_S              230L
/* 左轮速度前馈分子；前馈 PWM=目标mm/s×分子/分母。 */
#define LEFT_SPEED_FF_NUM                       900L
/* 左轮速度前馈分母；实测左轮偏慢时减小，偏快时增大。 */
#define LEFT_SPEED_FF_DEN                       WHEEL_SPEED_AT_PWM900_MM_S
/* 右轮速度前馈分子。 */
#define RIGHT_SPEED_FF_NUM                      900L
/* 右轮速度前馈分母；允许独立补偿左右电机差异。 */
#define RIGHT_SPEED_FF_DEN                      WHEEL_SPEED_AT_PWM900_MM_S
/* 左轮克服静摩擦的小量前馈；速度闭环负责剩余电机差异。 */
#define LEFT_PWM_STATIC_FEEDFORWARD               0L
/* 右轮克服静摩擦的小量前馈。 */
#define RIGHT_PWM_STATIC_FEEDFORWARD              0L
/* 电机反转时额外附加的 PWM 前馈；0 表示不补偿。 */
#define MOTOR_REVERSE_PWM_FEEDFORWARD           0L
/* 普通加速时每控制周期允许增加的目标速度，Q8；当前约 0.1。 */
#define TARGET_ACCEL_STEP_Q8                    (SPEED_Q_ONE / 10L)
/* 温和启动时每周期目标速度增量，Q8；当前约 1/64。 */
#define TARGET_GENTLE_ACCEL_STEP_Q8             (SPEED_Q_ONE / 64L)
/* 制动时每周期允许降低的目标速度，Q8；当前为 0.25。 */
#define TARGET_BRAKE_STEP_Q8                    (SPEED_Q_ONE / 4L)
/* 普通运行时每周期 PWM 最大变化量，单位计数。 */
#define MOTOR_PWM_SLEW_STEP_TICKS               20L
/* 温和启动时每周期 PWM 最大变化量，单位计数。 */
#define MOTOR_PWM_GENTLE_SLEW_STEP_TICKS         2L
/* 制动时每周期 PWM 最大变化量，单位计数。 */
#define MOTOR_PWM_BRAKE_SLEW_STEP_TICKS         48L
/* 速度闭环开关：1=左右目标mm/s经过编码器PI，0=仅用于诊断回退。 */
#define ENABLE_SPEED_CLOSED_LOOP                1
/* 启动受限纠偏第一阶段结束时间；增大可延长最柔和的起步阶段。 */
#define STARTUP_PHASE_1_MS                      200U
/* 启动受限纠偏第二阶段结束时间。 */
#define STARTUP_PHASE_2_MS                      500U
/* 启动阶段结束时间；之后使用正常纠偏和运行 PWM 上限。 */
#define STARTUP_PHASE_3_MS                     1000U
/* 0～200 ms 最大单侧巡线修正 PWM；调大起步纠偏更快但更容易甩动。 */
#define STARTUP_CORRECTION_LIMIT_1_TICKS         40L
/* 200～500 ms 最大单侧巡线修正 PWM。 */
#define STARTUP_CORRECTION_LIMIT_2_TICKS         80L
/* 500～1000 ms 最大单侧巡线修正 PWM。 */
#define STARTUP_CORRECTION_LIMIT_3_TICKS        120L
/* 正常巡线最大单侧修正 PWM；最终输出仍受电机 PWM 上限保护。 */
#define NORMAL_CORRECTION_LIMIT_TICKS           300L
/* 丢线低速恢复最大单侧转向 PWM，独立于正常巡线修正上限。 */
#define LINE_LOST_TURN_PWM_LIMIT_TICKS          120L
/* 直行静态补偿仅保留为可选小前馈；闭环下默认0，不能代替轮速PI。 */
#define MOTOR_STRAIGHT_TRIM_TICKS                 0L
/* 启动功率限制保持周期，由 1000 ms 自动换算为 200 个控制周期。 */
#define MOTOR_POWER_LIMIT_RELEASE_TICKS         (STARTUP_PHASE_3_MS * 1000U / CONTROL_PERIOD_US)
/* 启动阶段 PWM 上限；560/3200 = 17.5%，避免大偏差时继续高速爬升。 */
#define MOTOR_STARTUP_PWM_LIMIT_TICKS            560L
/* 正常运行 PWM 上限；900/3200 ≈ 28.1%。 */
#define MOTOR_RUN_PWM_LIMIT_TICKS                900L
/* KEY2-only software power ceiling; the timer/hardware ceiling stays 3200. */
#define KEY2_PWM_MAX_TICKS                       980L
/*
 * 900 是当前经过电源安全验证的运行上限。虽然定时器周期为3200，
 * 在没有驱动、电机和电源热裕量测试前不得仅因寄存器仍有空间而提高。
 */
#define KEY1_PWM_MAX_TICKS                      3040L
/* KEY3-only closed-loop PWM ceiling; it is unchanged by cruise scaling. */
#define KEY3_PWM_MAX_TICKS                      1100L
#define KEY1_PWM_HEADROOM_PERCENT                  5U
#if (KEY1_PWM_MAX_TICKS > MOTOR_PWM_MAX_TICKS)
#error "KEY1 PWM limit exceeds the hardware timer period"
#endif
#if (KEY1_PWM_MAX_TICKS > ((MOTOR_PWM_PERIOD_TICKS * 95U) / 100U))
#error "KEY1 PWM limit must retain at least 5 percent timer headroom"
#endif
#if (KEY3_PWM_MAX_TICKS > MOTOR_PWM_MAX_TICKS)
#error "KEY3 PWM limit exceeds the hardware timer period"
#endif
#if (KEY2_PWM_MAX_TICKS > MOTOR_PWM_MAX_TICKS)
#error "KEY2 PWM limit exceeds the hardware timer period"
#endif

/* KEY1前馈以真车PWM=900时约230mm/s为标定点，KEY2/KEY3继续使用原前馈。 */
#define KEY1_LEFT_SPEED_FF_NUM                   900L
#define KEY1_LEFT_SPEED_FF_DEN                   230L
#define KEY1_RIGHT_SPEED_FF_NUM                  900L
#define KEY1_RIGHT_SPEED_FF_DEN                  230L

/* ======================== 电机方向与堵转保护 ======================== */
/* 启动后检查编码器方向的时间窗口；400 × 5 ms = 2 s。 */
#define DIRECTION_CHECK_WINDOW_TICKS            400U
/* 目标方向与实测方向连续不一致多少周期后判故障；12 × 5 ms = 60 ms。 */
#define DIRECTION_MISMATCH_LIMIT_TICKS          12U
/* 只有目标速度绝对值达到该门限才检查方向，Q8；当前为 2.0。 */
#define DIRECTION_TARGET_THRESHOLD_Q8           (2L * SPEED_Q_ONE)
/* 实测速度绝对值超过该门限才认为方向反馈可信，Q8；当前为 0.5。 */
#define DIRECTION_MEASURED_THRESHOLD_Q8         (SPEED_Q_ONE / 2L)
/* 堵转检查的最低目标速度，Q8；当前为 3.0。 */
#define STALL_TARGET_THRESHOLD_Q8               (3L * SPEED_Q_ONE)
/* 低于该实测速度视为接近静止，Q8；当前为 0.5。 */
#define STALL_MEASURED_THRESHOLD_Q8             (SPEED_Q_ONE / 2L)
/* 只有实际 PWM 达到该值才可能判为堵转，避免低速误报。 */
#define STALL_PWM_THRESHOLD_TICKS                850L
/* 堵转条件连续确认时间；200 × 5 ms = 1 s，达到后紧急停车。 */
#define STALL_CONFIRM_TICKS                      200U

/* ======================== 8 路灰度 UART 数字帧 ======================== */
/* 通道顺序反转：1=交换 X1↔X8，0=X1 为车体左侧、X8 为右侧。 */
#define LINE_SENSOR_REVERSE_ORDER               0
/* 黑线电平极性：1=数字 0/LOW 表示黑线，0=HIGH 表示黑线。 */
#define LINE_SENSOR_BLACK_IS_LOW                 1
/* 对最近多少个“新 UART 帧”逐通道取二值平均；50 帧多数表决可强力抑制瞬时异常。 */
#define LINE_SENSOR_FILTER_SAMPLES              50U
/* 上电后首次发送数字流命令前的等待时间，单位 ms。 */
#define LINE_SENSOR_UART_START_DELAY_MS       1000U
/* UART 数字流中断后重新发送启动命令的间隔，单位 ms。 */
#define LINE_SENSOR_UART_RETRY_MS             1000U
/* 未收到新 UART 帧的超时周期；50 × 5 ms = 250 ms，超时判通信失效。 */
#define LINE_SENSOR_UART_STALE_TICKS            50U
/* 上电后的传感器预热时间；600 × 5 ms = 3 s。 */
#define LINE_SENSOR_STABILIZE_TICKS            600U
/* 预热后连续有效多少周期才允许启动；10 × 5 ms = 50 ms。 */
#define LINE_SENSOR_START_VALID_TICKS           10U
/* 巡线位置误差的绝对上限；X1=-3500，X8=+3500。 */
#define LINE_POSITION_MAX                       3500L
/* 中间两路 X4、X5 的位掩码 0x18，用于中心线判断。 */
#define LINE_CENTER_MASK                        0x18U
/* 同时检测到黑线的通道数达到该值时判定横线/路口。 */
#define LINE_JUNCTION_MIN_CHANNELS              6U

/* ======================== 启动准入 ======================== */
/* 启动判定保留最近有效新帧的时间窗；调大更能容忍低帧率，调小可更快淘汰旧线信息。 */
#define START_VALID_WINDOW_MS                   100U
/* 时间窗内至少需要的有效新帧数；调大抗单帧干扰更强，但启动等待更久。 */
#define START_VALID_MIN_SAMPLES                   2U
/* 可直接进入常规软启动的位置绝对值上限；调小会让更多偏置起步先低速找正。 */
#define START_POSITION_MAX_ABS                  3000L
/* STARTUP_ACQUIRE 的双轮 PWM 安全上限；调大找正更有力，调小更柔和。 */
#define START_ACQUIRE_PWM_MAX                    320L
/* STARTUP_ACQUIRE 最长持续时间；调大允许更久找正，调小会更早安全停车。 */
#define START_ACQUIRE_TIMEOUT_MS                1500U

/* 下列周期量由毫秒参数自动换算，修改控制周期后无需手动同步。 */
#define START_VALID_WINDOW_TICKS                (START_VALID_WINDOW_MS * 1000U / CONTROL_PERIOD_US)
#define START_ACQUIRE_TIMEOUT_TICKS             (START_ACQUIRE_TIMEOUT_MS * 1000U / CONTROL_PERIOD_US)

/* ======================== A 点宽线、圈计数与里程保护 ======================== */
/* A点宽线时间并集窗口；调大更易捕获高速横线，过大会增加误判窗口。 */
#define A_MARKER_WINDOW_MS                        100U
/* 单帧宽线最少黑点数；还必须同时覆盖左、中、右三组。 */
#define A_MARKER_INSTANT_MIN_COUNT                  5U
/* 时间窗口并集最少覆盖路数。 */
#define A_MARKER_UNION_MIN_COUNT                    7U
/* 时间窗口内单帧峰值最少黑点数。 */
#define A_MARKER_PEAK_MIN_COUNT                     4U
/* 宽线候选连续新帧确认数；调大抗误判更强但高速漏检风险增加。 */
#define A_MARKER_CONFIRM_SAMPLES                    2U
/*
 * KEY1-only A-line gate. The shared marker constants above remain unchanged
 * so KEY3 retains its validated marker timing and event behavior.
 */
/* KEY1 marker candidates before this odometry position cannot be accepted. */
#define KEY1_A_MARKER_MIN_DISTANCE_MM            5845U
/* Continuous confirmation time for a six-or-more-channel strong marker. */
#define KEY1_A_MARKER_STRONG_CONFIRM_MS            25U
/* Continuous confirmation time for a five-channel weak marker. */
#define KEY1_A_MARKER_NORMAL_CONFIRM_MS            45U
/* Minimum instantaneous black-channel count for any KEY1 candidate. */
#define KEY1_A_MARKER_MIN_PEAK_COUNT                5U
/* Peak count that selects the shorter strong-marker confirmation time. */
#define KEY1_A_MARKER_STRONG_PEAK_COUNT             6U
/* Minimum forward travel while the same candidate remains continuously valid. */
#define KEY1_A_MARKER_MIN_TRAVEL_MM                  6U
#define KEY1_A_MARKER_STRONG_CONFIRM_TICKS \
    (KEY1_A_MARKER_STRONG_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_A_MARKER_NORMAL_CONFIRM_TICKS \
    (KEY1_A_MARKER_NORMAL_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
/* 横线事件锁定时间；离开横线前即使再次满足条件也不重复触发。 */
#define FINISH_EVENT_LOCKOUT_MS                  500U
/* 判定已离开 A 点所需的连续普通线时间。 */
#define LAP_DEPART_NORMAL_MS                     100U
/* 判定已离开 A 点所需的最小编码器里程。 */
#define LAP_DEPART_MIN_DISTANCE_MM               100U
/* 返回 A 点检测使能前的最小里程，防止起点横线被计为一圈。 */
#define LAP_ARM_MIN_DISTANCE_MM                  500U
/* 返回 A 点检测使能前的最短时间，不能用接近圈时的固定等待代替里程。 */
#define LAP_ARM_MIN_TIME_MS                     1000U
/* A 点窗口最多保留的新帧数；100ms窗口按当前传感器帧率留有余量。 */
#define FINISH_WINDOW_MAX_SAMPLES                 32U
/* 普通线连续多少个新帧后才允许解除 marker 事件锁存。 */
#define FINISH_RELEASE_SAMPLES                     3U

/* 赛道理论中心线一圈长度，单位 mm。 */
#define TRACK_THEORETICAL_LAP_MM                6142U
/* 实际使用的一圈标定长度；实测里程偏差应只调整该参数或编码器比例。 */
#define TRACK_CALIBRATED_LAP_MM                 A_SEARCH_EXPECTED_MM
/* 标定圈长前多少毫米进入终点重点搜索区。 */
#define LAP_FINISH_SEARCH_LEAD_MM                350U
/* 超过标定圈长多少毫米仍未找到 A 点时强制安全停车。 */
#define LAP_FINISH_SEARCH_OVERRUN_MM             350U
/* KEY1识别A点后不再附加正里程，提前量由KEY1_STOP_LEAD_MM独立控制。 */
#define KEY1_POST_MARKER_MM                        0U
/* KEY3通过A点后继续前进再停车的唯一有效距离。 */
/* 兼容旧名称；最终目标由实际交叉点加AB半程计算。 */
#define KEY3_POST_MARKER_MM            KEY3_POST_A_PASS_MM
/* KEY3停止目标前多少毫米开始平滑降速；调大制动更早。 */
#define KEY3_FINAL_DECEL_DISTANCE_MM              50U
/* KEY3最后减速段中心速度，单位mm/s；调小过冲更少但耗时略增。 */
#define KEY3_FINAL_SPEED_MM_S                    140L

/* KEY3可靠日志标定得到的返回A点宽线中心里程。 */
#define A_MARKER_CALIBRATED_ODOM_MM             5833U
/* KEY1 专用实车几何；不替换 KEY2/KEY3 已验证的公共阶段参数。 */
#define KEY1_GEOMETRY_B_MM                       1480U
#define KEY1_GEOMETRY_C_MM                       2960U
#define KEY1_GEOMETRY_D_MM                       4440U
#define KEY1_GEOMETRY_A_MM                       5833U
/* KEY1 入弯距离窗口、连续传感器确认和滞后强制进入。 */
#define KEY1_BC_ENTRY_ARM_BEFORE_MM                50U
#define KEY1_BC_ENTRY_EARLY_LIMIT_MM               20U
#define KEY1_BC_ENTRY_FORCE_AFTER_MM                50U
#define KEY1_BC_ENTRY_CONFIRM_MS                    30U
#define KEY1_DA_ENTRY_ARM_BEFORE_MM                60U
#define KEY1_DA_ENTRY_EARLY_LIMIT_MM               25U
#define KEY1_DA_ENTRY_FORCE_AFTER_MM                60U
#define KEY1_DA_ENTRY_CONFIRM_MS                    35U
#define KEY1_PHASE_ENTRY_SENSOR_POS                500L
#define KEY1_ARC_EXIT_CONFIRM_MS                    50U
#define KEY1_ARC_EXIT_HYST_MM                       30U
#define KEY1_PHASE_ENTRY_BLEND_MM                  130U
#define KEY1_BC_ENTRY_CONFIRM_TICKS \
    (KEY1_BC_ENTRY_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_DA_ENTRY_CONFIRM_TICKS \
    (KEY1_DA_ENTRY_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_ARC_EXIT_CONFIRM_TICKS \
    (KEY1_ARC_EXIT_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
/* A点事件最早有效里程；5400mm前的普通宽线不能结束一圈。 */
#define A_MARKER_MIN_DISTANCE_MM                5400U
/* KEY1相对标定A点的提前制动距离；仍过线时调大，停早时调小。 */
#define KEY1_STOP_LEAD_MM                         50U
/* KEY1进入A点接近段的中心里程。 */
#define KEY1_FINAL_APPROACH_START_MM            5580U
/* KEY1接近A点时的中心速度；调小可减少机械惯性。 */
#define KEY1_FINAL_APPROACH_SPEED_MM_S           180L
/* KEY1到达预制动点后的爬行速度。 */
#define KEY1_FINAL_CRAWL_SPEED_MM_S              130L
/* KEY1预制动触发里程，由唯一A点标定和提前量自动计算。 */
#define KEY1_BRAKE_TRIGGER_MM \
    (A_MARKER_CALIBRATED_ODOM_MM - KEY1_STOP_LEAD_MM)
/* 宽线仍漏检时允许越过标定点的最终安全余量。 */
#define KEY1_A_FALLBACK_MARGIN_MM                200U
/* KEY1最终编码器防冲过距离，只作为A点宽线事件的后备保护。 */
#define KEY1_A_FALLBACK_STOP_MM \
    (A_MARKER_CALIBRATED_ODOM_MM + KEY1_A_FALLBACK_MARGIN_MM)
/* KEY1 finish planning begins only after the normal DA body is complete. */
/* Last odometry point of the 230 mm/s fast finish approach. */
#define KEY1_FINISH_FAST_APPROACH_END_MM          5740U
/* Odometry point where real-marker search cruise begins. */
#define KEY1_FINISH_SEARCH_ENTRY_MM               5800U
/* Center-speed target at the start of the controlled finish deceleration. */
#define KEY1_FINISH_FAST_APPROACH_SPEED_MM_S       230L
/* Center-speed target reached at the marker-search entry point. */
#define KEY1_FINISH_SEARCH_SPEED_MM_S              160L
/* Center-speed target used while searching for a real wide marker. */
#define KEY1_MARKER_CRAWL_SPEED_MM_S               145L
/* Center-speed target used only after a marker candidate appears. */
#define KEY1_MARKER_CANDIDATE_SPEED_MM_S           110L
/* Minimum safety-search speed after the soft odometry boundary. */
#define KEY1_MARKER_CRAWL_MIN_SPEED_MM_S            80L
/* Soft boundary for reducing an unusually long unconfirmed marker search. */
#define KEY1_MARKER_SEARCH_SOFT_END_MM           6400U
/* Hard boundary that ends an unconfirmed search as a safety failure. */
#define KEY1_MARKER_SEARCH_HARD_END_MM           7000U
/* Forward travel after the independently confirmed real marker; zero means
 * the confirmed frame enters the existing safe stop path immediately. */
#define KEY1_MARKER_TO_STOP_OFFSET_MM               0U
/* KEY1-only odometry gate for the final fixed parallel-parking trim. */
#define KEY1_FINAL_PARALLEL_ALIGN_ENABLE_MM       5800U
/* Symmetric final trim: add to the left target and subtract from the right. */
#define KEY1_FINAL_PARALLEL_ALIGN_DELTA_MM_S         10L
/* Absolute safety cap for the KEY1-only final parallel trim. */
#define KEY1_FINAL_PARALLEL_ALIGN_MAX_MM_S           14L
/* Maximum trim increase per 5 ms control tick; safety exits clear at once. */
#define KEY1_FINAL_PARALLEL_ALIGN_SLEW_MM_S_PER_TICK  1L
/* Maximum center-speed decrease per 5 ms tick during finish crawl. */
#define KEY1_MARKER_CRAWL_SLEW_DOWN_MM_S_PER_TICK   3L
/* Maximum line steering during finish crawl; the line loop remains primary. */
#define KEY1_MARKER_CRAWL_STEER_LIMIT_MM_S          55L
/* Maximum negative PI contribution allowed in KEY1 finish low speed. */
#define KEY1_FINISH_PI_NEGATIVE_LIMIT_TICKS          40L
/* Actual center speed below which the finish crawl is treated as stalled. */
#define KEY1_CRAWL_STALL_SPEED_MM_S                  40L
/* Continuous low-speed time required before one breakaway pulse. */
#define KEY1_CRAWL_STALL_CONFIRM_MS                  60U
/* Actual speed that rearms the one-shot breakaway detector. */
#define KEY1_CRAWL_RECOVER_SPEED_MM_S                80L
/* Maximum duration of the one-shot static-friction feedforward pulse. */
#define KEY1_CRAWL_BREAKAWAY_HOLD_MS                120U
/* Minimum per-wheel feedforward during the bounded breakaway pulse. */
#define KEY1_CRAWL_PWM_FF_MIN                       440L
/* Confirm time for a 7- or 8-channel full-span real marker. */
#define KEY1_STRONG_MARKER_CONFIRM_MS                50U
/* Minimum travel while confirming a strong marker. */
#define KEY1_STRONG_MARKER_MIN_TRAVEL_MM              4U
/* Confirm time for a 6-channel full-span marker. */
#define KEY1_MEDIUM_MARKER_CONFIRM_MS                80U
/* Minimum travel while confirming a medium marker. */
#define KEY1_MEDIUM_MARKER_MIN_TRAVEL_MM              6U
/* Confirm time for a strict 5-channel full-span marker. */
#define KEY1_WEAK_MARKER_CONFIRM_MS                 140U
/* Minimum travel while confirming a weak marker. */
#define KEY1_WEAK_MARKER_MIN_TRAVEL_MM               10U
/* Odometry point where KEY1 heading hold begins blending in. */
#define KEY1_HEADING_ALIGN_ENABLE_MM               5600U
/* Odometry point where the permitted heading blend reaches 100 percent. */
#define KEY1_HEADING_ALIGN_FULL_MM                 5780U
/* Heading proportional gain in mm/s per degree. */
#define KEY1_HEADING_KP_MM_S_PER_DEG                  3L
/* Heading damping gain in mm/s per degree/second. */
#define KEY1_HEADING_KD_MM_S_PER_DPS                  1L
/* Maximum pre-marker heading differential-speed correction. */
#define KEY1_HEADING_CORR_MAX_MM_S                   32L
/* Polarity from positive heading error to positive differential speed. */
#define KEY1_HEADING_CORR_SIGN                        1L
/* Heading error band accepted as aligned, in millidegrees. */
#define KEY1_FINAL_HEADING_OK_MDEG                  3000L
/* Continuous in-band time required during final alignment. */
#define KEY1_FINAL_HEADING_CONFIRM_MS                 60U
/* Forward-only center speed during the bounded final alignment crawl. */
#define KEY1_FINAL_ALIGN_SPEED_MM_S                   90L
/* Hard time bound for final alignment. */
#define KEY1_FINAL_ALIGN_MAX_TIME_MS                 220U
/* Hard extra-distance bound beyond marker plus 10 mm. */
#define KEY1_FINAL_ALIGN_MAX_EXTRA_MM                 12U
/* Maximum differential-speed correction during final alignment. */
#define KEY1_FINAL_ALIGN_CORR_MAX_MM_S                35L
/* Line error above which heading blend is reduced. */
#define KEY1_HEADING_LINE_ERROR_REDUCE              1500L
/* Retained heading blend at large line error, in permille. */
#define KEY1_HEADING_REDUCED_BLEND_PERMILLE          250U
/* Minimum average speed accepted as real motion evidence. */
#define MOTION_START_MIN_SPEED_MM_S                   20L
/* Minimum accumulated distance accepted as real motion evidence. */
#define MOTION_START_MIN_DISTANCE_MM                   2U
/* Continuous evidence time required to latch motion start. */
#define MOTION_START_CONFIRM_MS                       25U

/* 5000mm前禁止把普通宽线作为返回A点。 */
#define A_SEARCH_ENABLE_MM                      5000U
/* 当前编码器标定下返回A点的预期中心里程，仅用于进度计算。 */
#define A_SEARCH_EXPECTED_MM                    5800U
/* 超过该里程仍无A点事件时进入强化低速搜索，不立即停车。 */
#define A_SEARCH_SOFT_END_MM                    6400U
/* 最终编码器安全边界；只有到该值仍无A点事件才允许保护停车。 */
#define A_SEARCH_HARD_END_MM                    7000U
/* 进度落后5%时增加的中心目标速度，单位mm/s。 */
#define SCHEDULE_BOOST_SMALL_MM_S                 15L
/* 进度落后10%时增加的中心目标速度，单位mm/s。 */
#define SCHEDULE_BOOST_LARGE_MM_S                 30L
#define SCHEDULE_BOOST_MAX_MM_S                   40L
/* 小进度落后门限，单位千分比。 */
#define SCHEDULE_BEHIND_SMALL_PERMILLE             50L
/* 大进度落后门限，单位千分比。 */
#define SCHEDULE_BEHIND_LARGE_PERMILLE            100L
/* 任一车轮正常目标速度上限，超限时左右轮同比例缩放。 */
#define WHEEL_TARGET_MAX_MM_S                    420L
/* KEY1正常有效巡线专用轮速目标上限；KEY2/KEY3和安全状态仍使用420。 */
#define KEY1_WHEEL_TARGET_MAX_MM_S               485L

/* ======================== KEY1：高速一圈停 A ======================== */
/* KEY1 目标圈时，仅供进度调速。 */
#define KEY1_TARGET_LAP_MS                    17000U
/* KEY1 成绩截止时间；达到后只置超时标志，不停车。 */
#define KEY1_SCORE_DEADLINE_MS                20000U
/* KEY1 异常安全超时；只有到32秒仍未完成才停车。 */
#define KEY1_SAFETY_TIMEOUT_MS                32000U
/* 兼容现有状态结构的目标、预警和硬保护别名。 */
#define KEY1_TARGET_MS                        KEY1_TARGET_LAP_MS
#define KEY1_WARNING_MS                       KEY1_SCORE_DEADLINE_MS
#define KEY1_HARD_TIMEOUT_MS                  KEY1_SAFETY_TIMEOUT_MS
/* KEY1 直线、半圆、边缘、丢线和A点搜索中心目标速度，单位mm/s。 */
#define KEY1_SPEED_STRAIGHT_MM_S                380L
#define KEY1_SPEED_ARC_MM_S                     345L
#define KEY1_SPEED_NORMAL_TURN_MM_S             345L
#define KEY1_SPEED_EDGE_MM_S                    270L
#define KEY1_SPEED_A_SEARCH_MM_S                180L
/* KEY1-only phase cruise targets (mm/s). */
#define KEY1_SPEED_AB_MM_S                      445L
#define KEY1_SPEED_BC_MM_S                      415L
#define KEY1_SPEED_CD_MM_S                      440L
#define KEY1_SPEED_DA_MM_S                      420L
/* KEY1 DA-only normal floor and confirmed-edge target (mm/s). */
#define KEY1_DA_SPEED_MIN_MM_S                  300L
#define KEY1_DA_SPEED_EDGE_MM_S                 270L
/* Detection remains armed at 5000 mm; KEY1 cruise-only window ends at 5550 mm. */
/* A 点检测仍从 5000 mm 开始；此前段保持快速搜索巡航。 */
#define KEY1_FAST_A_SEARCH_END_MM              5520U
#define KEY1_FAST_A_SEARCH_SPEED_MM_S            360L
/* 兼容旧的“只检测”字段名称。 */
#define KEY1_A_SEARCH_DETECT_ONLY_END_MM \
    KEY1_FAST_A_SEARCH_END_MM
#define KEY1_A_SEARCH_DETECT_ONLY_SPEED_MM_S \
    KEY1_FAST_A_SEARCH_SPEED_MM_S
/* 两级距离减速终点及各节点中心目标速度。 */
#define KEY1_FINISH_DECEL_STAGE1_END_MM         5700U
#define KEY1_FINISH_DECEL_STAGE2_END_MM \
    KEY1_BRAKE_TRIGGER_MM
#define KEY1_FINISH_DECEL_STAGE1_END_SPEED_MM_S  230L
/* 当前成功版本在 5783 mm 使用的已验证制动入口目标。 */
#define KEY1_VALIDATED_BRAKE_ENTRY_SPEED_MM_S    130L
/* 制动入口实际速度允许高于验证目标的诊断容差。 */
#define KEY1_FINISH_ENTRY_SPEED_TOL_MM_S          20L
/* 入口速度超限时，仅额外压低中心请求，不移动制动点。 */
#define KEY1_FINISH_GOVERNOR_EXTRA_DECEL_MM_S     40L
/* KEY1 每5ms中心目标速度上升/下降限幅。 */
#define KEY1_SPEED_RAMP_UP_MM_S_PER_TICK          6L
#define KEY1_SPEED_RAMP_DOWN_MM_S_PER_TICK       10L
/* KEY1 DA-only center-speed slew per 5 ms control tick. */
#define KEY1_DA_SPEED_SLEW_UP_MM_S_PER_TICK       4L
#define KEY1_DA_SPEED_SLEW_DOWN_MM_S_PER_TICK     3L
/* KEY1 正常线路PD、边缘抢救和丢线搜索最大单侧速度修正。 */
#define KEY1_LINE_CORR_MAX_MM_S                  80L
#define KEY1_EDGE_CORR_SPEED_MM_S               150L
#define KEY1_LOST_CORR_SPEED_MM_S               110L
/* KEY1线路差速每5ms最大变化量；调小更平滑，过小会降低抢线响应。 */
#define KEY1_LINE_CORR_SLEW_MM_S_PER_TICK         8L
/* KEY1 BC专用中心速度：正常、大误差和确认EDGE，均不影响其他赛道阶段。 */
#define KEY1_BC_NORMAL_SPEED_MM_S                345L
#define KEY1_BC_LARGE_ERROR_SPEED_MM_S           300L
#define KEY1_BC_EDGE_SPEED_MM_S                  240L
/* KEY1 BC前半圆（前90°）专用速度；后半圆继续使用普通BC速度。 */
#define KEY1_BC_Q1_NORMAL_SPEED_MM_S             415L
#define KEY1_BC_Q1_LARGE_ERROR_SPEED_MM_S        350L
#define KEY1_BC_Q1_EDGE_SPEED_MM_S               315L
/* KEY1 DA前半圆（前90°）专用速度。 */
#define KEY1_DA_Q1_NORMAL_SPEED_MM_S             420L
#define KEY1_DA_Q1_LARGE_ERROR_SPEED_MM_S        355L
#define KEY1_DA_Q1_EDGE_SPEED_MM_S               320L
/* KEY1 BC中心速度每5ms允许的最大上升/下降量。 */
#define KEY1_BC_SPEED_SLEW_UP_MM_S_PER_TICK        5L
#define KEY1_BC_SPEED_SLEW_DOWN_MM_S_PER_TICK      4L
/* KEY1 BC总转向沿曲率方向的正常最小/最大值及EDGE最大值。 */
#define KEY1_BC_STEER_MIN_MM_S                    35L
#define KEY1_BC_STEER_MAX_MM_S                   105L
#define KEY1_BC_EDGE_STEER_MAX_MM_S              145L
/* KEY1普通、BC和有效EDGE状态下只作用于真实内轮的最低速度。 */
#define KEY1_NORMAL_MIN_INNER_SPEED_MM_S         180L
#define KEY1_BC_MIN_INNER_SPEED_MM_S             150L
#define KEY1_EDGE_MIN_INNER_SPEED_MM_S            90L
/* KEY1 BC专用PD缩放：P降低过冲，D增加阻尼，共享PD配置保持不变。 */
#define KEY1_BC_LINE_KP_SCALE_PERCENT             75L
#define KEY1_BC_LINE_KD_SCALE_PERCENT            135L
#define KEY1_BC_CORR_SLEW_MM_S_PER_TICK            5L
/* KEY1半圆前90°的统一几何方向保护；BC继续使用其已验证的独立数值。 */
#define KEY1_ARC_Q1_STEER_MIN_MM_S                40L
#define KEY1_ARC_Q1_STEER_MAX_MM_S               115L
#define KEY1_ARC_Q1_EDGE_STEER_MAX_MM_S          150L
/* 达到该滤波位置误差后使用Q1大误差速度。 */
#define KEY1_ARC_Q1_LARGE_ERROR_POS             1800L
/* KEY1半圆前90°短时线路连续性参数，不与A点marker窗口共用。 */
#define KEY1_ARC_LINE_UNION_WINDOW_MS             30U
#define KEY1_ARC_LINE_GRACE_MS                    60U
#define KEY1_ARC_REACQUIRE_CONFIRM_MS             20U
#define KEY1_ARC_GRACE_SPEED_MM_S                270L
#define KEY1_ARC_GRACE_MIN_INNER_MM_S            100L
#define KEY1_ARC_GRACE_CORR_LIMIT_MM_S            90L
#define KEY1_ARC_LINE_UNION_WINDOW_TICKS \
    (KEY1_ARC_LINE_UNION_WINDOW_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_ARC_LINE_GRACE_TICKS \
    (KEY1_ARC_LINE_GRACE_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_ARC_REACQUIRE_CONFIRM_TICKS \
    (KEY1_ARC_REACQUIRE_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_ARC_LINE_UNION_SAMPLE_COUNT \
    (KEY1_ARC_LINE_UNION_WINDOW_TICKS + 1U)
/* KEY1半圆前90°EDGE进入/退出滞回，避免单帧触发速度跳变。 */
#define KEY1_ARC_EDGE_ENTER_POS                 2800L
#define KEY1_ARC_EDGE_EXIT_POS                  2100L
#define KEY1_ARC_EDGE_ENTER_BLACK_MAX              2U
#define KEY1_ARC_EDGE_SEVERE_BLACK_MAX             1U
#define KEY1_ARC_EDGE_EXIT_BLACK_MIN               3U
#define KEY1_ARC_EDGE_ENTER_CONFIRM_MS            50U
#define KEY1_ARC_EDGE_SEVERE_CONFIRM_MS           25U
#define KEY1_ARC_EDGE_EXIT_CONFIRM_MS             90U
#define KEY1_ARC_EDGE_ENTER_CONFIRM_TICKS \
    (KEY1_ARC_EDGE_ENTER_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_ARC_EDGE_SEVERE_CONFIRM_TICKS \
    (KEY1_ARC_EDGE_SEVERE_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_ARC_EDGE_EXIT_CONFIRM_TICKS \
    (KEY1_ARC_EDGE_EXIT_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
/* KEY1正常巡航统一速度斜率；正式丢线使用更快的安全下降斜率。 */
#define KEY1_CRUISE_SLEW_UP_MM_S_PER_TICK          4L
#define KEY1_CRUISE_SLEW_DOWN_MM_S_PER_TICK        5L
#define KEY1_SAFETY_SLEW_DOWN_MM_S_PER_TICK       24L
/* AB→BC和CD→DA的速度距离插值半宽；BC→CD仍使用原专用过渡。 */
#define KEY1_PHASE_SPEED_BLEND_MM                 120U
/* KEY1 BC大误差跨中线摆动检测窗口、次数和阻尼保持时间。 */
#define KEY1_BC_OSC_ERROR_MIN                   1200L
#define KEY1_BC_OSC_WINDOW_MS                    800U
#define KEY1_BC_OSC_CROSS_LIMIT                    2U
#define KEY1_BC_OSC_HOLD_MS                      500U
#define KEY1_BC_OSC_STABLE_CONFIRM_MS            120U
#define KEY1_BC_OSC_DAMP_P_PERCENT                85L
#define KEY1_BC_OSC_WINDOW_TICKS \
    (KEY1_BC_OSC_WINDOW_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_BC_OSC_HOLD_TICKS \
    (KEY1_BC_OSC_HOLD_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_BC_OSC_STABLE_CONFIRM_TICKS \
    (KEY1_BC_OSC_STABLE_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
/* KEY1从BC进入CD后保持并线性衰减曲率前馈的里程。 */
#define KEY1_BC_EXIT_BLEND_DISTANCE_MM           200U
/* KEY1 CD偏离中心时的专用回正速度、内轮下限和线路修正上限。 */
#define KEY1_CD_REACQUIRE_SPEED_MM_S             260L
#define KEY1_CD_REACQUIRE_MIN_INNER_MM_S          90L
#define KEY1_CD_REACQUIRE_CORR_MAX_MM_S          150L
/* KEY1 CD回正最长持续时间与居中连续确认时间。 */
#define KEY1_CD_REACQUIRE_TIMEOUT_MS            1500U
#define KEY1_CD_CENTER_CONFIRM_MS                120U
#define KEY1_CD_REACQUIRE_TIMEOUT_TICKS \
    (KEY1_CD_REACQUIRE_TIMEOUT_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_CD_CENTER_CONFIRM_TICKS \
    (KEY1_CD_CENTER_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
/* KEY1进入/退出CD回正的误差与有效黑点数门限。 */
#define KEY1_CD_REACQUIRE_ENTER_POS             1800L
#define KEY1_CD_REACQUIRE_ENTER_BLACK_MAX          2U
#define KEY1_CD_CENTER_EXIT_POS                 1000L
#define KEY1_CD_CENTER_EXIT_BLACK_MIN              3U
/* KEY1 DA-only correction limits; shared P/D and sign remain unchanged. */
#define KEY1_DA_NORMAL_CORR_MAX_MM_S              80L
#define KEY1_DA_EDGE_CORR_MAX_MM_S               110L
#define KEY1_DA_CORR_SLEW_MM_S_PER_TICK            4L
/* KEY1普通巡线内轮最低目标速度；边缘、丢线和终点制动不受此限。 */
#define KEY1_MIN_TRACK_INNER_SPEED_MM_S          210L
/* 外轮已饱和时，普通巡线在曲率前馈之外最多保留的附加转向量。 */
#define KEY1_SATURATION_EXTRA_STEER_MM_S          20L
/* 正常半圆总转向量不超过中心速度的23%，对应左右轮速比约1.6:1。 */
#define KEY1_ARC_MAX_STEERING_PERMILLE            230L
/* 线路转向唯一符号：+1表示正位置误差使左轮加速、右轮减速。 */
#define LINE_STEER_SIGN                            1L
/* KEY1 软启动斜坡时间；调小提速更快，调大起步更平稳。 */
#define KEY1_STARTUP_RAMP_MS                     750U
#define KEY1_STARTUP_STABLE_MS                   400U
#define KEY1_STARTUP_RAMP_COMPLETE_MS            750U
/* KEY1 软启动阶段 PWM 上限。 */
#define KEY1_STARTUP_PWM_LIMIT                   800L
/* KEY1 直线基础 PWM；不得超过现有 900 安全上限。 */
#define KEY1_PWM_STRAIGHT                        900L
/* KEY1 轻弯基础 PWM。 */
#define KEY1_PWM_GENTLE                          900L
/* KEY1 中弯基础 PWM。 */
#define KEY1_PWM_MEDIUM                          870L
/* KEY1 急弯基础 PWM；调低可提高弯道稳定性。 */
#define KEY1_PWM_HARD                            760L
/* KEY1 中心误差上限。 */
#define KEY1_ERR_CENTER                          250L
/* KEY1 轻弯误差上限。 */
#define KEY1_ERR_GENTLE                          850L
/* KEY1 中弯误差上限。 */
#define KEY1_ERR_MEDIUM                         1800L
/* KEY1 急弯判定门限。 */
#define KEY1_ERR_HARD                           2800L
/* KEY1 中心区差速 PWM 上限。 */
#define KEY1_CORR_CENTER_LIMIT                    60L
/* KEY1 轻弯差速 PWM 上限。 */
#define KEY1_CORR_GENTLE_LIMIT                   130L
/* KEY1 中弯差速 PWM 上限。 */
#define KEY1_CORR_MEDIUM_LIMIT                   220L
/* KEY1 急弯差速 PWM 上限。 */
#define KEY1_CORR_HARD_LIMIT                     310L
/* KEY1 常规弯道内轮建议下限；极大误差或快速变化时自动解除以保证转向。 */
#define KEY1_MIN_INNER_PWM                       480L
/* KEY1 最后减速区长度。 */
#define KEY1_APPROACH_LEAD_MM                    300U
/* KEY1 最后减速区基础 PWM。 */
#define KEY1_APPROACH_PWM                        560L
/* KEY1 最后减速区差速 PWM 上限。 */
#define KEY1_APPROACH_CORR_LIMIT                 160L
/* KEY1 每控制周期基础 PWM 最大上升量。 */
#define KEY1_BASE_SLEW_UP                          8L
/* KEY1 每控制周期基础 PWM 最大下降量。 */
#define KEY1_BASE_SLEW_DOWN                       24L
/* KEY1 每控制周期差速 PWM 最大变化量。 */
#define KEY1_CORR_SLEW                            16L
/* KEY1 只有超过该里程后才允许 A 点事件完成一圈，防止前半程误停。 */
#define KEY1_FINISH_MIN_DISTANCE_MM             A_SEARCH_ENABLE_MM
/* KEY1边缘进入位置门限；调小会更早进入抢救状态。 */
#define KEY1_EDGE_ENTER_POS                     3200L
/* 已进入边缘后只有回到该位置以内才允许开始退出确认。 */
#define KEY1_EDGE_EXIT_POS                      2300L
/* KEY1进入边缘的黑点数阈值；black_count=2不会单独触发。 */
#define KEY1_EDGE_ENTER_BLACK_COUNT                1U
/* KEY1边缘进入/退出连续确认时间，均由5ms高速控制周期计时。 */
#define KEY1_EDGE_ENTER_CONFIRM_MS                30U
#define KEY1_EDGE_EXIT_CONFIRM_MS                100U
#define KEY1_EDGE_ENTER_CONFIRM_TICKS \
    (KEY1_EDGE_ENTER_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_EDGE_EXIT_CONFIRM_TICKS \
    (KEY1_EDGE_EXIT_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
/* KEY1 DA-only stable window and time-confirmed EDGE state machine. */
#define KEY1_DA_STABLE_START_MM      KEY1_GEOMETRY_D_MM
#define KEY1_DA_STABLE_END_MM        A_SEARCH_ENABLE_MM
#define KEY1_DA_EDGE_RAW_POS                    3000L
#define KEY1_DA_EDGE_FILTERED_EXIT_POS          2200L
#define KEY1_DA_EDGE_ENTER_BLACK_MAX               2U
#define KEY1_DA_EDGE_SEVERE_BLACK_MAX              1U
#define KEY1_DA_EDGE_EXIT_BLACK_MIN                3U
#define KEY1_DA_EDGE_ENTER_CONFIRM_MS             80U
#define KEY1_DA_EDGE_SEVERE_CONFIRM_MS            40U
#define KEY1_DA_EDGE_EXIT_CONFIRM_MS             120U
#define KEY1_DA_EDGE_ENTER_CONFIRM_TICKS \
    (KEY1_DA_EDGE_ENTER_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_DA_EDGE_SEVERE_CONFIRM_TICKS \
    (KEY1_DA_EDGE_SEVERE_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_DA_EDGE_EXIT_CONFIRM_TICKS \
    (KEY1_DA_EDGE_EXIT_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
/* Flag a center-target drop larger than 60 mm/s in a 100 ms DA window. */
#define KEY1_DA_STUTTER_WINDOW_MS                100U
#define KEY1_DA_STUTTER_WINDOW_TICKS \
    (KEY1_DA_STUTTER_WINDOW_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_DA_STUTTER_DROP_MM_S                 60L
/* KEY2/KEY3保持上一版即时边缘门限，不参与本轮KEY1迟滞调整。 */
#define OTHER_PROFILE_EDGE_ENTER_POS            2800L
#define OTHER_PROFILE_EDGE_ENTER_BLACK_COUNT       1U
#define OTHER_PROFILE_EDGE_BLACK_MIN_POS          850L
/* KEY1 边缘预警基础 PWM；调小更利于回线，过小会损失弯道速度。 */
#define KEY1_EDGE_BASE_PWM                       650L
/* KEY1 边缘预警差速上限；调大转向更强，过大会引起摆动。 */
#define KEY1_EDGE_CORR_LIMIT                     310L
/* KEY1 边缘预警内轮最低 PWM，用于禁止反转并保留可控前进。 */
#define KEY1_EDGE_INNER_PWM_MIN                  280L
/* KEY1 边缘预警外轮最高 PWM，保持现有 900 安全上限。 */
#define KEY1_EDGE_OUTER_PWM_MAX                  900L
/* KEY1 完全丢线后的平均基础 PWM。 */
#define KEY1_LOST_RECOVERY_BASE_PWM              530L
/* KEY1 完全丢线后的目标左右差速。 */
#define KEY1_LOST_RECOVERY_CORR_PWM              230L
/* KEY1 丢线恢复外轮参考 PWM。 */
#define KEY1_LOST_RECOVERY_OUTER_PWM             760L
/* KEY1 丢线恢复内轮参考 PWM。 */
#define KEY1_LOST_RECOVERY_INNER_PWM             300L
/* KEY1 独立丢线恢复时间上限；调大容错更强，但搜索范围更大。 */
#define KEY1_LOST_RECOVERY_TIMEOUT_MS           1400U
/* KEY1 丢线恢复里程上限；达到后即使未超时也安全停车。 */
#define KEY1_LOST_RECOVERY_MAX_DISTANCE_MM       280U
/* KEY1 中心区差速 PWM 每周期向零衰减量。 */
#define KEY1_CENTER_CORR_DECAY_STEP                6L
/* KEY1 中心区积分泄漏移位；2 表示每周期保留约 3/4。 */
#define KEY1_INTEGRAL_LEAK_SHIFT                   2U

/* ======================== KEY2：稳定 A 到 B ======================== */
/* KEY2唯一有效停车目标；不修改全局编码器比例和既有速度参数。 */
/* KEY2 的 B 点评分交叉位置，不代表最终停车位置。 */
#define KEY2_B_CROSS_DISTANCE_MM                1480U
/* 兼容旧字段，含义固定为 B 交叉点。 */
#define KEY2_STOP_DISTANCE_MM \
    KEY2_B_CROSS_DISTANCE_MM
/* 通过 B 后的增量里程、中心限速和无里程增长超时。 */
#define KEY2_BC_STOP_PROGRESS_PERMILLE            500U
/* KEY2-only BC end calibration; independent of KEY1 geometry tuning. */
#define KEY2_BC_END_DISTANCE_MM                   2960U
/* Absolute odometry target at 50% progress from B to C. */
#define KEY2_BC_MID_TARGET_DISTANCE_MM \
    (KEY2_B_CROSS_DISTANCE_MM + \
     ((KEY2_BC_END_DISTANCE_MM - KEY2_B_CROSS_DISTANCE_MM) / 2U))
/* Travel after the B score crossing before the midpoint stop. */
#define KEY2_POST_B_PASS_MM \
    (KEY2_BC_MID_TARGET_DISTANCE_MM - KEY2_B_CROSS_DISTANCE_MM)
/* Independent B-to-midpoint encoder-stall timeout. */
#define KEY2_POST_B_PASS_TIMEOUT_MS             5000U
/* Remaining distance where smooth midpoint deceleration begins. */
#define KEY2_BC_MID_DECEL_DISTANCE_MM             140U
/* Remaining distance where final crawl begins. */
#define KEY2_BC_MID_CRAWL_DISTANCE_MM              40U
/* Center speed at the entry of the final 40 mm. */
#define KEY2_BC_MID_APPROACH_SPEED_MM_S            170L
/* Center speed at the BC midpoint stop target. */
#define KEY2_BC_MID_CRAWL_SPEED_MM_S               110L
/* KEY2 调试目标时间、成绩截止时间和异常安全保护。 */
#define KEY2_TARGET_MS                          7000U
#define KEY2_SCORE_DEADLINE_MS                  8000U
#define KEY2_SAFETY_TIMEOUT_MS                 14000U
#define KEY2_WARNING_MS                       KEY2_SCORE_DEADLINE_MS
#define KEY2_HARD_TIMEOUT_MS                  KEY2_SAFETY_TIMEOUT_MS
/* KEY2 直线、边缘和丢线目标速度，单位mm/s。 */
#define KEY2_SPEED_STRAIGHT_MM_S                240L
/* KEY2 normal, valid, non-edge AB target before the B score crossing. */
/* Center target for valid, centered tracking before the B score crossing. */
#define KEY2_AB_NORMAL_SPEED_MM_S               250L
/* Diagnostic target for the latched A-to-B crossing time. */
#define KEY2_AB_TARGET_TIME_MS                  6900U
/* Per-tick rise limit for normal centered KEY2 tracking before B. */
#define KEY2_AB_SLEW_UP_MM_S_PER_TICK              2L
/* Per-tick fall limit for normal centered KEY2 tracking before B. */
#define KEY2_AB_SLEW_DOWN_MM_S_PER_TICK            3L
#define KEY2_SPEED_EDGE_MM_S                    190L
#define KEY2_SPEED_LOST_RECOVERY_MM_S           150L
/* KEY2 每5ms目标速度上升/下降限幅。 */
#define KEY2_SPEED_RAMP_UP_MM_S_PER_TICK          6L
#define KEY2_SPEED_RAMP_DOWN_MM_S_PER_TICK       10L
/* KEY2 线路PD和异常状态最大单侧速度修正。 */
#define KEY2_LINE_CORR_MAX_MM_S                  45L
#define KEY2_EDGE_CORR_SPEED_MM_S                80L
#define KEY2_LOST_CORR_SPEED_MM_S                80L
/* KEY2 平滑启动斜坡时间。 */
#define KEY2_STARTUP_RAMP_MS                    1500U
/*
 * KEY2 ball-carrying launch slew.  At the 5 ms control period, +1 mm/s per
 * tick limits commanded longitudinal acceleration to 200 mm/s^2.  Keep this
 * separate from the normal KEY2 slew so the post-launch AB timing controller
 * retains its existing response.
 */
#define KEY2_STABLE_START_RAMP_UP_MM_S_PER_TICK     1L
/* KEY2 启动阶段 PWM 上限。 */
#define KEY2_STARTUP_PWM_LIMIT                   700L
/* KEY2 直线基础 PWM。 */
#define KEY2_PWM_STRAIGHT                        780L
/* KEY2 轻弯基础 PWM。 */
#define KEY2_PWM_GENTLE                          750L
/* KEY2 中弯基础 PWM。 */
#define KEY2_PWM_MEDIUM                          690L
/* KEY2 急弯基础 PWM。 */
#define KEY2_PWM_HARD                            600L
/* KEY2 中心、轻弯、中弯、急弯误差门限。 */
#define KEY2_ERR_CENTER                          250L
#define KEY2_ERR_GENTLE                          700L
#define KEY2_ERR_MEDIUM                         1500L
#define KEY2_ERR_HARD                           2500L
/* KEY2 分段差速 PWM 上限，最大值保持为 180。 */
#define KEY2_CORR_CENTER_LIMIT                    55L
#define KEY2_CORR_GENTLE_LIMIT                   130L
#define KEY2_CORR_MEDIUM_LIMIT                   160L
#define KEY2_CORR_HARD_LIMIT                     180L
/* KEY2 基础 PWM 上升、下降和差速变化率；数值越小越平滑。 */
#define KEY2_BASE_SLEW_UP                          5L
#define KEY2_BASE_SLEW_DOWN                       12L
#define KEY2_CORR_SLEW                             8L

/* ======================== KEY3：稳定整圈并通过 A ======================== */
/* KEY3 目标圈时、成绩截止时间和异常安全保护。 */
#define KEY3_TARGET_LAP_MS                    27000U
#define KEY3_SCORE_DEADLINE_MS                30000U
#define KEY3_SAFETY_TIMEOUT_MS                42000U
#define KEY3_TARGET_MS                        KEY3_TARGET_LAP_MS
#define KEY3_WARNING_MS                       KEY3_SCORE_DEADLINE_MS
#define KEY3_HARD_TIMEOUT_MS                  KEY3_SAFETY_TIMEOUT_MS
/* 通过 A 后的中心限速和无里程增长超时。 */
#define KEY3_POST_A_TO_AB_MID_MM \
    (KEY2_B_CROSS_DISTANCE_MM / 2U)
#define KEY3_POST_A_PASS_MM \
    KEY3_POST_A_TO_AB_MID_MM
#define KEY3_POST_A_CRUISE_SPEED_MM_S             200L
/* Entry seed may lead measured speed by at most this amount. */
#define KEY3_POST_A_ENTRY_ACTUAL_HEADROOM_MM_S      20L
/*
 * KEY3-only post-A acceleration is accumulated in Q8 so 100 mm/s^2 can be
 * represented exactly at the 5 ms control period (0.5 mm/s per tick).
 */
#define KEY3_POST_A_SPEED_Q_SHIFT                    8U
#define KEY3_POST_A_SPEED_Q_ONE \
    (1L << KEY3_POST_A_SPEED_Q_SHIFT)
#define KEY3_POST_A_ACCEL_LIMIT_MM_S2              100L
#define KEY3_POST_A_SLEW_UP_Q8_PER_TICK \
    ((KEY3_POST_A_ACCEL_LIMIT_MM_S2 * (int32_t)CONTROL_PERIOD_US * \
      KEY3_POST_A_SPEED_Q_ONE) / 1000000L)
#define KEY3_POST_A_SLEW_DOWN_MM_S_PER_TICK         2L
/* Time used to fade the retained DA curve feedforward into AB straight. */
#define KEY3_POST_A_CURVE_FF_BLEND_MS              400U
#define KEY3_AB_MID_DECEL_DISTANCE_MM              160U
#define KEY3_AB_MID_CRAWL_DISTANCE_MM               40U
#define KEY3_AB_MID_APPROACH_SPEED_MM_S             180L
#define KEY3_AB_MID_CRAWL_SPEED_MM_S                110L
#define KEY3_POST_A_PASS_TIMEOUT_MS              5000U
/* KEY3 直线、半圆、边缘、丢线和A点搜索中心目标速度，单位mm/s。 */
#define KEY3_SPEED_STRAIGHT_MM_S                285L
#define KEY3_SPEED_ARC_MM_S                     245L
#define KEY3_SPEED_EDGE_MM_S                    210L
#define KEY3_SPEED_LOST_RECOVERY_MM_S           170L
#define KEY3_SPEED_A_SEARCH_MM_S                220L
/*
 * KEY3-only measured track boundaries.  These values deliberately do not
 * replace the historical map or the independently calibrated KEY1 geometry.
 */
#define KEY3_GEOMETRY_B_MM                      1480U
#define KEY3_GEOMETRY_C_MM                      2960U
#define KEY3_GEOMETRY_D_MM                      4440U
/* Keep the existing 150 mm transition span (75 mm on either side). */
#define KEY3_TRANSITION_HALF_WIDTH_MM             75U
/* KEY3-only cruise multiplier; A-search, braking, lost and finish are excluded. */
/* Normal KEY3 cruise multiplier; 925 means 0.925 times the base profile. */
#define KEY3_CRUISE_SCALE_PERMILLE               925U
/* Fraction form used by the normal-turn clamp; must match the permille value. */
#define KEY3_CRUISE_SCALE_NUM                    925L
#define KEY3_CRUISE_SCALE_DEN                   1000L
/* KEY3 每5ms目标速度上升/下降限幅。 */
#define KEY3_SPEED_RAMP_UP_MM_S_PER_TICK          5L
#define KEY3_SPEED_RAMP_DOWN_MM_S_PER_TICK        8L
/* 评分点后每 5 ms 的中心速度下降/上升限幅。 */
#define POST_PASS_SLEW_DOWN_MM_S_PER_TICK          6L
#define POST_PASS_SLEW_UP_MM_S_PER_TICK            3L
/* 仅KEY2/KEY3启动前900ms使用，不形成永久左右偏置。 */
#define STABLE_START_LINE_CONFIRM_MS               40U
#define STABLE_START_STEER_MAX_MM_S                 35L
#define STABLE_START_STEER_RATIO_PERCENT            25L
#define STABLE_START_MIN_WHEEL_MM_S                  60L
#define STABLE_START_STRAIGHT_END_MS               250U
#define STABLE_START_BLEND_MID_MS                  700U
#define STABLE_START_BLEND_END_MS                 1400U
#define STABLE_START_SPEED_STABLE_MS               100U
#define STABLE_START_SPEED_READY_MM_S                60L
#define STABLE_START_SPEED_DIFF_MAX_MM_S             80L
#define STABLE_START_SYNC_K_NUM                       1L
#define STABLE_START_SYNC_K_DEN                       3L
#define STABLE_START_SYNC_MAX_MM_S                   35L
#define STABLE_START_SYNC_ENABLE_MS                  50U
#define STABLE_START_SYNC_DISABLE_MS               1500U
/* Final per-side steering limit after line, yaw and wheel-sync corrections. */
#define STABLE_START_TOTAL_STEER_MAX_MM_S            35L
#define STABLE_START_LINE_CONFIRM_TICKS \
    (STABLE_START_LINE_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define STABLE_START_SPEED_STABLE_TICKS \
    (STABLE_START_SPEED_STABLE_MS * 1000U / CONTROL_PERIOD_US)
/* KEY3 正常PD、边缘和丢线最大单侧速度修正。 */
#define KEY3_LINE_CORR_MAX_MM_S                  70L
#define KEY3_EDGE_CORR_SPEED_MM_S               110L
#define KEY3_LOST_CORR_SPEED_MM_S               100L
/* KEY3 A点末段丢线专用时间与里程上限。 */
#define KEY3_FINISH_LOST_TIMEOUT_MS            1800U
#define KEY3_FINISH_LOST_MAX_MM                 350U
#define KEY3_FINISH_REACQUIRE_SPEED_MM_S         180L
#define KEY3_FINISH_REACQUIRE_CORR_MM_S          110L
/* KEY3 最平滑启动斜坡时间。 */
#define KEY3_STARTUP_RAMP_MS                    1500U
/* KEY3 ball-carrying launch slew: 1 mm/s every 5 ms = 200 mm/s^2. */
#define KEY3_STABLE_START_RAMP_UP_MM_S_PER_TICK     1L
/* KEY3 启动阶段 PWM 上限。 */
#define KEY3_STARTUP_PWM_LIMIT                   680L
/* KEY3 直线、轻弯、中弯和急弯基础 PWM。 */
#define KEY3_PWM_STRAIGHT                        860L
#define KEY3_PWM_GENTLE                          810L
#define KEY3_PWM_MEDIUM                          740L
#define KEY3_PWM_HARD                            650L
/* KEY3 中心、轻弯、中弯、急弯误差门限。 */
#define KEY3_ERR_CENTER                          250L
#define KEY3_ERR_GENTLE                          800L
#define KEY3_ERR_MEDIUM                         1700L
#define KEY3_ERR_HARD                           2600L
/* KEY3 分段差速 PWM 上限。 */
#define KEY3_CORR_CENTER_LIMIT                    65L
#define KEY3_CORR_GENTLE_LIMIT                   130L
#define KEY3_CORR_MEDIUM_LIMIT                   190L
#define KEY3_CORR_HARD_LIMIT                     250L
/* KEY3 通过 A 后的低速基础 PWM 和差速上限。 */
#define KEY3_PASS_PWM                            360L
#define KEY3_PASS_CORR_LIMIT                     100L
/* KEY3 达到该里程后进入 A 点重点搜索和稳定接近状态。 */
#define KEY3_FINISH_SEARCH_START_MM             A_SEARCH_ENABLE_MM
/* KEY3 只有超过该里程的新基准线事件才能计为返回 A。 */
#define KEY3_A_MARKER_MIN_DISTANCE_MM           A_SEARCH_ENABLE_MM
/* KEY3 达到该里程仍无横线时进入低速编码器回退搜索。 */
#define KEY3_ENCODER_FALLBACK_MM                A_SEARCH_SOFT_END_MM
/* KEY3 达到该里程仍无横线时最终安全停车。 */
#define KEY3_ENCODER_HARD_STOP_MM               A_SEARCH_HARD_END_MM
/* KEY3 接近 A 点时的基础 PWM。 */
#define KEY3_APPROACH_PWM                        520L
/* KEY3 接近 A 点时的差速 PWM 上限。 */
#define KEY3_APPROACH_CORR_LIMIT                 160L
/* KEY3 基础 PWM 上升、下降和差速变化率，三任务中最平滑。 */
#define KEY3_BASE_SLEW_UP                          3L
#define KEY3_BASE_SLEW_DOWN                        8L
#define KEY3_CORR_SLEW                             5L

/* ======================== PID 回零与可选滚球速度保护接口 ======================== */
/* 中心区积分泄漏移位；3 表示每周期保留约 7/8。 */
#define PID_INTEGRAL_LEAK_SHIFT                    3U
/* 中心区每周期至少向零衰减的差速 PWM。 */
#define CENTER_CORR_DECAY_STEP                     4L
/* 中心区每周期向零衰减的巡线角速度，单位 mrad/s。 */
#define CENTER_LINE_CORR_DECAY_MRAD_S             25L
/* 误差微分低于该值时才启用中心区强制回零，避免正在快速偏离时迟钝。 */
#define CENTER_DERIVATIVE_MAX                     120L
/* 地图前馈低于该值才视为直线中心区，防止回零逻辑抹掉半圆必要差速。 */
#define CENTER_MAP_FEEDFORWARD_MAX_MRAD_S          80L
/* 地图前馈达到该值时基础 PWM 至少切换到轻弯档。 */
#define PROFILE_CURVE_GENTLE_MRAD_S                200L
/* 地图前馈达到该值时基础 PWM 至少切换到中弯档。 */
#define PROFILE_CURVE_MEDIUM_MRAD_S                500L
/* 有可靠球误差时开始平滑降速的误差门限；当前工程未接入该实时信号。 */
#define BALL_ERR_SPEED_REDUCE_MM                    6L
/* 有可靠球误差时进入稳定恢复速度的门限；当前仅保留接口。 */
#define BALL_ERR_CRITICAL_MM                       10L
/* 左右任务里程绝对差达到该值时在日志中报警；本轮不改全局比例。 */
#define ENCODER_DIFF_WARN_MM                      800U

/* ======================== 固定 H 形赛道地图与速度 ======================== */
/*
 * 固定赛道相位图的历史AB几何边界，仅用于曲率前馈切段；
 * KEY2停车不读取该值，唯一停车目标是KEY2_STOP_DISTANCE_MM=1480。
 */
#define TRACK_AB_ODOM_MM                       1380U
/* 每个半圆按当前编码器比例估计的中心里程。 */
#define TRACK_ARC_ODOM_MM                      1450U
/* AB 直线里程别名。 */
#define MAP_AB_LENGTH_MM                       TRACK_AB_ODOM_MM
/* 半圆里程别名。 */
#define MAP_SEMICIRCLE_LENGTH_MM               TRACK_ARC_ODOM_MM
/* AB 段终点累计里程，自动等于 AB 长度。 */
#define MAP_AB_END_MM                          MAP_AB_LENGTH_MM
/* BC 半圆终点累计里程，由前段自动累加。 */
#define MAP_BC_END_MM                          (MAP_AB_END_MM + MAP_SEMICIRCLE_LENGTH_MM)
/* CD 直线终点累计里程。 */
#define MAP_CD_END_MM                          (MAP_BC_END_MM + MAP_AB_LENGTH_MM)
/* DA 半圆终点累计里程，即一圈标称总长。 */
#define MAP_DA_END_MM                          (MAP_CD_END_MM + MAP_SEMICIRCLE_LENGTH_MM)
/* 两个半圆段的中心线半径，单位 mm。 */
#define MAP_CURVE_RADIUS_MM                     500L
/* 直线与弯道边界两侧的速度/前馈渐变半宽，总渐变区约150mm。 */
#define MAP_TRANSITION_HALF_WIDTH_MM             75U
/* 标准速度档的直线目标速度，单位 mm/s。 */
#define MAP_STRAIGHT_SPEED_MM_S                 460L
/* 标准速度档的半圆目标速度，单位 mm/s。 */
#define MAP_CURVE_SPEED_MM_S                    350L
/* 线偏差较大时允许降到的最低巡线速度，单位 mm/s。 */
#define MAP_MIN_TRACK_SPEED_MM_S                275L
/* 检测到终点横线后继续爬行的速度，单位 mm/s。 */
#define LINE_FINISH_CRAWL_SPEED_MM_S            110L

/* ======================== 巡线 PID 与动态降速 ======================== */
/* 新RAW_POS与上一RAW_POS的短滤波权重：3/4新值+1/4旧值。 */
#define LINE_RAW_POSITION_NEW_WEIGHT              3L
#define LINE_RAW_POSITION_WEIGHT_DEN              4L
/* 线路PD的P系数分子/分母，输出单位mm/s。 */
#define LINE_SPEED_KP_NUM                         1L
#define LINE_SPEED_KP_DEN                        45L
/* 线路PD的D系数分子/分母，误差变化仅在新UART帧到达时更新。 */
#define LINE_SPEED_KD_NUM                         1L
#define LINE_SPEED_KD_DEN                        10L
/* 防蛇形状态下降低P到原来的3/4。 */
#define LINE_OSC_P_SCALE_NUM                      3L
#define LINE_OSC_P_SCALE_DEN                      4L
/* 防蛇形状态把D提高到原来的5/4。 */
#define LINE_OSC_D_SCALE_NUM                      5L
#define LINE_OSC_D_SCALE_DEN                      4L
/* 500ms窗口内有效误差符号切换达到4次时启用防蛇形。 */
#define LINE_OSC_WINDOW_MS                      500U
#define LINE_OSC_WINDOW_TICKS                  (LINE_OSC_WINDOW_MS * 1000U / CONTROL_PERIOD_US)
#define LINE_OSC_SIGN_CHANGE_LIMIT                4U
/* 低于该误差不计入符号切换，避免中心噪声误触发。 */
#define LINE_OSC_SIGN_DEADBAND                   300L
/* 进入中心区后每个新传感器帧将线路速度修正向0收敛的步长。 */
#define LINE_CORR_CENTER_DECAY_MM_S               12L
/* 线路控制默认禁用I项；左右电机稳态误差由轮速PI处理。 */
#define LINE_INTEGRAL_ENABLED                      0
/* 命令抖动统计窗口；检测NORMAL/EDGE切换和速度/差速指令大跳变。 */
#define COMMAND_OSC_WINDOW_MS                    500U
#define COMMAND_OSC_WINDOW_TICKS \
    (COMMAND_OSC_WINDOW_MS * 1000U / CONTROL_PERIOD_US)
/* 500ms内同类命令跳变达到该次数后进入抑制状态。 */
#define COMMAND_OSC_EVENT_LIMIT                    3U
/* 中心速度、线路差速和估算轮间差速的大跳变门限，单位mm/s。 */
#define COMMAND_OSC_CENTER_DELTA_MM_S            100L
#define COMMAND_OSC_LINE_CORR_DELTA_MM_S          80L
#define COMMAND_OSC_WHEEL_DIFF_DELTA_MM_S        150L
/* 命令抖动触发后的状态冻结/阻尼保持时间。 */
#define COMMAND_OSC_HOLD_MS                      150U
#define COMMAND_OSC_HOLD_TICKS \
    (COMMAND_OSC_HOLD_MS * 1000U / CONTROL_PERIOD_US)
/* 命令抖动状态下P降至85%，D提高到115%。 */
#define COMMAND_OSC_P_SCALE_NUM                   85L
#define COMMAND_OSC_P_SCALE_DEN                  100L
#define COMMAND_OSC_D_SCALE_NUM                  115L
#define COMMAND_OSC_D_SCALE_DEN                  100L

/* 转向响应诊断：大误差保持300ms后检查误差绝对值是否至少下降200。 */
#define STEER_RESPONSE_ERROR_MIN                1500L
#define STEER_RESPONSE_WINDOW_MS                 300U
#define STEER_RESPONSE_WINDOW_TICKS \
    (STEER_RESPONSE_WINDOW_MS * 1000U / CONTROL_PERIOD_US)
#define STEER_RESPONSE_MIN_IMPROVEMENT           200L

/* KEY1在19.5秒完成5833mm标定圈所需的平均中心速度。 */
#define KEY1_CAPABILITY_TARGET_MS              18000U
#define KEY1_REQUIRED_AVG_SPEED_MM_S             322U
/* 两轮接近安全PWM上限并稳定300ms后才更新实测最大中心速度。 */
#define KEY1_CAPABILITY_PWM_MIN                  900L
#define KEY1_CAPABILITY_ERROR_MAX               1500L
#define KEY1_CAPABILITY_SAMPLE_MS                500U
#define KEY1_CAPABILITY_SAMPLE_TICKS \
    (KEY1_CAPABILITY_SAMPLE_MS * 1000U / CONTROL_PERIOD_US)

/* KEY1专用时间进度补偿；只改变中心目标，KEY3继续使用原15/30档。 */
#define KEY1_PROGRESS_BOOST_STAGE1_MM_S           15L
#define KEY1_PROGRESS_BOOST_STAGE2_MM_S           30L
#define KEY1_PROGRESS_BOOST_STAGE3_MM_S           45L
#define KEY1_PROGRESS_STAGE1_PERMILLE             40L
#define KEY1_PROGRESS_STAGE2_PERMILLE             80L
#define KEY1_PROGRESS_STAGE3_PERMILLE            140L
#define KEY1_PWM_BOOST_HEADROOM_TICKS            120L
/* Load compensation uses confirmed target/actual deficit and only boosts center speed. */
#define KEY1_LOAD_ENTER_DEFICIT_PERMILLE           80L
#define KEY1_LOAD_EXIT_DEFICIT_PERMILLE            40L
#define KEY1_LOAD_CONFIRM_MS                      300U
#define KEY1_LOAD_CONFIRM_TICKS \
    (KEY1_LOAD_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY1_LOAD_MAX_BOOST_MM_S                   40L
#define KEY3_LOAD_ENTER_DEFICIT_PERMILLE          100L
#define KEY3_LOAD_EXIT_DEFICIT_PERMILLE            50L
#define KEY3_LOAD_CONFIRM_MS                      400U
#define KEY3_LOAD_CONFIRM_TICKS \
    (KEY3_LOAD_CONFIRM_MS * 1000U / CONTROL_PERIOD_US)
#define KEY3_LOAD_MAX_BOOST_MM_S                   25L
#define LOAD_COMP_STABLE_ERROR_MAX               2200L
/* 直线 Kp 分子；实际 Kp = 7/25。 */
#define LINE_STRAIGHT_KP_NUM                      7L
/* 直线 Kp 分母。 */
#define LINE_STRAIGHT_KP_DEN                     25L
/* 直线 Kd 分子；实际 Kd = 5/4。 */
#define LINE_STRAIGHT_KD_NUM                      5L
/* 直线 Kd 分母。 */
#define LINE_STRAIGHT_KD_DEN                      4L
/* 直线 Ki 的除数；实际积分增量为误差/1200，调大 Ki 更弱。 */
#define LINE_STRAIGHT_KI_DEN                   1200L
/* 弯道 Kp 分子；实际 Kp = 1/4。 */
#define LINE_CURVE_KP_NUM                         1L
/* 弯道 Kp 分母。 */
#define LINE_CURVE_KP_DEN                         4L
/* 弯道 Kd 分子；实际 Kd = 1/1。 */
#define LINE_CURVE_KD_NUM                         1L
/* 弯道 Kd 分母。 */
#define LINE_CURVE_KD_DEN                         1L
/* 弯道 Ki 的除数；实际积分增量为误差/1600。 */
#define LINE_CURVE_KI_DEN                      1600L
/* 巡线积分累计绝对值上限，防止积分饱和。 */
#define LINE_INTEGRAL_LIMIT                   96000L
/* 仅由巡线 PID 产生的最大角速度修正，单位 mrad/s。 */
#define LINE_CORRECTION_MAX_MRAD_S             1000L
/* 地图前馈与巡线修正叠加后的最大转向角速度，单位 mrad/s。 */
#define LINE_MAX_STEER_MRAD_S                  1600L
/* 位置误差引起的最大线速度降幅，单位 mm/s。 */
#define LINE_SPEED_REDUCTION_MAX_MM_S           105L
/* 误差变化率引起的附加最大降速，单位 mm/s。 */
#define LINE_DERIV_SPEED_REDUCTION_MAX_MM_S      45L
/* 微分降速达到最大值时对应的误差变化率。 */
#define LINE_DERIV_SPEED_FULL_SCALE             600L
/* 中等偏差降速门限；误差达到 500 后基础速度降为 85%。 */
#define LINE_ERROR_SLOWDOWN_1                    500L
/* 较大偏差降速门限；误差达到 1500 后基础速度降为 70%。 */
#define LINE_ERROR_SLOWDOWN_2                   1500L
/* 严重偏差门限；误差达到 2500 后固定使用低速纠偏。 */
#define LINE_ERROR_SLOWDOWN_3                   2500L
/* 中等偏差时基础速度百分比。 */
#define LINE_SPEED_SCALE_1_PERCENT                85L
/* 较大偏差时基础速度百分比。 */
#define LINE_SPEED_SCALE_2_PERCENT                70L
/* 严重偏差时基础速度上限，单位 mm/s。 */
#define LINE_SEVERE_ERROR_SPEED_MM_S             220L
/* 误差降速后的绝对最低速度，单位 mm/s。 */
#define LINE_ERROR_MIN_SPEED_MM_S                180L

/* ======================== 终点、丢线与按键 ======================== */
/* H 形中心线一圈标称总长，自动等于 DA 段终点，当前为 6142 mm。 */
#define H_TRACK_NOMINAL_LENGTH_MM              MAP_DA_END_MM
/* 累计里程超过该值后才允许识别终点横线，单位 mm。 */
#define FINISH_ARM_DISTANCE_MM                 5000U
/* 运行达到该时间后才允许识别终点；2200 × 5 ms = 11 s。 */
#define FINISH_ARM_TIME_TICKS                  2200U
/* 横线连续确认周期；3 × 5 ms = 15 ms，防止单帧误触发终点。 */
#define FINISH_LINE_CONFIRM_TICKS                 3U
/* 传感器看到终点后继续前进的距离，取车体标记后移量，单位 mm。 */
#define FINISH_ADVANCE_MM                       VEHICLE_TEST_MARK_BEHIND_SENSOR_MM
/* 丢线后沿最后方向继续保持的时间；8 × 5 ms = 40 ms。 */
#define LINE_LOST_GRACE_TICKS                    8U
/* 连续丢线安全停车超时，单位 ms。 */
#define LINE_LOST_TIMEOUT_MS                    600U
/* 丢线停车周期数，由超时时间自动换算。 */
#define LINE_LOST_STOP_TICKS                    (LINE_LOST_TIMEOUT_MS * 1000U / CONTROL_PERIOD_US)
/* 丢线搜索阶段的前进速度，单位 mm/s。 */
#define LINE_SEARCH_SPEED_MM_S                   70L
/* 丢线搜索时叠加的转向角速度，单位 mrad/s。 */
#define LINE_SEARCH_RATE_MRAD_S                 700L
/* 重新检测到线后连续确认帧数；确认期间保持低速恢复，防止单帧误回归。 */
#define LINE_REACQUIRE_CONFIRM_COUNT              3U

/*
 * KEY1/KEY3 的唯一稳定巡线控制配置。数值直接引用已经稳定运行的
 * KEY3 参数；KEY1 只能通过 task_speed_profile_t 改变中心速度。
 */
#define STABLE_LINE_CENTER_DEADBAND              KEY3_ERR_CENTER
#define STABLE_LINE_CORR_LIMIT_MM_S              KEY3_LINE_CORR_MAX_MM_S
#define STABLE_EDGE_CORR_LIMIT_MM_S              KEY3_EDGE_CORR_SPEED_MM_S
#define STABLE_EDGE_ENTER_POS                    OTHER_PROFILE_EDGE_ENTER_POS
#define STABLE_EDGE_EXIT_POS                     OTHER_PROFILE_EDGE_ENTER_POS
#define STABLE_EDGE_ENTER_BLACK_COUNT            OTHER_PROFILE_EDGE_ENTER_BLACK_COUNT
#define STABLE_EDGE_CONFIRM_TICKS                  1U
#define STABLE_LINE_CORR_SLEW_MM_S_PER_TICK      KEY3_CORR_SLEW
#define STABLE_LOST_RECOVERY_SPEED_MM_S          KEY3_SPEED_LOST_RECOVERY_MM_S
#define STABLE_LOST_RECOVERY_CORR_MM_S           KEY3_LOST_CORR_SPEED_MM_S
#define STABLE_LOST_TIMEOUT_MS                   LINE_LOST_TIMEOUT_MS
#define STABLE_LOST_DISTANCE_LIMIT_MM            UINT32_MAX

/* 非阻塞停车保持；仅 KEY1/KEY3 使用，不计入锁存的 LAP_MS。 */
#define FINISH_HOLD_MS                          1000U
#define FINISH_HOLD_TICKS \
    (FINISH_HOLD_MS * 1000U / CONTROL_PERIOD_US)
/* 启动按键消抖周期；8 × 5 ms = 40 ms。 */
#define START_BUTTON_DEBOUNCE_TICKS               8U

/* ======================== ICM42688 与航向反馈 ======================== */
/* ICM42688 功能开关：1=启用，0=关闭。 */
#define ENABLE_ICM42688                           1
/* AD0=LOW 时的 I2C 地址。 */
#define ICM42688_I2C_ADDRESS_LOW               0x68U
/* AD0=HIGH 时的 I2C 地址。 */
#define ICM42688_I2C_ADDRESS_HIGH              0x69U
/* 陀螺仪采样间隔；2 × 5 ms = 10 ms，即 100 Hz。 */
#define ICM42688_SAMPLE_PERIOD_TICKS              2U
/* 陀螺仪数据过期门限；10 × 5 ms = 50 ms。 */
#define ICM42688_STALE_TIMEOUT_TICKS             10U
/* 上电静止零偏校准所采集的样本数。 */
#define ICM42688_CALIBRATION_SAMPLES             200U
/* 角速度低通滤波周期数；调大更平滑但相位延迟更高。 */
#define ICM42688_RATE_FILTER_TICKS                 4U
/* Z 轴角速度方向反相：1=反相，0=不反相。 */
#define ICM42688_GYRO_Z_REVERSED                   0
/* 陀螺仪方向自动识别开关：1=自动锁定，0=使用固定符号。 */
#define ICM42688_AUTO_SIGN_ENABLED                 1
/* 自动识别时认为陀螺仪确实转动的最低角速度，单位 mrad/s。 */
#define ICM42688_SIGN_RATE_THRESHOLD_MRAD_S      250L
/* 自动识别时要求的最低转向命令，单位 mrad/s。 */
#define ICM42688_SIGN_COMMAND_THRESHOLD_MRAD_S   400L
/* 自动方向累计分数达到该值后锁定符号。 */
#define ICM42688_SIGN_LOCK_SCORE                   8L

/* 角速度误差比例增益，Q10；320/1024。 */
#define YAW_RATE_KP_Q10                         320L
/* 短期航向误差比例增益，Q10；192/1024。 */
#define YAW_HEADING_KP_Q10                      192L
/* 航向误差参与反馈的绝对值上限，单位 mrad。 */
#define YAW_HEADING_ERROR_LIMIT_MRAD            220L
/* 航向控制允许产生的最大左右轮速度修正，单位 mm/s。 */
#define YAW_CORRECTION_MAX_MM_S                  55L
/* 航向修正低通滤波周期数。 */
#define YAW_CORRECTION_FILTER_TICKS               3U
/* 陀螺仪相对编码器角速度的融合权重，Q10；896/1024=87.5%。 */
#define YAW_GYRO_WEIGHT_Q10                     896L

/* ======================== 遥测、速度档与 OLED ======================== */
/*
 * 诊断字段增加后单帧约2~3KB，改为60×5ms≈3.33Hz，避免115200bps
 * 串口持续满载；200Hz控制和传感器判断仍全部在中断中独立运行。
 */
#define LINE_TELEMETRY_PERIOD_TICKS              60U
/* 巡线遥测输出开关：1=启用，0=关闭。 */
#define LINE_TELEMETRY_ENABLE                     1
/* 扩展诊断日志相对 5 Hz RUN_DATA 的分频；5 表示约 1 Hz，降低串口占用。 */
#define RUN_AUX_TELEMETRY_DIVIDER                  5U
/* FULL 速度档比例，Q10；1024=100%。 */
#define SPEED_SCALE_FULL_Q10                    1024U
/* LOW 速度档比例，Q10；700/1024≈68.4%。 */
#define SPEED_SCALE_LOW_Q10                      700U
/* CRAWL 爬行速度档比例，Q10；448/1024=43.75%。 */
#define SPEED_SCALE_CRAWL_Q10                    448U

/* SSD1306 OLED 开关：1=启用，0=关闭；软件 I2C 为 SDA=PA8、SCL=PA9。 */
#define ENABLE_OLED_SSD1306                       1
/* Normal OLED refresh: 20 x 5 ms control ticks equals 100 ms. */
#define OLED_NORMAL_REFRESH_PERIOD_TICKS         20U
/* Latched-score priority refresh: 10 x 5 ms ticks equals at most 50 ms. */
#define OLED_SCORE_REFRESH_PERIOD_TICKS          10U

#endif
