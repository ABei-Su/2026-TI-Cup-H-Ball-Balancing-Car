#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* ======================== 控制周期与调试输出 ======================== */
/* 主控制周期，单位 us；5000 us = 5 ms。修改后必须同步检查定时器配置。 */
#define CONTROL_PERIOD_US                       5000U
/* 主控制频率，单位 Hz；应始终等于 1000000 / CONTROL_PERIOD_US。 */
#define CONTROL_FREQUENCY_HZ                    200U
/* 串口调试信息的输出间隔，单位 ms；调小会增加串口和 CPU 负担。 */
#define DEBUG_OUTPUT_PERIOD_MS                  100U
/* 调试输出间隔对应的控制周期数，由上面两个时间参数自动计算，不建议单独修改。 */
#define DEBUG_OUTPUT_PERIOD_TICKS               (DEBUG_OUTPUT_PERIOD_MS * 1000U / CONTROL_PERIOD_US)

/* ======================== 电机 PWM 与方向 ======================== */
/* TIMA1 PWM 周期计数值，PB2/CC0 与 PB3/CC1 共用；决定 PWM 频率。 */
#define MOTOR_PWM_PERIOD_TICKS                  3200U
/* 允许输出的最大 PWM 计数，自动取 PWM 周期减 1，不建议单独修改。 */
#define MOTOR_PWM_MAX_TICKS                     (MOTOR_PWM_PERIOD_TICKS - 1U)
/* 电机有效动作的最小 PWM；0 表示不强制补偿低占空比死区。 */
#define MOTOR_PWM_MIN_EFFECTIVE_TICKS           0U
/* 开环测试允许的最大 PWM 计数，用于防止测试命令输出过大。 */
#define MOTOR_OPEN_LOOP_LIMIT_TICKS             1200U

/* 左电机方向反相开关：1=反相，0=不反相；上层正指令始终代表车体前进。 */
#define LEFT_MOTOR_REVERSED                     1
/* 右电机方向反相开关：1=反相，0=不反相；应架空车轮确认方向。 */
#define RIGHT_MOTOR_REVERSED                    1

/* 左编码器计数方向反相开关：1=反相，0=不反相；前进时速度应为正。 */
#define LEFT_ENCODER_REVERSED                   0
/* 右编码器计数方向反相开关：1=反相，0=不反相；前进时速度应为正。 */
#define RIGHT_ENCODER_REVERSED                  1

/* 电机编码器每转的物理线数。 */
#define ENCODER_LINES                           13U
/* 电机减速比；电机轴转 22.569 圈时输出轴约转 1 圈。 */
#define MOTOR_GEAR_RATIO                        22.569f
/* 编码器译码倍频；2 表示双边沿/二倍频计数。 */
#define ENCODER_DECODE_MULTIPLIER               2U
/* 输出轴每转的编码器计数，13 × 22.569 × 2 = 586.794；当前仅作标定常量。 */
#define ENCODER_COUNTS_PER_OUTPUT_REV_X2        586.794f
/* 编码器速度平均窗口，单位控制周期；4 × 5 ms = 20 ms，调大更稳但响应更慢。 */
#define ENCODER_FILTER_WINDOW_TICKS             4U
/* 速度定点数的小数位数；8 表示使用 Q8 格式。 */
#define SPEED_Q_SHIFT                           8U
/* Q8 格式中的数值 1.0，即 256；由 SPEED_Q_SHIFT 自动计算。 */
#define SPEED_Q_ONE                             (1L << SPEED_Q_SHIFT)

/* ======================== 8 路灰度传感器 ======================== */
/* 探头安装方向：1=S1 在车体右侧，0=S1 在车体左侧。 */
#define LINE_SENSOR_S1_IS_RIGHT                 0
/* 黑线数字掩码的多数表决窗口，单位帧；建议使用奇数，调大更抗干扰但延迟更高。 */
#define LINE_SENSOR_FILTER_FRAMES               3U
/* 同时检测到黑线的通道数达到该值时判定为路口；当前为 6 路。 */
#define LINE_INTERSECTION_MIN_ACTIVE            6U
/* 每个通道在单个控制周期内连续采集的 ADC 次数，取平均后作为本帧值。 */
#define GRAY_ADC_SAMPLES_PER_CHANNEL            8U
/* ADC 跨控制周期滑动平均窗口；5 × 5 ms = 25 ms，瞬时异常只占均值的 1/5。 */
#define GRAY_ADC_AVERAGE_FRAMES                 5U
/* 等待单次 ADC 转换完成的最大轮询次数；超出后记录 ADC 超时。 */
#define GRAY_ADC_TIMEOUT_LOOPS                   50000U
/* 74HC4051 切换通道后的稳定等待 CPU 周期数；过小可能读到上一通道残留值。 */
#define GRAY_MUX_SETTLE_CYCLES                  64U
/* 白面或黑面校准时累计平均的帧数；32 帧可降低手抖和电噪声影响。 */
#define GRAY_CALIBRATION_CAPTURE_FRAMES         32U
/* 单通道白值与黑值允许的最小 ADC 差值；低于此值视为校准无效。 */
#define GRAY_CALIBRATION_MIN_SPAN               100U
/* 12 位 ADC 归一化最大值，对应 4095。 */
#define GRAY_NORMALIZED_MAX                     4095U
/* 8 路有效黑度总和的最低门限；低于该值认为没有检测到线。 */
#define GRAY_CENTROID_MIN_TOTAL_DARKNESS         256U
/* 每路黑度噪声底值；低于此值按 0 处理，调大可抑制白底噪声。 */
#define GRAY_CENTROID_DARKNESS_FLOOR              96U
/* 重心误差普通 IIR 滤波移位数；2 表示每次更新当前差值的 1/4。 */
#define GRAY_CENTROID_FILTER_SHIFT                  2U
/* 重心误差突变量门限；超过 ±900 时改用 1/2 更新，加快弯道响应。 */
#define GRAY_CENTROID_FAST_ERROR                   900L

/* ======================== 赛道与圈数 ======================== */
/* 固定赛道方向：1=逆时针，0=顺时针；会影响丢线后的优先搜索方向。 */
#define TRACK_COUNTERCLOCKWISE                  1
/* 上电默认巡线圈数，可由串口命令修改。 */
#define TRACK_DEFAULT_LAPS                      1U
/* 允许设置的最大圈数。 */
#define TRACK_MAX_LAPS                          5U
/* 每圈用于计圈的直角弯数量；方形赛道为 4。 */
#define TRACK_CORNERS_PER_LAP                   4U

/* ======================== 巡线重心 PD 与速度规划 ======================== */
/* 比例增益 Kp；调大纠偏更强，但过大会左右振荡。 */
#define LINE_KP                                 14L
/* 微分增益 Kd；调大可抑制摆动，但过大会放大传感器噪声。 */
#define LINE_KD                                 12L
/* PD 输出总缩放除数；调大等效于同时减弱 Kp、Kd。 */
#define LINE_OUTPUT_DIVISOR                     100L
/* 默认巡线速度等级，可在 LINE_SPEED_LEVEL_MIN～MAX 范围内调整。 */
#define LINE_SPEED_LEVEL_DEFAULT                4U
/* 串口允许设置的最低巡线速度等级。 */
#define LINE_SPEED_LEVEL_MIN                    2U
/* 串口允许设置的最高巡线速度等级。 */
#define LINE_SPEED_LEVEL_MAX                    5U
/* 速度等级 4 的附加微调量，Q8；当前增加 0.5 个速度单位。 */
#define LINE_SPEED_LEVEL_4_FINE_BOOST_Q8         (SPEED_Q_ONE / 2L)
/* 默认直线目标速度，Q8 编码器计数/周期；由默认等级和微调量自动计算。 */
#define LINE_BASE_TARGET_Q8                     (((int32_t)LINE_SPEED_LEVEL_DEFAULT * SPEED_Q_ONE) + LINE_SPEED_LEVEL_4_FINE_BOOST_Q8)
/* 误差增大进行降速时允许的最低整体目标速度，Q8；当前为 1.5。 */
#define LINE_MIN_TARGET_Q8                      (3L * SPEED_Q_ONE / 2L)
/* 正常巡线转弯时内轮允许的最低目标速度，Q8；当前为 0.5。 */
#define LINE_NORMAL_INNER_MIN_Q8                (SPEED_Q_ONE / 2L)
/* 正常巡线允许的最大左右差速修正量，Q8；当前为 2.0。 */
#define LINE_MAX_CORRECTION_Q8                  (2L * SPEED_Q_ONE)
/* 中心误差死区，误差绝对值不超过 600 时不进行 PD 纠偏。 */
#define LINE_ERROR_DEADBAND                     600L
/* 死区外从误差中扣除的偏移，通常等于死区以保证输出连续。 */
#define LINE_ERROR_OFFSET                       LINE_ERROR_DEADBAND
/* 微分项低通滤波除数；4 表示每次更新差值的 1/4，调大更平滑。 */
#define LINE_DERIVATIVE_FILTER_DIVISOR          4L
/* 微分误差绝对值上限，防止突发读数产生过大 D 项。 */
#define LINE_DERIVATIVE_LIMIT                   1200L
/* 每个控制周期允许纠偏量变化的最大值，Q8；调小更平顺但跟弯更慢。 */
#define LINE_CORRECTION_SLEW_Q8                 48L
/* 速度随偏差降低的满量程误差；误差达到 3000 时降到最低目标速度。 */
#define LINE_SPEED_ERROR_FULL_SCALE             3000L
/* 检测到路口时的直行目标速度，Q8；当前为 2.0。 */
#define INTERSECTION_TARGET_Q8                  (2L * SPEED_Q_ONE)

/* ======================== ICM42688 航向角速度阻尼 ======================== */
/* ICM42688 的低地址，AD0=0 时为 0x68。 */
#define ICM42688_I2C_ADDRESS_LOW               0x68U
/* ICM42688 的高地址，AD0=1 时为 0x69。 */
#define ICM42688_I2C_ADDRESS_HIGH              0x69U
/* 陀螺仪采样间隔，单位控制周期；2 × 5 ms = 10 ms，即 100 Hz。 */
#define GYRO_SAMPLE_PERIOD_TICKS                2U
/* 陀螺仪数据过期门限，单位控制周期；10 × 5 ms = 50 ms。 */
#define GYRO_STALE_TIMEOUT_TICKS                10U
/* 默认角速度阻尼除数；调大阻尼修正更弱，调小修正更强。 */
#define GYRO_DAMPING_DIVISOR_DEFAULT            1000L
/* 串口允许设置的最小阻尼除数，对应最强陀螺仪修正。 */
#define GYRO_DAMPING_DIVISOR_MIN                50L
/* 串口允许设置的最大阻尼除数，对应最弱陀螺仪修正。 */
#define GYRO_DAMPING_DIVISOR_MAX                2000L
/* 陀螺仪阻尼允许叠加的最大差速修正，Q8；当前为 0.5。 */
#define GYRO_MAX_CORRECTION_Q8                  (SPEED_Q_ONE / 2L)
/* 上电是否默认启用角速度阻尼：1=启用，0=关闭。 */
#define GYRO_FEEDBACK_DEFAULT_ENABLE            0

/* ======================== 90 度硬转弯状态机 ======================== */
/* 是否启用陀螺仪转角辅助：1=启用，0=只依赖灰度重新寻中。 */
#define GYRO_TURN_ENABLE                        1
/* 硬转弯目标角度，单位 0.001°；85000 表示 85°，预留机械惯性。 */
#define GYRO_TURN_TARGET_MDEG                   85000L
/* 至少转过该角度后才允许灰度中心线结束硬转，单位 0.001°；当前为 52°。 */
#define GYRO_TURN_MIN_REACQUIRE_MDEG            52000L
/* 转角积分时忽略的小角速度死区，单位 0.001°/s；当前为 1.5°/s。 */
#define GYRO_TURN_RATE_DEADBAND_MDPS            1500L
/* 单次硬转允许累计的最大角度，单位 0.001°；超过 140° 后不再继续积分。 */
#define GYRO_TURN_MAX_ANGLE_MDEG                140000L

/* 连续检测到硬弯的确认周期数；3 × 5 ms = 15 ms，防止单帧误触发。 */
#define HARD_TURN_CONFIRM_TICKS                 3U
/* 完成一次硬弯后，需稳定直行的重新武装时间；150 × 5 ms = 750 ms。 */
#define HARD_TURN_REARM_STRAIGHT_TICKS          150U
/* 重新武装硬弯检测时允许的最大中心误差。 */
#define HARD_TURN_REARM_MAX_ERROR               1000L
/* 进入硬弯后先向前推进的周期数；24 × 5 ms = 120 ms。 */
#define HARD_TURN_FORWARD_TICKS                 24U
/* 硬弯入口向前推进速度，Q8；当前为 2.5。 */
#define HARD_TURN_FORWARD_Q8                    (5L * SPEED_Q_ONE / 2L)
/* 硬转阶段内轮目标速度，Q8；0 表示内轮制动/停止。 */
#define HARD_TURN_INNER_BRAKE_Q8                0L
/* 硬转阶段外轮目标速度，Q8；当前为 4.0。 */
#define HARD_TURN_OUTER_DRIVE_Q8                (4L * SPEED_Q_ONE)
/* 单次硬弯总超时周期；(24+400) × 5 ms = 2.12 s，超时进入故障。 */
#define HARD_TURN_TIMEOUT_TICKS                 (HARD_TURN_FORWARD_TICKS + 400U)
/* 硬弯结束时允许重新捕获中心线的最大误差。 */
#define HARD_TURN_REACQUIRE_MAX_ERROR           1500L
/* 硬弯结束时允许同时压到黑线的最大通道数，避免把路口当中心线。 */
#define HARD_TURN_REACQUIRE_MAX_ACTIVE          4U
/* 中心线连续满足条件多少周期后结束硬转；3 × 5 ms = 15 ms。 */
#define HARD_TURN_RECOVERY_CONFIRM_TICKS        3U

/* 最后一弯后至少继续巡线的时间；60 × 5 ms = 300 ms，防止过早停车。 */
#define FINAL_LAP_ALIGN_MIN_TICKS               60U
/* 最后一弯后中心稳定确认时间；20 × 5 ms = 100 ms。 */
#define FINAL_LAP_ALIGN_CONFIRM_TICKS           20U
/* 最终停车中心确认允许的最大巡线误差。 */
#define FINAL_LAP_ALIGN_MAX_ERROR               1000L

/* ======================== 丢线保持与搜索 ======================== */
/* 丢线后保持上次方向的周期数；8 × 5 ms = 40 ms，吸收瞬时异常。 */
#define LOST_LINE_HOLD_TICKS                    8U
/* 丢线保持阶段速度比例的分子；与下面分母组成 3/4。 */
#define LOST_LINE_HOLD_NUMERATOR                3L
/* 丢线保持阶段速度比例的分母；上次左右目标速度均乘以 3/4。 */
#define LOST_LINE_HOLD_DENOMINATOR              4L
/* 丢线弧线搜索阶段的结束周期；20 × 5 ms = 100 ms，之后原地搜索。 */
#define LOST_LINE_GRACE_TICKS                   20U
/* 连续丢线故障超时；300 × 5 ms = 1.5 s，超过后停车并锁存故障。 */
#define LOST_LINE_STOP_TICKS                    300U
/* 弧线找线时内轮目标速度，Q8；当前为 0.75。 */
#define LOST_LINE_ARC_INNER_Q8                  (3L * SPEED_Q_ONE / 4L)
/* 弧线找线时外轮目标速度，Q8；当前为 1.5。 */
#define LOST_LINE_ARC_OUTER_Q8                  (3L * SPEED_Q_ONE / 2L)
/* 原地旋转找线时两轮速度绝对值，Q8；当前为 0.75。 */
#define LOST_LINE_PIVOT_Q8                      (3L * SPEED_Q_ONE / 4L)
/* 逆时针赛道的搜索偏置门限；上次误差不大于 2000 时优先向左找线。 */
#define LOST_LINE_RIGHT_BIAS_ERROR              2000L
/* 重新见线后连续确认周期；2 × 5 ms = 10 ms，满足后恢复正常巡线。 */
#define LOST_LINE_RECOVERY_CONFIRM_TICKS        2U

/* ======================== 左右轮速度 PI ======================== */
/* 左轮速度环比例增益；输入为 Q8 计数/周期，输出为 PWM 计数。 */
#define LEFT_SPEED_KP                           180L
/* 左轮速度环积分增益；调大消除稳态误差更快，过大会积分振荡。 */
#define LEFT_SPEED_KI                           12L
/* 右轮速度环比例增益。 */
#define RIGHT_SPEED_KP                          180L
/* 右轮速度环积分增益。 */
#define RIGHT_SPEED_KI                          12L
/* 速度 PI 的统一缩放除数；当前为 256。 */
#define SPEED_PI_SCALE                          256L
/* 速度 PI 积分项绝对值上限，防止积分饱和；由 PWM 上限自动计算。 */
#define SPEED_PI_INTEGRAL_LIMIT                 (MOTOR_PWM_MAX_TICKS * SPEED_PI_SCALE)
/* 左轮正转 PWM 前馈补偿；用于克服静摩擦，0 表示关闭。 */
#define LEFT_PWM_FEEDFORWARD                    0L
/* 右轮正转 PWM 前馈补偿；用于补偿左右电机差异，0 表示关闭。 */
#define RIGHT_PWM_FEEDFORWARD                   0L
/* 电机反转时额外增加的 PWM 前馈补偿，0 表示关闭。 */
#define MOTOR_REVERSE_PWM_FEEDFORWARD           0L

/* ======================== 编码器响应安全检查 ======================== */
/* 编码器无响应故障开关：1=启用，0=禁用；确认方向和接线后再开启。 */
#define ENABLE_ENCODER_RESPONSE_FAULT           0
/* 触发编码器响应检查的最低目标速度，Q8；当前为 1.0 计数/周期。 */
#define ENCODER_RESPONSE_TARGET_THRESHOLD_Q8    SPEED_Q_ONE
/* 达到目标但编码器无响应的允许时间；100 × 5 ms = 500 ms。 */
#define ENCODER_NO_RESPONSE_TICKS               100U

/* ======================== 功能编译开关 ======================== */
/* 速度闭环总开关：1=编译启用，0=关闭。 */
#define ENABLE_SPEED_CLOSED_LOOP                1
/* 灰度数字掩码多数表决滤波开关：1=启用，0=直接使用本帧掩码。 */
#define ENABLE_LINE_FILTER                      1
/* ICM42688 驱动开关：1=启用，0=不初始化和读取陀螺仪。 */
#define ENABLE_ICM42688                         1
/* SSD1306 OLED 显示开关：1=启用，0=关闭。 */
#define ENABLE_OLED_SSD1306                     1
/* 直角弯提示输出开关：1=启用，0=关闭提示引脚。 */
#define ENABLE_CORNER_ALERT                     1
/* UART 命令行与调试输出开关：1=启用，0=关闭。 */
#define ENABLE_UART_CONSOLE                     1
/* 上电自动启动开关：1=自动巡线，0=等待启动命令。 */
#define AUTO_START_ENABLE                       0

/* ======================== UART 缓冲区 ======================== */
/* UART 接收环形缓冲区容量，单位字节。 */
#define UART_RX_BUFFER_SIZE                     128U
/* UART 发送环形缓冲区容量，单位字节；应能容纳一次完整诊断输出。 */
#define UART_TX_BUFFER_SIZE                     1024U
/* 单条 UART 命令的最大缓冲长度，单位字节。 */
#define UART_COMMAND_BUFFER_SIZE                80U

#endif
