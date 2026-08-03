#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Set to 1 only for PC-recorded trajectory replay builds. */
#ifndef FOLLOWER_OFFLINE_REPLAY_MODE
#define FOLLOWER_OFFLINE_REPLAY_MODE             0
#endif

#define CONTROL_PERIOD_US                       5000U
#define CONTROL_FREQUENCY_HZ                    200U
#define MOTOR_PWM_PERIOD_TICKS                  3200U
#define MOTOR_PWM_MAX_TICKS                     (MOTOR_PWM_PERIOD_TICKS - 1U)
#define MOTOR_OPEN_LOOP_LIMIT_TICKS             1000U

/* Change these four signs only after the suspended-wheel test. */
#define LEFT_MOTOR_REVERSED                     0
#define RIGHT_MOTOR_REVERSED                    0
#define LEFT_ENCODER_REVERSED                   1
#define RIGHT_ENCODER_REVERSED                  0

/* WHEELTEC MG513X: 13 Hall lines x 28 gearbox x x2 edge count. */
#define FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV  728U
#define FOLLOWER_WHEEL_DIAMETER_MM              65U
/* WHEELTEC C07A differential chassis tyre-centre spacing. */
#define FOLLOWER_TRACK_WIDTH_MM                 161L

#define ENCODER_FILTER_WINDOW_TICKS             4U
#define SPEED_Q_SHIFT                           8U
#define SPEED_Q_ONE                             (1L << SPEED_Q_SHIFT)

#define LEFT_SPEED_KP                           48L
#define LEFT_SPEED_KI                           1L
#define RIGHT_SPEED_KP                          48L
#define RIGHT_SPEED_KI                          1L
#define SPEED_PI_SCALE                          256L
#define SPEED_PI_CORRECTION_LIMIT_TICKS         650L
#define SPEED_PI_INTEGRAL_LIMIT                 (600L * SPEED_PI_SCALE)
/* Calibrated from the 2026-07-28 suspended-wheel PWM=400 test. */
#define LEFT_PWM_STATIC_FEEDFORWARD             220L
#define RIGHT_PWM_STATIC_FEEDFORWARD            220L
#define LEFT_PWM_PER_COUNT                      110L
#define RIGHT_PWM_PER_COUNT                     106L
#define MOTOR_REVERSE_PWM_FEEDFORWARD           0L
#define TARGET_ACCEL_STEP_Q8                    (SPEED_Q_ONE / 8L)
#define TARGET_BRAKE_STEP_Q8                    (SPEED_Q_ONE / 4L)
#define MOTOR_PWM_SLEW_STEP_TICKS               24L
#define MOTOR_PWM_BRAKE_SLEW_STEP_TICKS         48L
#define ENABLE_SPEED_CLOSED_LOOP                1
/* Limit the first second so an incorrect motor/encoder sign cannot run away. */
#define MOTOR_STARTUP_LIMIT_TICKS               200U
#define MOTOR_STARTUP_PWM_LIMIT_TICKS           500L
#define DIRECTION_CHECK_WINDOW_TICKS            120U
#define DIRECTION_MISMATCH_LIMIT_TICKS          12U
#define DIRECTION_TARGET_THRESHOLD_Q8           (2L * SPEED_Q_ONE)
#define DIRECTION_MEASURED_THRESHOLD_Q8         (SPEED_Q_ONE / 2L)

/* JY61P software I2C on PA0/PA1 with MCU internal pull-ups. */
#define JY61P_I2C_ADDRESS                       0x50U
#define JY61P_I2C_READ_PERIOD_TICKS             2U
#define JY61P_I2C_RECOVERY_THRESHOLD            3U
#define JY61P_I2C_HALF_CYCLES                    160U
#define JY61P_I2C_STRETCH_TIMEOUT_LOOPS          10000U
#define JY61P_TIMEOUT_TICKS                     30U
#define JY61P_RATE_FILTER_TICKS                 4U
#define JY61P_RATE_READY_SAMPLES                8U
/* Bench V6 proved that a commanded left turn makes JY61P yaw increase. */
#define JY61P_GYRO_Z_REVERSED                   0
/* Lock the proven sign at boot so heading hold also works on the first straight. */
#define JY61P_AUTO_SIGN_ENABLED                 0
#define JY61P_SIGN_RATE_THRESHOLD_MRAD_S        300L
#define JY61P_SIGN_COMMAND_THRESHOLD_MRAD_S     500L
#define JY61P_SIGN_LOCK_SCORE                   8L

/*
 * MG513X follower yaw correction. The commanded curvature already creates
 * the basic wheel-speed difference, so the IMU loop only damps residual
 * error. Stronger gains amplify the leader's small left/right hunting.
 */
#define YAW_RATE_KP_Q10                         512L
#define YAW_HEADING_KP_Q10                     1536L
#define YAW_HEADING_ERROR_LIMIT_MRAD            400L
#define YAW_CORRECTION_MAX_MM_S                 60L
#define YAW_CORRECTION_FILTER_TICKS             4U

#define UART_RX_BUFFER_SIZE                     128U
#define UART_TX_BUFFER_SIZE                     512U
#define UART_COMMAND_BUFFER_SIZE                80U
/*
 * The telemetry shares the same half-duplex wireless channel as the 100 Hz
 * leader trajectory. One status line per second is enough for diagnosis and
 * leaves almost all airtime to the control frames.
 */
#define FOLLOWER_TELEMETRY_PERIOD_TICKS         200U
#if (FOLLOWER_OFFLINE_REPLAY_MODE != 0)
#define FOLLOWER_TELEMETRY_ENABLE               1
#else
#define FOLLOWER_TELEMETRY_ENABLE               0
#endif

#define CAR_LINK_FRAME_SIZE                     14U
#define CAR_LINK_RX_BUFFER_SIZE                 128U
#define CAR_LINK_QUEUE_CAPACITY                 256U
#define CAR_LINK_FRAME_PERIOD_CONTROL_TICKS     2U
#define CAR_LINK_MAX_RECOVERABLE_GAP_FRAMES     20U
#define CAR_LINK_PLAYBACK_HOLD_FRAMES           5U
/* Suppress leader steering chatter before converting it to MG513X wheel speeds. */
#define CAR_LINK_LINEAR_FILTER_DIVISOR          3L
#define CAR_LINK_LINEAR_MAX_STEP_MM_S           100L
#define CAR_LINK_ANGULAR_DEADBAND_MRAD_S        220L
#define CAR_LINK_ANGULAR_FILTER_DIVISOR         4L
#define CAR_LINK_ANGULAR_MAX_STEP_MRAD_S        450L
/*
 * Replay the leader's measured linear speed 1:1.  The earlier 1000/600
 * correction was wrong: with a 1.50 s history buffer at about 260 mm/s,
 * the follower is expected to have travelled about 0.40 m less at the same
 * wall-clock instant.  Multiplying its speed by 5/3 makes it catch the
 * leader and shifts the physical corner.
 *
 * Keep the measured 90/75 angular correction for the MG513X chassis.
 */
#if (FOLLOWER_OFFLINE_REPLAY_MODE != 0)
/* PC replay applies all experimental scale factors before transmission. */
#define FOLLOWER_REPLAY_LINEAR_SCALE_NUM         1L
#define FOLLOWER_REPLAY_LINEAR_SCALE_DEN         1L
#define FOLLOWER_REPLAY_ANGULAR_SCALE_NUM        1L
#define FOLLOWER_REPLAY_ANGULAR_SCALE_DEN        1L
#define FOLLOWER_PREFILL_STRAIGHT_ENABLE         0
#else
#define FOLLOWER_REPLAY_LINEAR_SCALE_NUM         1L
#define FOLLOWER_REPLAY_LINEAR_SCALE_DEN         1L
#define FOLLOWER_REPLAY_ANGULAR_SCALE_NUM        6L
#define FOLLOWER_REPLAY_ANGULAR_SCALE_DEN        5L
#define FOLLOWER_PREFILL_STRAIGHT_ENABLE         1
#endif
#define FOLLOWER_REPLAY_LINEAR_LIMIT_MM_S       800L
#define FOLLOWER_REPLAY_ANGULAR_LIMIT_MRAD_S   7000L
/*
 * Compact 1 m x 1 m course: replay steering 120 frames (1.20 s) late.
 * The follower now drives straight while this history is being collected,
 * so it does not lose the first 0.3--0.4 m.  At the leader's normal
 * 300--320 mm/s this represents about 360--384 mm between vehicle centres;
 * with a 320 mm follower this means only a small bumper-to-bumper gap.
 * Emergency stop is still immediate and bypasses this queue.
 */
#if (FOLLOWER_OFFLINE_REPLAY_MODE != 0)
#define CAR_LINK_DEFAULT_DELAY_FRAMES             0U
#else
#define CAR_LINK_DEFAULT_DELAY_FRAMES           120U
#endif
#define CAR_LINK_MIN_DELAY_FRAMES               5U
#define CAR_LINK_MAX_DELAY_FRAMES               230U
#define CAR_LINK_TIMEOUT_TICKS                  40U
#define CAR_LINK_MAX_LINEAR_MM_S                900
#define CAR_LINK_MAX_ANGULAR_MRAD_S             7000
#define FOLLOWER_TARGET_MAX_Q8                  (40L * SPEED_Q_ONE)

#if (CAR_LINK_DEFAULT_DELAY_FRAMES >= CAR_LINK_QUEUE_CAPACITY)
#error CAR_LINK_DEFAULT_DELAY_FRAMES_must_be_less_than_queue_capacity
#endif

#endif
