#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Fixed 200 Hz control loop. */
#define CONTROL_PERIOD_US                       5000U
#define CONTROL_FREQUENCY_HZ                    200U
#define DEBUG_OUTPUT_PERIOD_MS                  100U
#define DEBUG_OUTPUT_PERIOD_TICKS               (DEBUG_OUTPUT_PERIOD_MS * 1000U / CONTROL_PERIOD_US)

/* TIMA1 PWM, shared period on PB2/CC0 and PB3/CC1. */
#define MOTOR_PWM_PERIOD_TICKS                  3200U
#define MOTOR_PWM_MAX_TICKS                     (MOTOR_PWM_PERIOD_TICKS - 1U)
#define MOTOR_PWM_MIN_EFFECTIVE_TICKS           0U
#define MOTOR_OPEN_LOOP_LIMIT_TICKS             1200U

/* A positive signed command always means logical forward at upper layers. */
#define LEFT_MOTOR_REVERSED                     1
#define RIGHT_MOTOR_REVERSED                    1

/* Confirm these two signs with the wheels suspended. */
#define LEFT_ENCODER_REVERSED                   0
#define RIGHT_ENCODER_REVERSED                  1

#define ENCODER_LINES                           13U
#define MOTOR_GEAR_RATIO                        22.569f
#define ENCODER_DECODE_MULTIPLIER               2U
#define ENCODER_COUNTS_PER_OUTPUT_REV_X2        586.794f
#define ENCODER_FILTER_WINDOW_TICKS             4U
#define SPEED_Q_SHIFT                           8U
#define SPEED_Q_ONE                             (1L << SPEED_Q_SHIFT)

/* GanV no-MCU analog sensor: 74HC4051 + one 12-bit ADC input. */
#define LINE_SENSOR_S1_IS_RIGHT                 0
#define LINE_SENSOR_FILTER_FRAMES               3U
#define LINE_INTERSECTION_MIN_ACTIVE            6U
#define GRAY_ADC_SAMPLES_PER_CHANNEL            8U
#define GRAY_ADC_TIMEOUT_LOOPS                   50000U
#define GRAY_MUX_SETTLE_CYCLES                  64U
#define GRAY_CALIBRATION_CAPTURE_FRAMES         32U
#define GRAY_CALIBRATION_MIN_SPAN               100U
#define GRAY_NORMALIZED_MAX                     4095U
#define GRAY_CENTROID_MIN_TOTAL_DARKNESS         256U
#define GRAY_CENTROID_DARKNESS_FLOOR              96U
#define GRAY_CENTROID_FILTER_SHIFT                  2U
#define GRAY_CENTROID_FAST_ERROR                   900L

/* Generic track: both left and right corners are enabled. */
#define TRACK_AUTO_LAP_FROM_CORNERS              0
#define TRACK_DEFAULT_LAPS                      1U
#define TRACK_MAX_LAPS                          5U
/* Legacy square-track option, used only when TRACK_AUTO_LAP_FROM_CORNERS=1. */
#define TRACK_CORNERS_PER_LAP                   4U

/*
 * Lean lateral controller. A two-state alpha-beta observer is the only
 * continuous line filter used by the controller. Gain scheduling keeps the
 * straight quiet while preserving authority on curves.
 */
#define LINE_OBSERVER_POSITION_LIMIT          3500L
#define LINE_OBSERVER_RATE_LIMIT              1200L
#define LINE_OBSERVER_FAST_RESIDUAL             900L
#define LINE_OBSERVER_SLOW_ALPHA_NUM               1L
#define LINE_OBSERVER_SLOW_ALPHA_DEN               2L
#define LINE_OBSERVER_SLOW_BETA_NUM                1L
#define LINE_OBSERVER_SLOW_BETA_DEN               16L
#define LINE_OBSERVER_FAST_ALPHA_NUM               3L
#define LINE_OBSERVER_FAST_ALPHA_DEN               4L
#define LINE_OBSERVER_FAST_BETA_NUM                1L
#define LINE_OBSERVER_FAST_BETA_DEN                4L
#define LINE_OBSERVER_RATE_DAMP_NUM                 3L
#define LINE_OBSERVER_RATE_DAMP_DEN                 4L

#define LINE_KP_STRAIGHT                      12L
#define LINE_KD_STRAIGHT                      20L
#define LINE_KP_NORMAL                        14L
#define LINE_KD_NORMAL                        16L
#define LINE_KP_CURVE                         20L
#define LINE_KD_CURVE                         12L
#define LINE_KI                                  1L
#define LINE_OUTPUT_DIVISOR                     100L
#define LINE_INTEGRAL_ACTIVE_ERROR              2600L
#define LINE_INTEGRAL_LIMIT                    12000L
#define LINE_INTEGRAL_REVERSAL_ERROR             300L
#define LINE_INTEGRAL_REVERSAL_RETAIN_NUM           1L
#define LINE_INTEGRAL_REVERSAL_RETAIN_DEN           4L
#define LINE_SPEED_LEVEL_DEFAULT                4U
#define LINE_SPEED_LEVEL_MIN                    2U
#define LINE_SPEED_LEVEL_MAX                    5U
#define LINE_SPEED_LEVEL_4_FINE_BOOST_Q8         (SPEED_Q_ONE / 2L)
#define LINE_BASE_TARGET_Q8                     (((int32_t)LINE_SPEED_LEVEL_DEFAULT * SPEED_Q_ONE) + LINE_SPEED_LEVEL_4_FINE_BOOST_Q8)
#define LINE_MIN_TARGET_Q8                      (3L * SPEED_Q_ONE / 2L)
#define LINE_NORMAL_INNER_MIN_Q8                (SPEED_Q_ONE / 2L)
#define LINE_MAX_CORRECTION_Q8                  (2L * SPEED_Q_ONE)
#define LINE_ERROR_DEADBAND                     500L
#define LINE_ERROR_OFFSET                       LINE_ERROR_DEADBAND
#define LINE_DERIVATIVE_LIMIT                   1200L
#define LINE_GAIN_STRAIGHT_CURVATURE            900L
#define LINE_GAIN_CURVE_CURVATURE              2600L
#define LINE_CORRECTION_SLEW_STRAIGHT_Q8          40L
#define LINE_CORRECTION_SLEW_CURVE_Q8             96L
#define LINE_SPEED_CURVATURE_D_WEIGHT              3L
#define LINE_SPEED_CURVATURE_FULL_SCALE         4200L
#define INTERSECTION_TARGET_Q8                  (2L * SPEED_Q_ONE)

/* ICM42688 yaw-rate damping; AD0 low/high selects 0x68/0x69. */
#define ICM42688_I2C_ADDRESS_LOW               0x68U
#define ICM42688_I2C_ADDRESS_HIGH              0x69U
#define GYRO_SAMPLE_PERIOD_TICKS                2U
#define GYRO_STALE_TIMEOUT_TICKS                10U
#define GYRO_DAMPING_DIVISOR_DEFAULT            1000L
#define GYRO_DAMPING_DIVISOR_MIN                50L
#define GYRO_DAMPING_DIVISOR_MAX                2000L
#define GYRO_MAX_CORRECTION_Q8                  (SPEED_Q_ONE / 2L)
#define GYRO_FEEDBACK_DEFAULT_ENABLE            0
#define GYRO_STRAIGHT_MAX_LINE_ERROR             700L
#define GYRO_STRAIGHT_MAX_LINE_RATE              180L
/* Scalar rate Kalman filter; covariance values use an arbitrary fixed scale. */
#define GYRO_KALMAN_PROCESS_NOISE              250000UL
#define GYRO_KALMAN_MANEUVER_NOISE            2000000UL
#define GYRO_KALMAN_MEASUREMENT_NOISE         1000000UL
#define GYRO_KALMAN_MANEUVER_THRESHOLD_MDPS     20000L
#define GYRO_KALMAN_COVARIANCE_MAX            8000000UL

/* Hybrid 90-degree corner control: encoders are primary, gyro is optional. */
#define GYRO_TURN_ENABLE                        1
#define GYRO_TURN_TARGET_MDEG                   85000L
#define GYRO_TURN_MIN_REACQUIRE_MDEG            52000L
#define GYRO_TURN_RATE_DEADBAND_MDPS            1500L
#define GYRO_TURN_MAX_ANGLE_MDEG                140000L
/* Hard-turn/lost-line state machine; encoder distances are x2 output counts. */
#define HARD_TURN_CONFIRM_TICKS                 3U
#define HARD_TURN_MIN_ABS_ERROR                 1300L
/*
 * A normal continuous curve may keep two outer sensors active for hundreds
 * of milliseconds. That pattern alone is not a 90-degree corner. Commit
 * to the hard-turn state only when the observed line is moving rapidly
 * toward the edge, or when the black region is at least three sensors wide.
 */
#define HARD_TURN_MIN_APPROACH_RATE               40L
#define HARD_TURN_BROAD_MIN_ACTIVE                 3U
#define HARD_TURN_REARM_STRAIGHT_TICKS          80U
#define HARD_TURN_REARM_MAX_ERROR               1000L
#define HARD_TURN_ENTRY_ENCODER_COUNTS          50U
#define HARD_TURN_ENTRY_TIMEOUT_TICKS           60U
#define HARD_TURN_FORWARD_Q8                    (5L * SPEED_Q_ONE / 2L)
/*
 * Advance by wheel distance rather than time. Added payload therefore changes
 * neither corner entry distance nor the minimum turn angle.
 */
#define HARD_TURN_INNER_BRAKE_Q8                0L
#define HARD_TURN_OUTER_DRIVE_Q8                (4L * SPEED_Q_ONE)
#define HARD_TURN_MIN_OUTER_ENCODER_COUNTS      300U
#define HARD_TURN_MAX_OUTER_ENCODER_COUNTS      1000U
#define HARD_TURN_TIMEOUT_TICKS                 500U
#define HARD_TURN_REACQUIRE_MAX_ERROR           1500L
#define HARD_TURN_REACQUIRE_MAX_ACTIVE          4U
#define HARD_TURN_RECOVERY_CONFIRM_TICKS        3U
/*
 * The finish line is the exit of the fourth corner.  The center sensors see
 * the new edge before the chassis has completed the full 90-degree turn, so
 * the final lap must keep following the line briefly before stopping.
 */
#define FINAL_LAP_ALIGN_MIN_TICKS               60U
#define FINAL_LAP_ALIGN_CONFIRM_TICKS           20U
#define FINAL_LAP_ALIGN_MAX_ERROR               1000L
#define LOST_LINE_HOLD_TICKS                    8U
#define LOST_LINE_HOLD_NUMERATOR                3L
#define LOST_LINE_HOLD_DENOMINATOR              4L
#define LOST_LINE_GRACE_TICKS                   20U
#define LOST_LINE_STOP_TICKS                    300U
#define LOST_LINE_ARC_INNER_Q8                  (3L * SPEED_Q_ONE / 4L)
#define LOST_LINE_ARC_OUTER_Q8                  (3L * SPEED_Q_ONE / 2L)
#define LOST_LINE_PIVOT_Q8                      (3L * SPEED_Q_ONE / 4L)
#define LOST_LINE_RIGHT_BIAS_ERROR              2000L
#define LOST_LINE_RECOVERY_CONFIRM_TICKS        2U

/* Independent positional PI values. Q8 counts/tick in, PWM ticks out. */
#define LEFT_SPEED_KP                           180L
#define LEFT_SPEED_KI                           12L
#define RIGHT_SPEED_KP                          180L
#define RIGHT_SPEED_KI                          12L
#define SPEED_PI_SCALE                          256L
#define SPEED_PI_INTEGRAL_LIMIT                 (MOTOR_PWM_MAX_TICKS * SPEED_PI_SCALE)
#define LEFT_PWM_FEEDFORWARD                    0L
#define RIGHT_PWM_FEEDFORWARD                   0L
#define MOTOR_REVERSE_PWM_FEEDFORWARD           0L

/* Encoder-response safety; disabled until encoder signs are verified. */
#define ENABLE_ENCODER_RESPONSE_FAULT           0
#define ENCODER_RESPONSE_TARGET_THRESHOLD_Q8    SPEED_Q_ONE
#define ENCODER_NO_RESPONSE_TICKS               100U

#define ENABLE_SPEED_CLOSED_LOOP                1
#define ENABLE_LINE_FILTER                      1
#define ENABLE_ICM42688                         1
#define ENABLE_OLED_SSD1306                     1
#define ENABLE_CORNER_ALERT                     1
#define ENABLE_UART_CONSOLE                     1
#define AUTO_START_ENABLE                       0

#define UART_RX_BUFFER_SIZE                     128U
#define UART_TX_BUFFER_SIZE                     1024U
#define UART_COMMAND_BUFFER_SIZE                80U

#endif
