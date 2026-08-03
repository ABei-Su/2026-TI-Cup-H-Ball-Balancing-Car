#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#define CONTROL_PERIOD_US                       5000U
#define CONTROL_FREQUENCY_HZ                    200U
#define MOTOR_PWM_PERIOD_TICKS                  3200U
#define MOTOR_PWM_MAX_TICKS                     (MOTOR_PWM_PERIOD_TICKS - 1U)
#define MOTOR_OPEN_LOOP_LIMIT_TICKS             1000U

/* Confirmed by the MG513X bench V3 test. */
#define LEFT_MOTOR_REVERSED                     0
#define RIGHT_MOTOR_REVERSED                    0
#define LEFT_ENCODER_REVERSED                   1
#define RIGHT_ENCODER_REVERSED                  0

/* WHEELTEC MG513X: 13 Hall lines x 28 gearbox x both A/B rising edges. */
#define FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV  728U
#define FOLLOWER_WHEEL_DIAMETER_MM              65U
#define FOLLOWER_TRACK_WIDTH_MM                 161L

#define ENCODER_FILTER_WINDOW_TICKS             4U
#define SPEED_Q_SHIFT                           8U
#define SPEED_Q_ONE                             (1L << SPEED_Q_SHIFT)
#define FOLLOWER_TARGET_MAX_Q8                  (40L * SPEED_Q_ONE)

/* Inner speed PI: keep the two unlike motors at their requested wheel speeds. */
#define LEFT_SPEED_KP                           48L
#define LEFT_SPEED_KI                           1L
#define RIGHT_SPEED_KP                          48L
#define RIGHT_SPEED_KI                          1L
#define SPEED_PI_SCALE                          256L
#define SPEED_PI_CORRECTION_LIMIT_TICKS         650L
#define SPEED_PI_INTEGRAL_LIMIT                 (600L * SPEED_PI_SCALE)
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
#define DIRECTION_CHECK_WINDOW_TICKS            120U
#define DIRECTION_MISMATCH_LIMIT_TICKS          12U
#define DIRECTION_TARGET_THRESHOLD_Q8           (2L * SPEED_Q_ONE)
#define DIRECTION_MEASURED_THRESHOLD_Q8         (SPEED_Q_ONE / 2L)

/*
 * GanV MCU 8-way digital sensor.
 * Official logic: black=LOW, white=HIGH. The board MUST boot with its
 * OPEN-DRAIN jumper fitted; MSPM0 internal pull-ups then hold HIGH at 3.3 V.
 * Code assumes S1 is vehicle-left and S8 vehicle-right.
 */
#define LINE_SENSOR_REVERSE_ORDER               0
#define LINE_SENSOR_FILTER_SAMPLES              3U
#define LINE_POSITION_MAX                       3500L
#define LINE_CENTER_MASK                        0x18U
#define LINE_LEFT_OUTER_MASK                    0x03U
#define LINE_RIGHT_OUTER_MASK                   0xC0U
#define LINE_JUNCTION_MIN_CHANNELS              6U

/* Outer line loop. Error unit is 1/1000 sensor pitch (S1=-3500...S8=+3500). */
#define LINE_CRUISE_SPEED_MM_S                  240L
#define LINE_MIN_TRACK_SPEED_MM_S               105L
#define LINE_MAX_STEER_MRAD_S                   1750L
#define LINE_ERROR_FILTER_DIVISOR               2L
#define LINE_KP_NUM                             9L
#define LINE_KP_DEN                             20L
#define LINE_KD_NUM                             2L
#define LINE_KD_DEN                             1L
#define LINE_SPEED_REDUCTION_MAX_MM_S           115L
#define LINE_STEER_SPEED_REDUCTION_MAX_MM_S     25L

/* Sharp 90-degree corner state machine for the 1 m x 1 m square track. */
#define CORNER_DETECT_ERROR                     1400L
#define CORNER_DETECT_MIN_CHANNELS                 4U
#define CORNER_DETECT_TICKS                        2U
/*
 * The GanV sensor is far ahead of the axle on this long chassis. After a
 * corner is detected, lock its direction and drive straight for about
 * 589 mm before starting the yaw-controlled turn:
 * 2100 / 728 revolution * pi * 65 mm = about 589 mm.
 *
 * The time limit is deliberately independent of encoder distance.  If a
 * wheel slows or stalls after leaving the line, the car must still begin
 * its turn instead of driving straight until it hits the boundary.
 */
#define CORNER_APPROACH_ENCODER_COUNTS          2100U
#define CORNER_APPROACH_TIMEOUT_TICKS            650U
#define CORNER_APPROACH_SPEED_MM_S               200L
/*
 * Chassis calibration from the 2026-07-28 road test: a JY61P delta of about
 * 1650 mrad produced only about 70 degrees of physical body rotation.  A
 * 2020 mrad control target plus braking inertia gives about 90 degrees on
 * this MG513X chassis.  This is intentionally not the ideal 1571 mrad.
 */
#define CORNER_TARGET_YAW_MRAD                  2020L
#define CORNER_EXIT_CONFIRM_TICKS                 6U
#define CORNER_FORCE_EXIT_YAW_MRAD              2200L
#define CORNER_SPEED_MM_S                         0L
#define CORNER_MIN_RATE_MRAD_S                  360L
#define CORNER_MAX_RATE_MRAD_S                  1500L
#define CORNER_RATE_KP_NUM                      2L
#define CORNER_RATE_KP_DEN                      1L
#define CORNER_TIMEOUT_TICKS                   1600U
#define CORNER_SETTLE_TICKS                      30U
#define CORNER_COOLDOWN_TICKS                   100U

/* A short gap is bridged; a long loss stops the car instead of running away. */
#define LINE_LOST_GRACE_TICKS                   14U
#define LINE_LOST_STOP_TICKS                    220U
#define LINE_SEARCH_SPEED_MM_S                  55L
#define LINE_SEARCH_RATE_MRAD_S                 900L

#define START_BUTTON_DEBOUNCE_TICKS             8U

/* JY61P software I2C on PA0/PA1, with MSPM0 internal pull-ups. */
#define JY61P_I2C_ADDRESS                       0x50U
#define JY61P_I2C_READ_PERIOD_TICKS             2U
#define JY61P_I2C_RECOVERY_THRESHOLD            3U
#define JY61P_I2C_HALF_CYCLES                    160U
#define JY61P_I2C_STRETCH_TIMEOUT_LOOPS          10000U
#define JY61P_TIMEOUT_TICKS                     30U
#define JY61P_RATE_FILTER_TICKS                 4U
#define JY61P_RATE_READY_SAMPLES                8U
#define JY61P_GYRO_Z_REVERSED                   0
#define JY61P_AUTO_SIGN_ENABLED                 0
#define JY61P_SIGN_RATE_THRESHOLD_MRAD_S        300L
#define JY61P_SIGN_COMMAND_THRESHOLD_MRAD_S     500L
#define JY61P_SIGN_LOCK_SCORE                   8L

/* IMU is the inner yaw loop; the grayscale PD loop supplies desired yaw rate. */
#define YAW_RATE_KP_Q10                         384L
#define YAW_HEADING_KP_Q10                     1024L
#define YAW_HEADING_ERROR_LIMIT_MRAD            350L
#define YAW_CORRECTION_MAX_MM_S                 55L
#define YAW_CORRECTION_FILTER_TICKS             4U

/* Text telemetry on UART0 PA10/PA11, 115200 8N1, five lines per second. */
#define LINE_TELEMETRY_PERIOD_TICKS             40U
#define LINE_TELEMETRY_ENABLE                   1

#endif
