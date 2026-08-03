#ifndef DIAGNOSTICS_ROBOT_LOG_H
#define DIAGNOSTICS_ROBOT_LOG_H

#include <stdint.h>

typedef enum {
    ROBOT_COMMAND_UNKNOWN = 0,
    ROBOT_COMMAND_PING,
    ROBOT_COMMAND_STATUS,
    ROBOT_COMMAND_LINE,
    ROBOT_COMMAND_RUN,
    ROBOT_COMMAND_STOP,
    ROBOT_COMMAND_MOTOR_LEFT,
    ROBOT_COMMAND_MOTOR_RIGHT,
    ROBOT_COMMAND_MOTOR_BOTH,
    ROBOT_COMMAND_MOTOR_STOP
} robot_command_t;

typedef enum {
    ROBOT_MOTOR_TEST_NONE = 0,
    ROBOT_MOTOR_TEST_LEFT = 1,
    ROBOT_MOTOR_TEST_RIGHT = 2,
    ROBOT_MOTOR_TEST_BOTH = 3
} robot_motor_test_mode_t;

typedef enum {
    ROBOT_COMMAND_REJECT_DIAGNOSTIC_ACTIVE = 0,
    ROBOT_COMMAND_REJECT_SENSOR_WARMUP,
    ROBOT_COMMAND_REJECT_NO_STABLE_LINE,
    ROBOT_COMMAND_REJECT_POWER_RECOVERY
} robot_command_reject_reason_t;

typedef enum {
    ROBOT_COMMAND_ARGUMENT_TOO_LONG = 0
} robot_command_argument_error_t;

typedef enum {
    ROBOT_MOTOR_TEST_STOP_USER_COMMAND = 0,
    ROBOT_MOTOR_TEST_STOP_TIMEOUT,
    ROBOT_MOTOR_TEST_STOP_STOP_COMMAND,
    ROBOT_MOTOR_TEST_STOP_MODE_CHANGE
} robot_motor_test_stop_reason_t;

void robot_log_command_received(robot_command_t command);
void robot_log_command_rejected(robot_command_t command,
                                robot_command_reject_reason_t reason);
void robot_log_invalid_command(const char *command, uint16_t length);
void robot_log_command_argument_error(
    robot_command_t command,
    robot_command_argument_error_t error);

void robot_log_motor_test_started(robot_motor_test_mode_t mode,
                                  int16_t left_pwm,
                                  int16_t right_pwm);
void robot_log_motor_test_stopped(
    robot_motor_test_mode_t previous_mode,
    robot_motor_test_stop_reason_t reason);

void robot_log_diagnostic_interlock_enabled(void);
void robot_log_diagnostic_interlock_disabled(void);

void robot_log_brownout_reset_detected(uint32_t reset_cause);
void robot_log_power_recovery_started(uint32_t duration_ms);
void robot_log_power_recovery_rejected(robot_command_t command,
                                       uint32_t wait_ms);
void robot_log_power_recovery_complete(void);
void robot_log_power_safe_boot(const char *reset_reason,
                               uint32_t reset_cause,
                               uint8_t recovery_active,
                               uint32_t wait_ms,
                               uint8_t motor_enable,
                               int32_t left_pwm,
                               int32_t right_pwm,
                               uint8_t diagnostic_active);

#endif
