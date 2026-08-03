#include "diagnostics/robot_log.h"

#include <stddef.h>

#include "common/log.h"

#define ROBOT_LOG_COMMAND_INPUT_MAX 31U

static const char *robot_command_name(robot_command_t command)
{
    switch (command) {
    case ROBOT_COMMAND_PING:        return "PING";
    case ROBOT_COMMAND_STATUS:      return "STATUS";
    case ROBOT_COMMAND_LINE:        return "LINE";
    case ROBOT_COMMAND_RUN:         return "RUN";
    case ROBOT_COMMAND_STOP:        return "STOP";
    case ROBOT_COMMAND_MOTOR_LEFT:  return "MOTOR_LEFT";
    case ROBOT_COMMAND_MOTOR_RIGHT: return "MOTOR_RIGHT";
    case ROBOT_COMMAND_MOTOR_BOTH:  return "MOTOR_BOTH";
    case ROBOT_COMMAND_MOTOR_STOP:  return "MOTOR_STOP";
    default:                        return "UNKNOWN";
    }
}

static const char *motor_test_mode_name(robot_motor_test_mode_t mode)
{
    switch (mode) {
    case ROBOT_MOTOR_TEST_LEFT:  return "LEFT";
    case ROBOT_MOTOR_TEST_RIGHT: return "RIGHT";
    case ROBOT_MOTOR_TEST_BOTH:  return "BOTH";
    case ROBOT_MOTOR_TEST_NONE:  return "NONE";
    default:                     return "UNKNOWN";
    }
}

static const char *command_reject_reason_name(
    robot_command_reject_reason_t reason)
{
    switch (reason) {
    case ROBOT_COMMAND_REJECT_DIAGNOSTIC_ACTIVE:
        return "DIAGNOSTIC_ACTIVE";
    case ROBOT_COMMAND_REJECT_SENSOR_WARMUP:
        return "SENSOR_WARMUP";
    case ROBOT_COMMAND_REJECT_NO_STABLE_LINE:
        return "NO_STABLE_LINE";
    case ROBOT_COMMAND_REJECT_POWER_RECOVERY:
        return "POWER_RECOVERY";
    default:
        return "UNKNOWN";
    }
}

static const char *command_argument_error_name(
    robot_command_argument_error_t error)
{
    switch (error) {
    case ROBOT_COMMAND_ARGUMENT_TOO_LONG: return "TOO_LONG";
    default:                              return "UNKNOWN";
    }
}

static const char *motor_test_stop_reason_name(
    robot_motor_test_stop_reason_t reason)
{
    switch (reason) {
    case ROBOT_MOTOR_TEST_STOP_USER_COMMAND: return "USER_COMMAND";
    case ROBOT_MOTOR_TEST_STOP_TIMEOUT:      return "TIMEOUT";
    case ROBOT_MOTOR_TEST_STOP_STOP_COMMAND: return "STOP_COMMAND";
    case ROBOT_MOTOR_TEST_STOP_MODE_CHANGE:  return "MODE_CHANGE";
    default:                                 return "UNKNOWN";
    }
}

void robot_log_command_received(robot_command_t command)
{
    if ((command == ROBOT_COMMAND_PING) ||
        (command == ROBOT_COMMAND_STATUS) ||
        (command == ROBOT_COMMAND_LINE)) {
        LOG_DEBUG("CMD", "received | command=%s",
                  robot_command_name(command));
        return;
    }
    LOG_INFO("CMD", "received | command=%s",
             robot_command_name(command));
}

void robot_log_command_rejected(robot_command_t command,
                                robot_command_reject_reason_t reason)
{
    LOG_WARN("CMD", "rejected | command=%s reason=%s",
             robot_command_name(command),
             command_reject_reason_name(reason));
}

void robot_log_invalid_command(const char *command, uint16_t length)
{
    char sanitized[ROBOT_LOG_COMMAND_INPUT_MAX + 1U];
    uint16_t index;
    uint16_t safe_length = length;

    if (command == NULL) {
        return;
    }
    if (safe_length > ROBOT_LOG_COMMAND_INPUT_MAX) {
        safe_length = ROBOT_LOG_COMMAND_INPUT_MAX;
    }
    for (index = 0U; index < safe_length; index++) {
        unsigned char value = (unsigned char)command[index];
        sanitized[index] = ((value >= 0x20U) && (value <= 0x7EU)) ?
                           (char)value : '?';
    }
    sanitized[safe_length] = '\0';
    LOG_WARN("CMD", "invalid command | input=%s", sanitized);
}

void robot_log_command_argument_error(
    robot_command_t command,
    robot_command_argument_error_t error)
{
    LOG_WARN("CMD", "argument error | command=%s reason=%s",
             robot_command_name(command),
             command_argument_error_name(error));
}

void robot_log_motor_test_started(robot_motor_test_mode_t mode,
                                  int16_t left_pwm,
                                  int16_t right_pwm)
{
    LOG_INFO("DIAG",
             "motor test started | mode=%s left_pwm=%d right_pwm=%d",
             motor_test_mode_name(mode), (int)left_pwm, (int)right_pwm);
}

void robot_log_motor_test_stopped(
    robot_motor_test_mode_t previous_mode,
    robot_motor_test_stop_reason_t reason)
{
    LOG_INFO("DIAG", "motor test stopped | mode=%s reason=%s",
             motor_test_mode_name(previous_mode),
             motor_test_stop_reason_name(reason));
}

void robot_log_diagnostic_interlock_enabled(void)
{
    LOG_INFO("DIAG", "autonomous start interlock enabled");
}

void robot_log_diagnostic_interlock_disabled(void)
{
    LOG_INFO("DIAG", "autonomous start interlock disabled");
}

void robot_log_brownout_reset_detected(uint32_t reset_cause)
{
    LOG_WARN("POWER", "brownout reset detected | reset_reason=BOR_SUPPLY(%lu)",
             (unsigned long)reset_cause);
}

void robot_log_power_recovery_started(uint32_t duration_ms)
{
    LOG_INFO("POWER", "recovery guard started | duration_ms=%lu",
             (unsigned long)duration_ms);
}

void robot_log_power_recovery_rejected(robot_command_t command,
                                       uint32_t wait_ms)
{
    LOG_WARN("CMD",
             "rejected | command=%s reason=POWER_RECOVERY wait_ms=%lu",
             robot_command_name(command), (unsigned long)wait_ms);
}

void robot_log_power_recovery_complete(void)
{
    LOG_INFO("POWER", "recovery guard complete");
}

void robot_log_power_safe_boot(const char *reset_reason,
                               uint32_t reset_cause,
                               uint8_t recovery_active,
                               uint32_t wait_ms,
                               uint8_t motor_enable,
                               int32_t left_pwm,
                               int32_t right_pwm,
                               uint8_t diagnostic_active)
{
    LOG_INFO("POWER",
             "safe boot | reset_reason=%s(%lu) bor_recovery_active=%u bor_wait_ms=%lu",
             reset_reason, (unsigned long)reset_cause,
             (unsigned int)recovery_active, (unsigned long)wait_ms);
    LOG_INFO("POWER",
             "motor safe | motor_enable=%u left_pwm=%ld right_pwm=%ld run_request=NONE diagnostic_active=%u",
             (unsigned int)motor_enable, (long)left_pwm, (long)right_pwm,
             (unsigned int)diagnostic_active);
}
