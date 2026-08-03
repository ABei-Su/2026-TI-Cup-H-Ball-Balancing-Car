#include <app/app.h>

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include <common/log.h>
#include <common/ring_buffer.h>
#include <config/robot_config.h>
#include <control/line_controller.h>
#include <control/motion_controller.h>
#include <diagnostics/robot_log.h>
#include <drivers/encoder.h>
#include <drivers/yahboom_ir8_sensor.h>
#include <drivers/icm42688.h>
#include <drivers/motor_driver.h>
#include <drivers/oled_ssd1306.h>
#include <system/control_loop.h>
#include <ti_msp_dl_config.h>

#define UART_RX_STORAGE_SIZE       128U
#define UART_COMMAND_SIZE           32U
#define UART_COMMAND_IDLE_TICKS     10U
#define MOTOR_TEST_MAX_PWM         800L
#define MOTOR_TEST_RAMP_TICKS      300U
#define MOTOR_TEST_HOLD_TICKS      100U
#define MOTOR_TEST_BRAKE_TICKS     100U
#define MOTOR_TEST_REPORT_TICKS     40U
#define BOR_RECOVERY_GUARD_TICKS \
    ((BOR_RECOVERY_GUARD_MS + (CONTROL_PERIOD_US / 1000U) - 1U) / \
     (CONTROL_PERIOD_US / 1000U))

static ring_buffer_t s_uart_rx;
static uint8_t s_uart_rx_storage[UART_RX_STORAGE_SIZE];
static char s_uart_command[UART_COMMAND_SIZE];
static uint8_t s_uart_command_length;
static uint8_t s_uart_command_idle_ticks;
static bool s_stream_enabled;
static bool s_run_stream_active;
static bool s_imu_initialized;
static uint32_t s_last_oled_tick;
static uint32_t s_last_oled_score_ms;
static robot_motor_test_mode_t s_motor_test_mode;
static robot_motor_test_mode_t s_motor_test_pending_mode;
static uint32_t s_motor_test_start_tick;
static uint32_t s_motor_test_last_tick;
static int32_t s_motor_test_pwm;
static uint32_t s_reset_cause;
static bool s_bor_recovery_active;
static uint32_t s_bor_recovery_deadline_tick;

static void telemetry_write(void);
static void run_data_write(void);
static void service_run_stream(void);
static void line_sensor_report(void);
static void service_motor_test(void);
static void service_power_recovery(void);

uint32_t log_platform_timestamp_ms(void)
{
    line_follower_status_t status;

    control_loop_get_status(&status);
    return status.control_ticks * (CONTROL_PERIOD_US / 1000U);
}

static void uart_drain_rx_fifo(void)
{
    while (!DL_UART_Main_isRXFIFOEmpty(DEBUG_UART_INST)) {
        (void)ring_buffer_push_isr(
            &s_uart_rx,
            DL_UART_Main_receiveData(DEBUG_UART_INST));
    }
}


static void uart_write(const char *text)
{
    while (*text != '\0') {
        DL_UART_Main_transmitDataBlocking(DEBUG_UART_INST, (uint8_t)*text);
        text++;
    }
}

static const char *mode_name(line_mode_t mode)
{
    switch (mode) {
    case LINE_MODE_TRACK:        return "TRACK";
    case LINE_MODE_SEARCH:       return "SEARCH";
    case LINE_MODE_FINISH_CRAWL: return "FINISH";
    case LINE_MODE_COMPLETE:     return "COMPLETE";
    case LINE_MODE_LOST_STOP:    return "LOST_STOP";
    case LINE_MODE_FINISH_REACQUIRE: return "FINISH_REACQUIRE";
    default:                     return "STOP";
    }
}

static const char *motion_mode_name(motion_control_mode_t mode)
{
    switch (mode) {
    case MOTION_CONTROL_STARTUP_ACQUIRE: return "STARTUP_ACQUIRE";
    case MOTION_CONTROL_STARTUP_TRACK: return "STARTUP_TRACK";
    case MOTION_CONTROL_TRACK:         return "TRACK";
    case MOTION_CONTROL_LOST_RECOVERY: return "LOST_RECOVERY";
    case MOTION_CONTROL_FINISH_REACQUIRE:
        return "FINISH_REACQUIRE";
    default:                           return "STOP";
    }
}

static const char *run_control_mode_name(
    const line_follower_status_t *status)
{
    if (status->key1_arc_line_grace_active) {
        return "KEY1_ARC_LINE_GRACE";
    }
    return motion_mode_name(status->control_mode);
}

static const char *key_mode_name(key_mode_t mode)
{
    switch (mode) {
    case KEY_MODE_REMOTE: return "REMOTE";
    case KEY_MODE_KEY1:   return "KEY1";
    case KEY_MODE_KEY2:   return "KEY2";
    case KEY_MODE_KEY3:   return "KEY3";
    case KEY_MODE_PB21:   return "PB21";
    default:              return "NONE";
    }
}

static const char *run_profile_name(run_profile_t profile)
{
    switch (profile) {
    case RUN_PROFILE_KEY1_FAST_LAP_STOP_A:
        return "FAST_LAP_STOP_A";
    case RUN_PROFILE_KEY2_STABLE_AB:
        return "STABLE_AB";
    case RUN_PROFILE_KEY3_STABLE_FULL_LAP:
        return "STABLE_FULL_LAP";
    default:
        return "NORMAL";
    }
}

static const char *task_mode_name(h_task_mode_t task)
{
    switch (task) {
    case H_TASK_KEY1_FAST_LAP_STOP_A: return "KEY1_FAST_LAP_STOP_A";
    case H_TASK_KEY2_STABLE_AB:       return "KEY2_STABLE_AB";
    case H_TASK_KEY3_STABLE_FULL_LAP: return "KEY3_STABLE_FULL_LAP";
    default:                          return "NONE";
    }
}

static const char *start_state_name(start_state_t state)
{
    switch (state) {
    case START_STATE_ACQUIRE:  return "ACQUIRE";
    case START_STATE_TRACK:    return "TRACK";
    case START_STATE_REJECTED: return "REJECTED";
    default:                   return "IDLE";
    }
}

static const char *start_reason_name(start_reason_t reason)
{
    switch (reason) {
    case START_REASON_VALID_LINE:       return "VALID_LINE";
    case START_REASON_EDGE_ACQUIRE:     return "EDGE_ACQUIRE";
    case START_REASON_FINISH_MARKER:    return "FINISH_MARKER";
    case START_REASON_NO_RECENT_LINE:   return "NO_RECENT_LINE";
    case START_REASON_SENSOR_OFFLINE:   return "SENSOR_OFFLINE";
    case START_REASON_POWER_GUARD:      return "POWER_GUARD";
    case START_REASON_ACQUIRE_TIMEOUT:  return "ACQUIRE_TIMEOUT";
    default:                            return "NONE";
    }
}

static const char *lap_state_name(lap_state_t state)
{
    switch (state) {
    case LAP_WAIT_START_MARKER: return "WAIT_START_MARKER";
    case LAP_WAIT_DEPART:       return "WAIT_DEPART";
    case LAP_ARMING:            return "ARMING";
    case LAP_ARMED:             return "ARMED";
    case LAP_MARKER_CONFIRMED:  return "MARKER_CONFIRMED";
    case LAP_STOPPING:          return "STOPPING";
    case LAP_COMPLETE:          return "COMPLETE";
    case LAP_TIMEOUT:           return "TIMEOUT";
    default:                    return "IDLE";
    }
}

static const char *key2_state_name(key2_ab_state_t state)
{
    switch (state) {
    case KEY2_TRACK_TO_B:    return "KEY2_TRACK_TO_B";
    case KEY2_B_CROSSED:     return "KEY2_B_CROSSED";
    case KEY2_POST_B_PASS:   return "KEY2_POST_B_PASS";
    case KEY2_FINISH_HOLD:   return "KEY2_FINISH_HOLD";
    case KEY2_COMPLETE:      return "KEY2_COMPLETE";
    case KEY2_AB_TIMEOUT:    return "KEY2_TIMEOUT";
    default:                 return "IDLE";
    }
}

static const char *finish_state_name(finish_stop_state_t state)
{
    switch (state) {
    case FINISH_STOP_A_APPROACH:      return "A_APPROACH";
    case FINISH_STOP_A_PREBRAKE:      return "A_PREBRAKE";
    case FINISH_STOP_MARKER_CONFIRMED:return "MARKER_CONFIRMED";
    case FINISH_STOP_BRAKING:         return "STOPPING";
    case FINISH_STOP_HOLD:            return "FINISH_HOLD";
    case FINISH_STOP_COMPLETE:        return "COMPLETE";
    case FINISH_STOP_FALLBACK:        return "FALLBACK";
    default:                          return "IDLE";
    }
}

static const char *key1_finish_state_name(key1_finish_state_t state)
{
    switch (state) {
    case KEY1_FINISH_APPROACH:          return "APPROACH";
    case KEY1_FINISH_PREBRAKE:          return "PREBRAKE";
    case KEY1_FINISH_MARKER_CRAWL:      return "MARKER_CRAWL";
    case KEY1_FINISH_MARKER_CONFIRMING: return "MARKER_CONFIRMING";
    case KEY1_FINISH_MARKER_CONFIRMED:  return "MARKER_CONFIRMED";
    case KEY1_FINISH_STOP_OFFSET:       return "STOP_OFFSET";
    case KEY1_FINISH_HOLD:              return "FINISH_HOLD";
    default:                            return "IDLE";
    }
}

static const char *key1_marker_class_name(key1_marker_class_t marker_class)
{
    switch (marker_class) {
    case KEY1_MARKER_CLASS_WEAK_5: return "WEAK_5";
    case KEY1_MARKER_CLASS_MEDIUM_6: return "MEDIUM_6";
    case KEY1_MARKER_CLASS_STRONG_7_8: return "STRONG_7_8";
    default: return "NONE";
    }
}

static const char *key1_finish_speed_state_name(
    key1_finish_speed_state_t state)
{
    switch (state) {
    case KEY1_FINISH_SPEED_FAST_APPROACH: return "FAST_APPROACH";
    case KEY1_FINISH_SPEED_CONTROLLED_DECEL: return "CONTROLLED_DECEL";
    case KEY1_FINISH_SPEED_MARKER_SEARCH: return "MARKER_SEARCH";
    case KEY1_FINISH_SPEED_MARKER_CANDIDATE: return "MARKER_CANDIDATE";
    case KEY1_FINISH_SPEED_STOP: return "STOP";
    default: return "IDLE";
    }
}

static const char *display_source_name(display_source_t source)
{
    switch (source) {
    case DISPLAY_SOURCE_KEY1_LAP: return "KEY1_LAP";
    case DISPLAY_SOURCE_KEY2_AB: return "KEY2_AB";
    case DISPLAY_SOURCE_KEY3_LAP: return "KEY3_LAP";
    default: return "DEBUG_TOTAL";
    }
}

static const char *key1_stop_source_name(key1_stop_source_t source)
{
    switch (source) {
    case KEY1_STOP_SOURCE_PREDICTED_DISTANCE:
        return "PREDICTED_DISTANCE";
    case KEY1_STOP_SOURCE_CONFIRMED_MARKER:
        return "CONFIRMED_MARKER";
    case KEY1_STOP_SOURCE_HARD_SAFETY:
        return "HARD_SAFETY";
    default:
        return "NONE";
    }
}

static const char *key1_final_align_block_reason_name(
    key1_final_align_block_reason_t reason)
{
    switch (reason) {
    case KEY1_FINAL_ALIGN_BLOCK_NOT_KEY1: return "NOT_KEY1";
    case KEY1_FINAL_ALIGN_BLOCK_TOO_EARLY: return "TOO_EARLY";
    case KEY1_FINAL_ALIGN_BLOCK_LINE_INVALID: return "LINE_INVALID";
    case KEY1_FINAL_ALIGN_BLOCK_EDGE: return "EDGE";
    case KEY1_FINAL_ALIGN_BLOCK_LOST: return "LOST";
    case KEY1_FINAL_ALIGN_BLOCK_LINE_PRIORITY: return "LINE_PRIORITY";
    case KEY1_FINAL_ALIGN_BLOCK_MARKER_CONFIRMED:
        return "MARKER_CONFIRMED";
    case KEY1_FINAL_ALIGN_BLOCK_FINISH_HOLD: return "FINISH_HOLD";
    default: return "NONE";
    }
}

static const char *task_state_name(const line_follower_status_t *status)
{
    if (status->task_mode == H_TASK_KEY2_STABLE_AB) {
        return key2_state_name(status->key2_ab_state);
    }
    if (status->finish_stop_state == FINISH_STOP_HOLD) {
        return "FINISH_HOLD";
    }
    return lap_state_name(status->lap_state);
}

static const char *stable_control_source(
    const line_follower_status_t *status)
{
    return ((status->task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) ||
            (status->task_mode == H_TASK_KEY3_STABLE_FULL_LAP)) ?
        "KEY3_SHARED" : "KEY2_FROZEN";
}

static const char *control_profile_name(
    const line_follower_status_t *status)
{
    return ((status->task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) ||
            (status->task_mode == H_TASK_KEY3_STABLE_FULL_LAP)) ?
        "STABLE_SHARED" : "KEY2_STABLE";
}

static const char *speed_profile_name(
    const line_follower_status_t *status)
{
    if (status->task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) {
        return "KEY1_FAST";
    }
    if (status->task_mode == H_TASK_KEY3_STABLE_FULL_LAP) {
        return "KEY3_STABLE";
    }
    return "KEY2_FROZEN";
}

static const char *key1_boost_block_reason_name(
    key1_boost_block_reason_t reason)
{
    switch (reason) {
    case KEY1_BOOST_BLOCK_NOT_KEY1:      return "NOT_KEY1";
    case KEY1_BOOST_BLOCK_LINE_INVALID:  return "LINE_INVALID";
    case KEY1_BOOST_BLOCK_EDGE:          return "EDGE";
    case KEY1_BOOST_BLOCK_LOST:          return "LOST";
    case KEY1_BOOST_BLOCK_FINISH:        return "FINISH";
    case KEY1_BOOST_BLOCK_UNSTABLE:      return "UNSTABLE";
    case KEY1_BOOST_BLOCK_PWM_LIMIT:     return "PWM_LIMIT";
    default:                             return "NONE";
    }
}

static uint8_t oled_task_number(const line_follower_status_t *status)
{
    if (status->task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) return 1U;
    if (status->task_mode == H_TASK_KEY2_STABLE_AB) return 2U;
    if (status->task_mode == H_TASK_KEY3_STABLE_FULL_LAP) return 3U;
    return 0U;
}

static const char *oled_result_text(const line_follower_status_t *status)
{
    if (status->running) {
        if (status->score_overtime && status->a_search_active) {
            return "OVERTIME SEARCH A";
        }
        if (status->a_search_active) {
            return "A SEARCH";
        }
        return "";
    }
    switch (status->stop_reason) {
    case STOP_REASON_KEY1_A_MARKER_STOP:    return "A STOP OK";
    case STOP_REASON_KEY2_B_PASSED:         return "B PASSED";
    case STOP_REASON_KEY2_B_PASSED_AND_STOPPED:
        return "B PASS STOP";
    case STOP_REASON_KEY2_B_PASSED_AND_BC_MID_STOPPED:
        return "BC MID STOP";
    case STOP_REASON_KEY3_FIRST_LAP_PASSED: return "A PASSED";
    case STOP_REASON_KEY3_A_MARKER_STOP:     return "A STOP OK";
    case STOP_REASON_KEY3_A_PASSED_AND_STOPPED:
        return "A PASS STOP";
    case STOP_REASON_KEY3_A_PASSED_AND_AB_MID_STOPPED:
        return "AB MID STOP";
    case STOP_REASON_ODOM_FINISH_GUARD:     return "ODOM GUARD";
    case STOP_REASON_KEY1_TIMEOUT:          return "K1 TIMEOUT";
    case STOP_REASON_KEY1_A_MARKER_NOT_FOUND:
        return "A MARKER MISS";
    case STOP_REASON_KEY2_TIMEOUT:          return "K2 TIMEOUT";
    case STOP_REASON_KEY3_TIMEOUT:          return "K3 TIMEOUT";
    case STOP_REASON_KEY1_LINE_LOST:        return "K1 LINE LOST";
    case STOP_REASON_KEY3_ODOM_FALLBACK:    return "K3 ODOM STOP";
    case STOP_REASON_LINE_LOST:             return "LINE LOST";
    default:                                return "";
    }
}

static const char *stop_reason_name(stop_reason_t reason)
{
    switch (reason) {
    case STOP_REASON_USER:                   return "USER";
    case STOP_REASON_NORMAL_FINISH:          return "NORMAL_FINISH";
    case STOP_REASON_KEY1_A_MARKER_STOP:     return "KEY1_A_MARKER_STOP";
    case STOP_REASON_KEY2_B_PASSED:          return "KEY2_B_PASSED";
    case STOP_REASON_KEY2_B_PASSED_AND_STOPPED:
        return "KEY2_B_PASSED_AND_STOPPED";
    case STOP_REASON_KEY2_B_PASSED_AND_BC_MID_STOPPED:
        return "KEY2_B_PASSED_AND_BC_MID_STOPPED";
    case STOP_REASON_KEY3_FIRST_LAP_PASSED:  return "KEY3_FIRST_LAP_PASSED";
    case STOP_REASON_KEY3_A_MARKER_STOP:      return "KEY3_A_MARKER_STOP";
    case STOP_REASON_KEY3_A_PASSED_AND_STOPPED:
        return "KEY3_A_PASSED_AND_STOPPED";
    case STOP_REASON_KEY3_A_PASSED_AND_AB_MID_STOPPED:
        return "KEY3_A_PASSED_AND_AB_MID_STOPPED";
    case STOP_REASON_ODOM_FINISH_GUARD:      return "ODOM_FINISH_GUARD";
    case STOP_REASON_KEY1_TIMEOUT:           return "KEY1_TIMEOUT";
    case STOP_REASON_KEY1_A_MARKER_NOT_FOUND:
        return "KEY1_A_MARKER_NOT_FOUND";
    case STOP_REASON_KEY2_TIMEOUT:           return "KEY2_TIMEOUT";
    case STOP_REASON_KEY3_TIMEOUT:           return "KEY3_TIMEOUT";
    case STOP_REASON_KEY1_LINE_LOST:         return "KEY1_LINE_LOST";
    case STOP_REASON_KEY3_ODOM_FALLBACK:     return "KEY3_ODOM_FALLBACK";
    case STOP_REASON_START_ACQUIRE_TIMEOUT:  return "START_ACQUIRE_TIMEOUT";
    case STOP_REASON_LINE_LOST:              return "LINE_LOST";
    case STOP_REASON_DIRECTION_FAULT:        return "DIRECTION_FAULT";
    case STOP_REASON_STALL:                  return "STALL";
    default:                                 return "NONE";
    }
}

static const char *segment_name(track_segment_t segment)
{
    switch (segment) {
    case TRACK_PHASE_AB_STRAIGHT: return "AB_STRAIGHT";
    case TRACK_PHASE_BC_ARC:      return "BC_ARC";
    case TRACK_PHASE_CD_STRAIGHT: return "CD_STRAIGHT";
    case TRACK_PHASE_DA_ARC:      return "DA_ARC";
    case TRACK_PHASE_A_SEARCH:    return "A_SEARCH";
    default:                        return "UNKNOWN";
    }
}

static const char *reset_cause_name(uint32_t cause)
{
    switch ((DL_SYSCTL_RESET_CAUSE)cause) {
    case DL_SYSCTL_RESET_CAUSE_POR_HW_FAILURE: return "POR_HW";
    case DL_SYSCTL_RESET_CAUSE_POR_EXTERNAL_NRST: return "POR_NRST";
    case DL_SYSCTL_RESET_CAUSE_POR_SW_TRIGGERED: return "POR_SW";
    case DL_SYSCTL_RESET_CAUSE_BOR_SUPPLY_FAILURE: return "BOR_SUPPLY";
    case DL_SYSCTL_RESET_CAUSE_BOR_WAKE_FROM_SHUTDOWN: return "BOR_WAKE";
    case DL_SYSCTL_RESET_CAUSE_BOOTRST_CLOCK_FAULT: return "CLOCK_FAULT";
    case DL_SYSCTL_RESET_CAUSE_BOOTRST_SW_TRIGGERED: return "BOOT_SW";
    case DL_SYSCTL_RESET_CAUSE_BOOTRST_EXTERNAL_NRST: return "BOOT_NRST";
    case DL_SYSCTL_RESET_CAUSE_SYSRST_WWDT0_VIOLATION: return "WWDT0";
    case DL_SYSCTL_RESET_CAUSE_SYSRST_WWDT1_VIOLATION: return "WWDT1";
    case DL_SYSCTL_RESET_CAUSE_SYSRST_FLASH_ECC_ERROR: return "FLASH_ECC";
    case DL_SYSCTL_RESET_CAUSE_SYSRST_CPU_LOCKUP_VIOLATION: return "CPU_LOCK";
    case DL_SYSCTL_RESET_CAUSE_SYSRST_DEBUG_TRIGGERED: return "SYS_DEBUG";
    case DL_SYSCTL_RESET_CAUSE_SYSRST_SW_TRIGGERED: return "SYS_SW";
    case DL_SYSCTL_RESET_CAUSE_CPURST_DEBUG_TRIGGERED: return "CPU_DEBUG";
    case DL_SYSCTL_RESET_CAUSE_CPURST_SW_TRIGGERED: return "CPU_SW";
    case DL_SYSCTL_RESET_CAUSE_NO_RESET: return "NONE";
    default: return "OTHER";
    }
}

static void imu_report(void)
{
    icm42688_sample_t sample;
    uint8_t address = 0U;
    uint8_t who_am_i = 0U;
    char line[128];

    (void)icm42688_probe(&address, &who_am_i);
    if (icm42688_get_sample(&sample)) {
        (void)snprintf(line, sizeof(line),
            "IMU,READY=1,CAL=%u,ADDR=%02X,ID=%02X,GZ_MDPS=%ld,ERR=%u\r\n",
            sample.calibrated ? 1U : 0U,
            (unsigned int)address, (unsigned int)who_am_i,
            (long)sample.gyro_z_mdps,
            (unsigned int)icm42688_get_last_error());
    } else {
        (void)snprintf(line, sizeof(line),
            "IMU,READY=0,CAL=0,ADDR=%02X,ID=%02X,ERR=%u\r\n",
            (unsigned int)address, (unsigned int)who_am_i,
            (unsigned int)icm42688_get_last_error());
    }
    uart_write(line);
}

static void recalibrate_imu(void)
{
    line_follower_status_t status;
    icm42688_sample_t sample;

    control_loop_get_status(&status);
    if (status.running) {
        uart_write("CMD,ERR=STOP_BEFORE_GYROCAL\r\n");
        return;
    }
    uart_write("CMD,GYROCAL=KEEP_STILL\r\n");
    if (s_imu_initialized &&
        icm42688_calibrate_gyro(ICM42688_CALIBRATION_SAMPLES) &&
        icm42688_get_sample(&sample)) {
        control_loop_set_imu_sample(sample.gyro_z_mdps,
                                    sample.calibrated);
        uart_write("CMD,ACK=GYROCAL_OK\r\n");
    } else {
        control_loop_invalidate_imu_sample();
        uart_write("CMD,ERR=GYROCAL_FAILED\r\n");
    }
}

static void stop_motor_test(bool report,
                            robot_motor_test_stop_reason_t reason)
{
    robot_motor_test_mode_t previous_mode = s_motor_test_mode;
    bool was_interlocked =
        (s_motor_test_mode != ROBOT_MOTOR_TEST_NONE) ||
        (s_motor_test_pending_mode != ROBOT_MOTOR_TEST_NONE) ||
        control_loop_diagnostic_interlocked();

    motor_driver_set_pwm(0, 0);
    motor_driver_emergency_stop();
    s_motor_test_mode = ROBOT_MOTOR_TEST_NONE;
    s_motor_test_pending_mode = ROBOT_MOTOR_TEST_NONE;
    s_motor_test_pwm = 0;
    control_loop_exit_diagnostic();
    if (report) {
        uart_write("MTEST,DONE=1,DRIVER=OFF\r\n");
    }
    if (previous_mode != ROBOT_MOTOR_TEST_NONE) {
        robot_log_motor_test_stopped(previous_mode, reason);
    }
    if (was_interlocked) {
        robot_log_diagnostic_interlock_disabled();
    }
}

static const char *key1_da_speed_state_name(
    key1_da_speed_state_t state)
{
    switch (state) {
    case DA_SPEED_NORMAL:        return "NORMAL";
    case DA_SPEED_EDGE_PENDING:  return "EDGE_PENDING";
    case DA_SPEED_EDGE_ACTIVE:   return "EDGE_ACTIVE";
    case DA_SPEED_RECOVERING:    return "RECOVERING";
    default:                     return "UNKNOWN";
    }
}

static const char *inner_limit_side_name(inner_limit_side_t side)
{
    switch (side) {
    case INNER_LIMIT_SIDE_LEFT:  return "LEFT";
    case INNER_LIMIT_SIDE_RIGHT: return "RIGHT";
    default:                     return "NONE";
    }
}

static const char *key1_bc_cd_state_name(
    key1_bc_cd_transition_state_t state)
{
    switch (state) {
    case KEY1_BC_TRACK:        return "KEY1_BC_TRACK";
    case KEY1_BC_EXIT_BLEND:   return "KEY1_BC_EXIT_BLEND";
    case KEY1_CD_REACQUIRE:    return "KEY1_CD_REACQUIRE";
    case KEY1_CD_CENTERED:     return "KEY1_CD_CENTERED";
    default:                   return "UNKNOWN";
    }
}

static const char *key1_arc_section_name(key1_arc_section_t section)
{
    switch (section) {
    case KEY1_ARC_SECTION_BC_Q1: return "BC_Q1";
    case KEY1_ARC_SECTION_BC_Q2: return "BC_Q2";
    case KEY1_ARC_SECTION_DA_Q1: return "DA_Q1";
    case KEY1_ARC_SECTION_DA_Q2: return "DA_Q2";
    default:                     return "NONE";
    }
}

static const char *key1_arc_edge_state_name(
    key1_arc_edge_state_t state)
{
    switch (state) {
    case KEY1_ARC_EDGE_PENDING:      return "PENDING";
    case KEY1_ARC_EDGE_ACTIVE:       return "ACTIVE";
    case KEY1_ARC_EDGE_EXIT_PENDING: return "EXIT_PENDING";
    default:                         return "CLEAR";
    }
}

static const char *key1_speed_limit_reason_name(
    key1_speed_limit_reason_t reason)
{
    switch (reason) {
    case KEY1_SPEED_LIMIT_LARGE_ERROR: return "LARGE_ERROR";
    case KEY1_SPEED_LIMIT_EDGE:        return "EDGE";
    case KEY1_SPEED_LIMIT_ARC_GRACE:   return "ARC_GRACE";
    case KEY1_SPEED_LIMIT_LOST:        return "LOST";
    case KEY1_SPEED_LIMIT_FINISH:      return "FINISH";
    case KEY1_SPEED_LIMIT_TARGET:      return "TARGET_LIMIT";
    default:                           return "NONE";
    }
}

static const char *key1_phase_gate_state_name(
    key1_phase_gate_state_t state)
{
    switch (state) {
    case KEY1_PHASE_ARMED:           return "ARMED";
    case KEY1_PHASE_CONFIRMING:      return "CONFIRMING";
    case KEY1_PHASE_ACTIVE:          return "ACTIVE";
    case KEY1_PHASE_EXIT_CONFIRMING: return "EXIT_CONFIRMING";
    default:                         return "APPROACH";
    }
}

static const char *key1_speed_reduction_source_name(
    key1_speed_reduction_source_t source)
{
    switch (source) {
    case KEY1_SPEED_REDUCTION_PHASE_BLEND: return "PHASE_BLEND";
    case KEY1_SPEED_REDUCTION_LARGE_ERROR: return "LARGE_ERROR";
    case KEY1_SPEED_REDUCTION_EDGE:        return "EDGE";
    case KEY1_SPEED_REDUCTION_LINE_LOST:   return "LINE_LOST";
    case KEY1_SPEED_REDUCTION_FINISH:      return "FINISH";
    default:                               return "NONE";
    }
}

static const char *stable_start_state_name(
    stable_start_state_t state)
{
    switch (state) {
    case STARTUP_LINE_ACQUIRE:    return "STARTUP_LINE_ACQUIRE";
    case STARTUP_STRAIGHT_LAUNCH: return "STARTUP_STRAIGHT_LAUNCH";
    case STARTUP_STEERING_BLEND:  return "STARTUP_STEERING_BLEND";
    default:                      return "STARTUP_NORMAL_TRACK";
    }
}

static const char *key1_finish_decel_stage_name(
    key1_finish_decel_stage_t stage)
{
    switch (stage) {
    case KEY1_FINISH_DECEL_FAST_SEARCH: return "FAST_SEARCH";
    case KEY1_FINISH_DECEL_STAGE1:      return "STAGE1";
    case KEY1_FINISH_DECEL_STAGE2:      return "STAGE2";
    case KEY1_FINISH_DECEL_FINAL_ENTRY: return "FINAL_ENTRY";
    default:                            return "NONE";
    }
}

static const char *command_oscillation_reason_name(
    command_oscillation_reason_t reason)
{
    switch (reason) {
    case COMMAND_OSC_REASON_EDGE_TOGGLE: return "EDGE_TOGGLE";
    case COMMAND_OSC_REASON_CENTER_TARGET: return "CENTER_TARGET";
    case COMMAND_OSC_REASON_LINE_CORRECTION: return "LINE_CORR";
    case COMMAND_OSC_REASON_WHEEL_TARGET_DIFF: return "WHEEL_DIFF";
    default: return "NONE";
    }
}

static const char *line_zone_name(line_zone_t zone)
{
    switch (zone) {
    case LINE_ZONE_CENTER:       return "CENTER";
    case LINE_ZONE_NORMAL:       return "NORMAL";
    case LINE_ZONE_EDGE_WARNING: return "EDGE_WARNING";
    case LINE_ZONE_LOST:         return "LOST";
    default:                     return "UNKNOWN";
    }
}

static const char *lost_direction_name(int8_t direction)
{
    if (direction > 0) return "LAST_ERR_POS";
    if (direction < 0) return "LAST_ERR_NEG";
    return "NONE";
}

static uint32_t power_recovery_wait_ms(void)
{
    line_follower_status_t status;
    uint32_t remaining_ticks;

    if (!s_bor_recovery_active) {
        return 0U;
    }
    control_loop_get_status(&status);
    if (status.control_ticks >= s_bor_recovery_deadline_tick) {
        return 0U;
    }
    remaining_ticks = s_bor_recovery_deadline_tick - status.control_ticks;
    return remaining_ticks * (CONTROL_PERIOD_US / 1000U);
}

static void service_power_recovery(void)
{
    if (!s_bor_recovery_active || (power_recovery_wait_ms() != 0U)) {
        return;
    }

    /* Release only after reasserting the complete safe output state. No
     * request captured during the guard is allowed to survive its end. */
    motion_controller_emergency_stop();
    s_motor_test_mode = ROBOT_MOTOR_TEST_NONE;
    s_motor_test_pending_mode = ROBOT_MOTOR_TEST_NONE;
    s_motor_test_pwm = 0;
    control_loop_end_power_recovery();
    s_bor_recovery_active = false;
    robot_log_power_recovery_complete();
}

static void start_motor_test(robot_motor_test_mode_t mode)
{
    uint32_t wait_ms = power_recovery_wait_ms();

    if (s_bor_recovery_active) {
        robot_command_t command = ROBOT_COMMAND_MOTOR_BOTH;
        char line[64];

        if (mode == ROBOT_MOTOR_TEST_LEFT) {
            command = ROBOT_COMMAND_MOTOR_LEFT;
        } else if (mode == ROBOT_MOTOR_TEST_RIGHT) {
            command = ROBOT_COMMAND_MOTOR_RIGHT;
        }
        (void)snprintf(line, sizeof(line),
            "CMD,ERR=POWER_RECOVERY,WAIT_MS=%lu\r\n",
            (unsigned long)wait_ms);
        uart_write(line);
        robot_log_power_recovery_rejected(command, wait_ms);
        return;
    }

    if ((s_motor_test_mode != ROBOT_MOTOR_TEST_NONE) ||
        (s_motor_test_pending_mode != ROBOT_MOTOR_TEST_NONE)) {
        stop_motor_test(false, ROBOT_MOTOR_TEST_STOP_MODE_CHANGE);
    }
    s_motor_test_pending_mode = mode;
    control_loop_request_diagnostic_stop();
    if (mode == ROBOT_MOTOR_TEST_LEFT) {
        uart_write("CMD,ACK=MOTOR_LEFT,RAMP=0_TO_800,TIME=2.5S\r\n");
    } else if (mode == ROBOT_MOTOR_TEST_RIGHT) {
        uart_write("CMD,ACK=MOTOR_RIGHT,RAMP=0_TO_800,TIME=2.5S\r\n");
    } else {
        uart_write("CMD,ACK=MOTOR_BOTH,RAMP=0_TO_800,TIME=2.5S\r\n");
    }
    robot_log_diagnostic_interlock_enabled();
}

static void service_motor_test(void)
{
    line_follower_status_t status;
    uint32_t elapsed;
    uint32_t total_ticks = MOTOR_TEST_RAMP_TICKS +
                           MOTOR_TEST_HOLD_TICKS +
                           MOTOR_TEST_BRAKE_TICKS;
    int32_t left_pwm = 0;
    int32_t right_pwm = 0;

    if (s_bor_recovery_active ||
        control_loop_power_recovery_active()) {
        if ((s_motor_test_mode != ROBOT_MOTOR_TEST_NONE) ||
            (s_motor_test_pending_mode != ROBOT_MOTOR_TEST_NONE) ||
            control_loop_diagnostic_interlocked()) {
            stop_motor_test(false, ROBOT_MOTOR_TEST_STOP_STOP_COMMAND);
        }
        return;
    }

    if (s_motor_test_mode == ROBOT_MOTOR_TEST_NONE) {
        robot_motor_test_mode_t mode = s_motor_test_pending_mode;

        if (mode == ROBOT_MOTOR_TEST_NONE) {
            return;
        }
        if (!control_loop_try_enter_diagnostic()) {
            control_loop_request_diagnostic_stop();
            return;
        }

        /* Automatic control is stopped and interlocked before test enable. */
        control_loop_get_status(&status);
        motion_controller_emergency_stop();
        motor_driver_enable(true);
        s_motor_test_mode = mode;
        s_motor_test_pending_mode = ROBOT_MOTOR_TEST_NONE;
        s_motor_test_start_tick = status.control_ticks;
        s_motor_test_last_tick = status.control_ticks - 1U;
        s_motor_test_pwm = 0;
        robot_log_motor_test_started(
            mode,
            (int16_t)(((mode & ROBOT_MOTOR_TEST_LEFT) != 0) ?
                      MOTOR_TEST_MAX_PWM : 0L),
            (int16_t)(((mode & ROBOT_MOTOR_TEST_RIGHT) != 0) ?
                      MOTOR_TEST_MAX_PWM : 0L));
    } else {
        control_loop_get_status(&status);
    }
    if (status.control_ticks == s_motor_test_last_tick) {
        return;
    }
    s_motor_test_last_tick = status.control_ticks;
    elapsed = status.control_ticks - s_motor_test_start_tick;

    if (elapsed < MOTOR_TEST_RAMP_TICKS) {
        s_motor_test_pwm = (int32_t)(
            ((uint64_t)MOTOR_TEST_MAX_PWM * elapsed) /
            MOTOR_TEST_RAMP_TICKS);
    } else if (elapsed < (MOTOR_TEST_RAMP_TICKS +
                          MOTOR_TEST_HOLD_TICKS)) {
        s_motor_test_pwm = MOTOR_TEST_MAX_PWM;
    } else if (elapsed < total_ticks) {
        uint32_t remaining = total_ticks - elapsed;
        s_motor_test_pwm = (int32_t)(
            ((uint64_t)MOTOR_TEST_MAX_PWM * remaining) /
            MOTOR_TEST_BRAKE_TICKS);
    } else {
        stop_motor_test(true, ROBOT_MOTOR_TEST_STOP_TIMEOUT);
        return;
    }

    if ((s_motor_test_mode & ROBOT_MOTOR_TEST_LEFT) != 0) {
        left_pwm = s_motor_test_pwm;
    }
    if ((s_motor_test_mode & ROBOT_MOTOR_TEST_RIGHT) != 0) {
        right_pwm = s_motor_test_pwm;
    }
    motor_driver_set_pwm(left_pwm, right_pwm);

    if ((elapsed % MOTOR_TEST_REPORT_TICKS) == 0U) {
        char line[128];
        (void)snprintf(line, sizeof(line),
            "MTEST,MODE=%u,PWM=%ld,DUTY_X10=%ld,TICK=%lu,LM=%ld,RM=%ld\r\n",
            (unsigned int)s_motor_test_mode,
            (long)s_motor_test_pwm,
            (long)(((int64_t)s_motor_test_pwm * 1000L) /
                   MOTOR_PWM_PERIOD_TICKS),
            (unsigned long)elapsed,
            (long)status.left_measured_q8,
            (long)status.right_measured_q8);
        uart_write(line);
    }
}

static void execute_command(void)
{
    while ((s_uart_command_length > 0U) &&
           (s_uart_command[s_uart_command_length - 1U] == ' ')) {
        s_uart_command_length--;
    }
    s_uart_command[s_uart_command_length] = '\0';
    if (s_uart_command_length == 0U) {
        return;
    }

    if ((strcmp(s_uart_command, "RUN") == 0) ||
        (strcmp(s_uart_command, "START") == 0) ||
        (strcmp(s_uart_command, "R") == 0)) {
        line_follower_status_t status;
        char line[96];

        control_loop_get_status(&status);
        if (s_bor_recovery_active) {
            uint32_t wait_ms = power_recovery_wait_ms();
            (void)snprintf(line, sizeof(line),
                "CMD,ERR=POWER_RECOVERY,WAIT_MS=%lu\r\n",
                (unsigned long)wait_ms);
            uart_write(line);
            robot_log_power_recovery_rejected(
                ROBOT_COMMAND_RUN, wait_ms);
        } else if ((s_motor_test_mode != ROBOT_MOTOR_TEST_NONE) ||
            (s_motor_test_pending_mode != ROBOT_MOTOR_TEST_NONE) ||
            control_loop_diagnostic_interlocked()) {
            uart_write("CMD,ERR=MOTOR_TEST_ACTIVE,TYPE=MOTOR STOP\r\n");
            robot_log_command_rejected(
                ROBOT_COMMAND_RUN,
                ROBOT_COMMAND_REJECT_DIAGNOSTIC_ACTIVE);
        } else if (!status.sensor_warmup_done) {
            (void)snprintf(line, sizeof(line),
                "CMD,ERR=IR8_WARMUP,WAIT_MS=%lu\r\n",
                (unsigned long)status.sensor_warmup_remaining_ms);
            uart_write(line);
            robot_log_command_rejected(
                ROBOT_COMMAND_RUN,
                ROBOT_COMMAND_REJECT_SENSOR_WARMUP);
        } else if (!status.sensor_link_ok) {
            uart_write("CMD,ERR=IR8_UART_OFFLINE,TYPE=LINE\r\n");
            robot_log_command_rejected(
                ROBOT_COMMAND_RUN,
                ROBOT_COMMAND_REJECT_NO_STABLE_LINE);
        } else if (!status.sensor_start_ready) {
            uart_write("CMD,ERR=NO_STABLE_BLACK_LINE,TYPE=LINE\r\n");
            robot_log_command_rejected(
                ROBOT_COMMAND_RUN,
                ROBOT_COMMAND_REJECT_NO_STABLE_LINE);
        } else {
            if (control_loop_request_start()) {
                uart_write("CMD,ACK=RUN,STATE=QUEUED\r\n");
                robot_log_command_received(ROBOT_COMMAND_RUN);
            } else {
                uart_write("CMD,ERR=MOTOR_TEST_ACTIVE,TYPE=MOTOR STOP\r\n");
                robot_log_command_rejected(
                    ROBOT_COMMAND_RUN,
                    ROBOT_COMMAND_REJECT_DIAGNOSTIC_ACTIVE);
            }
        }
    } else if ((strcmp(s_uart_command, "STOP") == 0) ||
               (strcmp(s_uart_command, "S") == 0)) {
        if ((s_motor_test_mode != ROBOT_MOTOR_TEST_NONE) ||
            (s_motor_test_pending_mode != ROBOT_MOTOR_TEST_NONE) ||
            control_loop_diagnostic_interlocked()) {
            stop_motor_test(false, ROBOT_MOTOR_TEST_STOP_STOP_COMMAND);
            uart_write("CMD,ACK=MOTOR_STOP,DRIVER=OFF\r\n");
        } else {
            control_loop_request_stop();
            uart_write("CMD,ACK=STOP,STATE=QUEUED\r\n");
            robot_log_command_received(ROBOT_COMMAND_STOP);
        }
    } else if (strcmp(s_uart_command, "STATUS") == 0) {
        telemetry_write();
        robot_log_command_received(ROBOT_COMMAND_STATUS);
    } else if (strcmp(s_uart_command, "LINE") == 0) {
        line_sensor_report();
        robot_log_command_received(ROBOT_COMMAND_LINE);
    } else if (strcmp(s_uart_command, "MOTOR LEFT") == 0) {
        start_motor_test(ROBOT_MOTOR_TEST_LEFT);
    } else if (strcmp(s_uart_command, "MOTOR RIGHT") == 0) {
        start_motor_test(ROBOT_MOTOR_TEST_RIGHT);
    } else if (strcmp(s_uart_command, "MOTOR BOTH") == 0) {
        start_motor_test(ROBOT_MOTOR_TEST_BOTH);
    } else if (strcmp(s_uart_command, "MOTOR STOP") == 0) {
        stop_motor_test(false, ROBOT_MOTOR_TEST_STOP_USER_COMMAND);
        uart_write("CMD,ACK=MOTOR_STOP,DRIVER=OFF\r\n");
    } else if (strcmp(s_uart_command, "SPEED CRAWL") == 0) {
        if (control_loop_set_speed_scale_q10(SPEED_SCALE_CRAWL_Q10)) {
            uart_write("CMD,ACK=SPEED_CRAWL,V_AB=201,V_CURVE=153,RAMP=GENTLE\r\n");
        } else {
            uart_write("CMD,ERR=SPEED_CHANGE_REQUIRES_STOP\r\n");
        }
    } else if (strcmp(s_uart_command, "SPEED MEDIUM") == 0) {
        if (control_loop_set_speed_scale_q10(SPEED_SCALE_LOW_Q10)) {
            uart_write("CMD,ACK=SPEED_MEDIUM,V_AB=314,V_CURVE=239,RAMP=GENTLE\r\n");
        } else {
            uart_write("CMD,ERR=SPEED_CHANGE_REQUIRES_STOP\r\n");
        }
    } else if (strcmp(s_uart_command, "SPEED LOW") == 0) {
        if (control_loop_set_speed_scale_q10(SPEED_SCALE_LOW_Q10)) {
            uart_write("CMD,ACK=SPEED_LOW,V_AB=314,V_CURVE=239\r\n");
        } else {
            uart_write("CMD,ERR=SPEED_CHANGE_REQUIRES_STOP\r\n");
        }
    } else if (strcmp(s_uart_command, "SPEED FULL") == 0) {
        if (control_loop_set_speed_scale_q10(SPEED_SCALE_FULL_Q10)) {
            uart_write("CMD,ACK=SPEED_FULL,V_AB=460,V_CURVE=350\r\n");
        } else {
            uart_write("CMD,ERR=SPEED_CHANGE_REQUIRES_STOP\r\n");
        }
    } else if (strcmp(s_uart_command, "DATA ON") == 0) {
        s_stream_enabled = true;
        uart_write("CMD,ACK=DATA_ON,RATE=5HZ,AUTO_WHILE_RUN=1\r\n");
    } else if (strcmp(s_uart_command, "DATA OFF") == 0) {
        s_stream_enabled = false;
        uart_write("CMD,ACK=DATA_OFF,AUTO_WHILE_RUN=1\r\n");
    } else if (strcmp(s_uart_command, "IMU") == 0) {
        imu_report();
    } else if (strcmp(s_uart_command, "GYROCAL") == 0) {
        recalibrate_imu();
    } else if (strcmp(s_uart_command, "PING") == 0) {
        uart_write("CMD,PONG\r\n");
        robot_log_command_received(ROBOT_COMMAND_PING);
    } else if (strcmp(s_uart_command, "HELP") == 0) {
        uart_write("CMD,HELP=RUN|STOP|STATUS|LINE|MOTOR LEFT|MOTOR RIGHT|MOTOR BOTH|MOTOR STOP|SPEED CRAWL|SPEED MEDIUM|SPEED FULL|DATA ON|DATA OFF|IMU|GYROCAL|PING\r\n");
    } else {
        uart_write("CMD,ERR=UNKNOWN,TYPE=HELP\r\n");
        robot_log_invalid_command(s_uart_command,
                                  s_uart_command_length);
    }
}

static void line_sensor_report(void)
{
    line_follower_status_t status;
    char line[256];

    control_loop_get_status(&status);
    (void)snprintf(line, sizeof(line),
        "LINE,MODEL=YB-MUX04,IF=UART1,LINK=%u,FR=%lu,FE=%lu,"
        "WARM=%u,READY=%u,WAIT_MS=%lu,HI=%02X,RAW_BLACK=%02X,"
        "RAW_N=%u,RAW_POS=%ld,BLACK=%02X,N=%u,POS=%ld,"
        "VALID=%u,JUNC=%u\r\n",
        status.sensor_link_ok ? 1U : 0U,
        (unsigned long)status.sensor_frame_count,
        (unsigned long)status.sensor_frame_error_count,
        status.sensor_warmup_done ? 1U : 0U,
        status.sensor_start_ready ? 1U : 0U,
        (unsigned long)status.sensor_warmup_remaining_ms,
        (unsigned int)status.sensor_high_mask,
        (unsigned int)status.sensor_raw_black_mask,
        (unsigned int)status.sensor_raw_active_count,
        (long)status.sensor_raw_position,
        (unsigned int)status.sensor_black_mask,
        (unsigned int)status.sensor_active_count,
        (long)status.line_position,
        status.sensor_active_count != 0U ? 1U : 0U,
        status.sensor_active_count >= LINE_JUNCTION_MIN_CHANNELS ? 1U : 0U);
    uart_write(line);
}

static void process_uart_rx(void)
{
    uint8_t value;
    bool received = false;

    while (ring_buffer_pop(&s_uart_rx, &value)) {
        received = true;
        if ((value == '\r') || (value == '\n')) {
            execute_command();
            s_uart_command_length = 0U;
            s_uart_command_idle_ticks = 0U;
        } else if ((value >= 0x20U) && (value <= 0x7EU)) {
            if ((value >= 'a') && (value <= 'z')) {
                value = (uint8_t)(value - 'a' + 'A');
            }
            if (s_uart_command_length < (UART_COMMAND_SIZE - 1U)) {
                s_uart_command[s_uart_command_length++] = (char)value;
            } else {
                s_uart_command_length = 0U;
                s_uart_command_idle_ticks = 0U;
                uart_write("CMD,ERR=TOO_LONG\r\n");
                robot_log_command_argument_error(
                    ROBOT_COMMAND_UNKNOWN,
                    ROBOT_COMMAND_ARGUMENT_TOO_LONG);
            }
        }
    }

    if (s_uart_command_length == 0U) {
        s_uart_command_idle_ticks = 0U;
    } else if (received) {
        s_uart_command_idle_ticks = 0U;
    } else if (++s_uart_command_idle_ticks >= UART_COMMAND_IDLE_TICKS) {
        execute_command();
        s_uart_command_length = 0U;
        s_uart_command_idle_ticks = 0U;
    }
}

static void telemetry_write(void)
{
    line_follower_status_t status;
    uint32_t power_wait_ms;
    char line[640];

    control_loop_get_status(&status);
    power_wait_ms = power_recovery_wait_ms();
    (void)snprintf(line, sizeof(line),
        "H1,RUN=%u,DONE=%u,SAFE=%u,MODE=%s,SEG=%s,CB=%u,SP=%u,"
        "IR=YB8_UART,SLINK=%u,FR=%lu,FE=%lu,"
        "SRDY=%u,WARM=%u,WAIT_MS=%lu,"
        "HI=%02X,BLACK=%02X,N=%u,POS=%ld,ERR=%ld,DE=%ld,LI=%ld,"
        "V=%ld,W=%ld,FF=%ld,LC=%ld,LT=%ld,RT=%ld,LM=%ld,RM=%ld,"
        "LP=%ld,RP=%ld,IMU=%u,CAL=%u,YAW=%ld,YR=%ld,EYR=%ld,"
        "YH=%ld,YC=%ld,DIST_MM=%lu,TIME_MS=%lu,LOST=%u,"
        "DF=%u%u,SF=%u%u,ST=%u/%u,IE=%lu,RXO=%lu,"
        "RST=%s(%lu),PWR_GUARD=%u,PWR_WAIT_MS=%lu\r\n",
        status.running ? 1U : 0U,
        status.completed ? 1U : 0U,
        status.safety_stop ? 1U : 0U,
        mode_name(status.line_mode),
        segment_name(status.track_segment),
        (unsigned int)status.curve_blend_q10,
        (unsigned int)status.speed_scale_q10,
        status.sensor_link_ok ? 1U : 0U,
        (unsigned long)status.sensor_frame_count,
        (unsigned long)status.sensor_frame_error_count,
        status.sensor_start_ready ? 1U : 0U,
        status.sensor_warmup_done ? 1U : 0U,
        (unsigned long)status.sensor_warmup_remaining_ms,
        (unsigned int)status.sensor_high_mask,
        (unsigned int)status.sensor_black_mask,
        (unsigned int)status.sensor_active_count,
        (long)status.line_position,
        (long)status.line_error,
        (long)status.line_derivative,
        (long)status.line_integral,
        (long)status.command_linear_mm_s,
        (long)status.command_angular_mrad_s,
        (long)status.map_feedforward_mrad_s,
        (long)status.line_correction_mrad_s,
        (long)status.left_target_q8,
        (long)status.right_target_q8,
        (long)status.left_measured_q8,
        (long)status.right_measured_q8,
        (long)status.left_pwm,
        (long)status.right_pwm,
        status.imu_used ? 1U : 0U,
        status.imu_bias_ready ? 1U : 0U,
        (long)status.yaw_mrad,
        (long)status.measured_yaw_rate_mrad_s,
        (long)status.encoder_yaw_rate_mrad_s,
        (long)status.heading_error_mrad,
        (long)status.yaw_correction_mm_s,
        (unsigned long)status.lap_distance_mm,
        (unsigned long)status.run_time_ms,
        (unsigned int)status.line_lost_ticks,
        status.left_direction_fault ? 1U : 0U,
        status.right_direction_fault ? 1U : 0U,
        status.left_stall_fault ? 1U : 0U,
        status.right_stall_fault ? 1U : 0U,
        (unsigned int)status.left_stall_ticks,
        (unsigned int)status.right_stall_ticks,
        (unsigned long)status.imu_read_errors,
        (unsigned long)ring_buffer_overflow_count(&s_uart_rx),
        reset_cause_name(s_reset_cause), (unsigned long)s_reset_cause,
        s_bor_recovery_active ? 1U : 0U,
        (unsigned long)power_wait_ms);
    uart_write(line);
}

static void run_data_write(void)
{
    line_follower_status_t status;
    int32_t pwm_base;
    int32_t pwm_adjust_left;
    int32_t pwm_adjust_right;
    static uint8_t auxiliary_divider;
    static char line[RUN_DATA_LINE_BUFFER_SIZE];

    control_loop_get_status(&status);
    pwm_base = (status.left_pwm + status.right_pwm) / 2;
    pwm_adjust_left = status.left_pwm - pwm_base;
    pwm_adjust_right = status.right_pwm - pwm_base;

    (void)snprintf(line, sizeof(line),
        "RUN_DATA,RUN=%u,TIME_MS=%lu,KEY_MODE=%s,H_TASK=%s,"
        "TASK_STATE=%s,MOTOR_CTRL=SPEED_PI,"
        "STABLE_CONTROL_SOURCE=%s,CONTROL_PROFILE=%s,"
        "SPEED_PROFILE=%s,LINE_STEER_SIGN_SOURCE=SHARED_STABLE,"
        "STEER_SIGN_APPLIED=%ld,"
        "PWM_TIMER_PERIOD=%u,KEY1_PWM_MAX=%ld,KEY2_PWM_MAX=%ld,"
        "KEY3_PWM_MAX=%ld,KEY1_PWM_HEADROOM_PERCENT=%u,"
        "MODE=%s,CTRL_MODE=%s,TRACK_PHASE=%s,"
        "LINK=%u,FR=%lu,RAW_BLACK=%02X,BLACK_COUNT=%u,"
        "RAW_POS=%ld,POS=%ld,ERR=%ld,LINE_ERROR_RATE=%ld,"
        "LINE_VALID=%u,LINE_ZONE=%s,EDGE_WARNING=%u,"
        "LINE_OSCILLATION_ACTIVE=%u,LINE_ERROR_SIGN_CHANGE_COUNT=%u,"
        "EDGE_MODE_TOGGLE_COUNT=%u,COMMAND_OSCILLATION_ACTIVE=%u,"
        "COMMAND_OSCILLATION_REASON=%s,CENTER_TARGET_DELTA=%ld,"
        "LINE_CORR_DELTA=%ld,WHEEL_TARGET_DIFF_DELTA=%ld,"
        "CENTER_TARGET_MM_S=%ld,CENTER_ACTUAL_MM_S=%ld,"
        "CURVE_FF_MM_S=%ld,LINE_CORR_SPEED_MM_S=%ld,"
        "WHEEL_TARGET_RAW_L=%ld,WHEEL_TARGET_RAW_R=%ld,"
        "WHEEL_TARGET_SCALE_PERMILLE=%u,INNER_SPEED_LIMIT_ACTIVE=%u,"
        "LEFT_TARGET_MM_S=%ld,RIGHT_TARGET_MM_S=%ld,"
        "LEFT_SPEED_MM_S=%ld,RIGHT_SPEED_MM_S=%ld,"
        "LEFT_SPEED_ERR_MM_S=%ld,RIGHT_SPEED_ERR_MM_S=%ld,"
        "PWM_L=%ld,PWM_R=%ld,LEFT_PWM_FF=%ld,RIGHT_PWM_FF=%ld,"
        "LEFT_PWM_PI=%ld,RIGHT_PWM_PI=%ld,"
        "LEFT_SPEED_SAT=%u,RIGHT_SPEED_SAT=%u,SPEED_SATURATION=%u,"
        "SATURATION_DURATION_MS=%lu,"
        "STEERING_LIMITED_BY_SATURATION=%u,CENTER_SPEED_PRESERVED=%u,"
        "SCHEDULE_PROGRESS_PERMILLE=%ld,SCHEDULE_SPEED_BOOST=%ld,"
        "KEY1_EFFECTIVE_CENTER_TARGET_MM_S=%ld,"
        "KEY1_PROGRESS_ERROR_PERMILLE=%ld,"
        "KEY1_PROGRESS_BOOST_MM_S=%ld,"
        "KEY1_PROGRESS_BOOST_ALLOWED=%u,"
        "KEY1_PROGRESS_BOOST_BLOCK_REASON=%s,"
        "KEY1_CENTER_SPEED_PRIORITY=%u,"
        "KEY1_STEERING_CLAMP_ACTIVE=%u,"
        "KEY1_MIN_INNER_SPEED_APPLIED=%ld,"
        "INNER_LIMIT_SIDE=%s,INNER_LIMIT_VALUE_MM_S=%ld,"
        "INNER_LIMIT_PRESERVED_STEERING=%u,"
        "INNER_LIMIT_STEERING_LOST=%u,"
        "KEY1_BC_CONTROL_ACTIVE=%u,"
        "KEY1_BC_CURVE_FF_RAW=%ld,KEY1_BC_LINE_CORR_RAW=%ld,"
        "KEY1_BC_LINE_CORR_FILTERED=%ld,"
        "KEY1_BC_TOTAL_STEER_RAW=%ld,"
        "KEY1_BC_TOTAL_STEER_LIMITED=%ld,"
        "KEY1_BC_STEER_MIN_ACTIVE=%u,"
        "KEY1_BC_STEER_MAX_ACTIVE=%u,"
        "KEY1_BC_OSCILLATION_ACTIVE=%u,"
        "KEY1_BC_OSC_SIGN_CROSS_COUNT=%u,"
        "KEY1_BC_OSC_HOLD_REMAIN_MS=%lu,"
        "KEY1_BC_CD_STATE=%s,"
        "KEY1_BC_EXIT_BLEND_REMAIN_MM=%lu,"
        "KEY1_CD_REACQUIRE_ACTIVE=%u,"
        "KEY1_CD_REACQUIRE_MS=%lu,"
        "KEY1_CD_CENTER_CONFIRM_MS=%lu,"
        "KEY1_ARC_SECTION=%s,KEY1_ARC_PROGRESS_PERMILLE=%u,"
        "KEY1_ARC_Q1_ACTIVE=%u,"
        "KEY1_ARC_CURVE_FF_RAW=%ld,"
        "KEY1_ARC_LINE_CORR_RAW=%ld,"
        "KEY1_ARC_LINE_CORR_FILTERED=%ld,"
        "KEY1_ARC_TOTAL_STEER_RAW=%ld,"
        "KEY1_ARC_TOTAL_STEER_LIMITED=%ld,"
        "KEY1_ARC_STEER_DIRECTION_PRESERVED=%u,"
        "KEY1_ARC_STEER_MIN_ACTIVE=%u,"
        "KEY1_ARC_STEER_MAX_ACTIVE=%u,"
        "KEY1_ARC_EDGE_STATE=%s,"
        "KEY1_ARC_EDGE_ENTER_MS=%lu,"
        "KEY1_ARC_EDGE_EXIT_MS=%lu,"
        "KEY1_ARC_LINE_UNION_MASK=%02X,"
        "KEY1_ARC_LAST_VALID_AGE_MS=%lu,"
        "KEY1_ARC_LINE_GRACE_ACTIVE=%u,"
        "KEY1_ARC_LINE_GRACE_MS=%lu,"
        "KEY1_PHASE_BASE_SPEED_MM_S=%ld,"
        "KEY1_PHASE_REQUEST_SPEED_MM_S=%ld,"
        "KEY1_SLEWED_CENTER_SPEED_MM_S=%ld,"
        "KEY1_PHASE_SPEED_BLEND_ACTIVE=%u,"
        "KEY1_SPEED_LIMIT_REASON=%s,"
        "KEY1_WHEEL_TARGET_MAX_MM_S=%ld,"
        "KEY1_WHEEL_TARGET_LIMIT_ACTIVE=%u,"
        "KEY1_DA_STATE=%s,KEY1_DA_PENDING_MS=%lu,"
        "KEY1_DA_ACTIVE_MS=%lu,KEY1_DA_SPEED_REQUEST=%ld,"
        "KEY1_DA_SPEED_SLEWED=%ld,KEY1_DA_MIN_APPLIED=%u,"
        "KEY1_DA_STUTTER_DETECTED=%u,KEY1_DA_TARGET_DROP=%ld,"
        "KEY1_A_SEARCH_DETECT_ONLY=%u,KEY1_FINAL_DECEL_ACTIVE=%u,"
        "LOAD_COMP_ACTIVE=%u,LOAD_COMP_DEFICIT_PERMILLE=%ld,"
        "LOAD_COMP_BOOST_MM_S=%ld,CRUISE_SCALE_PERMILLE=%u,"
        "EFFECTIVE_PWM_MAX=%ld,"
        "BEHIND_SCHEDULE=%u,DIST_MM=%lu,LEFT_DIST_MM=%lu,"
        "RIGHT_DIST_MM=%lu,LAP_COUNT=%u,LAP_MS=%lu,"
        "KEY2_DISTANCE_TARGET_MM=%lu,KEY2_DISTANCE_REMAIN_MM=%lu,"
        "KEY2_STOP_TRIGGERED=%u,"
        "TARGET_LAP_MS=%lu,SCORE_DEADLINE_MS=%lu,SCORE_OVERTIME=%u,"
        "SAFETY_TIMEOUT_MS=%lu,A_SEARCH_ACTIVE=%u,"
        "A_SEARCH_ENABLE_MM=%lu,A_SEARCH_SOFT_END_MM=%lu,"
        "A_SEARCH_HARD_END_MM=%lu,A_MARKER_VALID=%u,"
        "MARKER_EVENT_PULSE=%u,MARKER_REARMED=%u,"
        "MARKER_EVENT_COUNT=%u,FINISH_APPROACH=%u,"
        "KEY3_A_MARKER_DETECTED=%u,KEY3_POST_A_REMAIN_MM=%lu,"
        "KEY3_MARKER_DISTANCE_MM=%lu,KEY3_STOP_TARGET_MM=%lu,"
        "KEY1_PREDICTED_A_MARKER_MM=%lu,KEY1_BRAKE_TRIGGER_MM=%lu,"
        "STEER_RESPONSE_OK=%u,STEER_POLARITY_FAULT=%u,"
        "STEER_POLARITY_FAULT_DIAG=%u,"
        "ERROR_MAG_BEFORE=%ld,ERROR_MAG_AFTER=%ld,"
        "KEY1_REQUIRED_AVG_SPEED_MM_S=%lu,"
        "KEY1_MEASURED_MAX_LEFT_SPEED_MM_S=%ld,"
        "KEY1_MEASURED_MAX_RIGHT_SPEED_MM_S=%ld,"
        "KEY1_MEASURED_MAX_CENTER_SPEED_MM_S=%ld,"
        "KEY1_SPEED_CAPABILITY_VALID=%u,"
        "KEY1_SPEED_CAPABILITY_OK=%u,"
        "FINISH_MARKER_MM=%lu,FINISH_STOP_TARGET_MM=%lu,"
        "FINISH_BRAKE_TRIGGER_MM=%lu,FINISH_DISTANCE_REMAIN_MM=%lu,"
        "FINISH_BRAKING=%u,STOP_POSITION_COMPENSATION_MM=%ld,"
        "FINISH_STATE=%s,FINISH_HOLD_MS=%lu,"
        "FINISH_HOLD_REMAIN_MS=%lu,LAP_TIME_LATCHED=%u,"
        "MOTOR_ZERO_CONFIRMED=%u,"
        "FINISH_CONTROL_SOURCE=%s,"
        "KEY3_POST_MARKER_MODE=AB_STRAIGHT_MIDPOINT,"
        "KEY3_A_SEARCH_STATE=%u,KEY3_A_PREBRAKE_STATE=%u,"
        "KEY3_MARKER_VALID_SHARED=%u,"
        "KEY3_STOP_COMPENSATION_MM=%ld,"
        "LOST_MS=%lu,LOST_RECOVERY_DISTANCE_MM=%lu,"
        "LOST_TIMEOUT_LIMIT_MS=%lu,"
        "DIAG=%s,STOP_REASON=%s\r\n",
        status.running ? 1U : 0U,
        (unsigned long)status.run_time_ms,
        key_mode_name(status.key_mode),
        task_mode_name(status.task_mode),
        task_state_name(&status),
        stable_control_source(&status),
        control_profile_name(&status),
        speed_profile_name(&status),
        (long)status.steer_sign_applied,
        (unsigned int)MOTOR_PWM_PERIOD_TICKS,
        (long)KEY1_PWM_MAX_TICKS,
        (long)KEY2_PWM_MAX_TICKS,
        (long)KEY3_PWM_MAX_TICKS,
        (unsigned int)KEY1_PWM_HEADROOM_PERCENT,
        mode_name(status.line_mode),
        run_control_mode_name(&status),
        segment_name(status.track_segment),
        status.sensor_link_ok ? 1U : 0U,
        (unsigned long)status.sensor_frame_count,
        (unsigned int)status.sensor_raw_black_mask,
        (unsigned int)status.sensor_raw_active_count,
        (long)status.sensor_raw_position,
        (long)status.line_position,
        (long)status.line_error,
        (long)status.line_derivative,
        status.line_valid ? 1U : 0U,
        line_zone_name(status.line_zone),
        status.edge_warning ? 1U : 0U,
        status.line_oscillation_active ? 1U : 0U,
        (unsigned int)status.line_error_sign_change_count,
        (unsigned int)status.edge_mode_toggle_count,
        status.command_oscillation_active ? 1U : 0U,
        command_oscillation_reason_name(
            status.command_oscillation_reason),
        (long)status.center_target_delta_mm_s,
        (long)status.line_correction_delta_mm_s,
        (long)status.wheel_target_diff_delta_mm_s,
        (long)status.center_target_mm_s,
        (long)status.center_actual_mm_s,
        (long)status.curve_feedforward_mm_s,
        (long)status.line_correction_speed_mm_s,
        (long)status.wheel_target_raw_left_mm_s,
        (long)status.wheel_target_raw_right_mm_s,
        (unsigned int)status.wheel_target_scale_permille,
        status.inner_speed_limit_active ? 1U : 0U,
        (long)status.left_target_mm_s,
        (long)status.right_target_mm_s,
        (long)status.left_speed_mm_s,
        (long)status.right_speed_mm_s,
        (long)status.left_speed_error_mm_s,
        (long)status.right_speed_error_mm_s,
        (long)status.left_pwm,
        (long)status.right_pwm,
        (long)status.left_pwm_feedforward,
        (long)status.right_pwm_feedforward,
        (long)status.left_pwm_pi,
        (long)status.right_pwm_pi,
        status.left_speed_saturated ? 1U : 0U,
        status.right_speed_saturated ? 1U : 0U,
        (status.left_speed_saturated || status.right_speed_saturated) ? 1U : 0U,
        (unsigned long)status.saturation_duration_ms,
        status.steering_limited_by_saturation ? 1U : 0U,
        status.center_speed_preserved ? 1U : 0U,
        (long)status.schedule_progress_permille,
        (long)status.schedule_speed_boost_mm_s,
        (long)status.key1_effective_center_target_mm_s,
        (long)status.key1_progress_error_permille,
        (long)status.schedule_speed_boost_mm_s,
        status.key1_progress_boost_allowed ? 1U : 0U,
        key1_boost_block_reason_name(
            status.key1_progress_boost_block_reason),
        status.key1_center_speed_priority ? 1U : 0U,
        status.key1_steering_clamp_active ? 1U : 0U,
        (long)status.key1_min_inner_speed_applied_mm_s,
        inner_limit_side_name(status.inner_limit_side),
        (long)status.inner_limit_value_mm_s,
        status.inner_limit_preserved_steering ? 1U : 0U,
        status.inner_limit_steering_lost ? 1U : 0U,
        status.key1_bc_control_active ? 1U : 0U,
        (long)status.key1_bc_curve_ff_raw_mm_s,
        (long)status.key1_bc_line_corr_raw_mm_s,
        (long)status.key1_bc_line_corr_filtered_mm_s,
        (long)status.key1_bc_total_steer_raw_mm_s,
        (long)status.key1_bc_total_steer_limited_mm_s,
        status.key1_bc_steer_min_active ? 1U : 0U,
        status.key1_bc_steer_max_active ? 1U : 0U,
        status.key1_bc_oscillation_active ? 1U : 0U,
        (unsigned int)status.key1_bc_osc_sign_cross_count,
        (unsigned long)status.key1_bc_osc_hold_remaining_ms,
        key1_bc_cd_state_name(status.key1_bc_cd_state),
        (unsigned long)status.key1_bc_exit_blend_remaining_mm,
        status.key1_cd_reacquire_active ? 1U : 0U,
        (unsigned long)status.key1_cd_reacquire_ms,
        (unsigned long)status.key1_cd_center_confirm_ms,
        key1_arc_section_name(status.key1_arc_section),
        (unsigned int)status.key1_arc_progress_permille,
        status.key1_arc_q1_active ? 1U : 0U,
        (long)status.key1_arc_curve_ff_raw_mm_s,
        (long)status.key1_arc_line_corr_raw_mm_s,
        (long)status.key1_arc_line_corr_filtered_mm_s,
        (long)status.key1_arc_total_steer_raw_mm_s,
        (long)status.key1_arc_total_steer_limited_mm_s,
        status.key1_arc_steer_direction_preserved ? 1U : 0U,
        status.key1_arc_steer_min_active ? 1U : 0U,
        status.key1_arc_steer_max_active ? 1U : 0U,
        key1_arc_edge_state_name(status.key1_arc_edge_state),
        (unsigned long)status.key1_arc_edge_enter_ms,
        (unsigned long)status.key1_arc_edge_exit_ms,
        (unsigned int)status.key1_arc_line_union_mask,
        (unsigned long)status.key1_arc_last_valid_age_ms,
        status.key1_arc_line_grace_active ? 1U : 0U,
        (unsigned long)status.key1_arc_line_grace_ms,
        (long)status.key1_phase_base_speed_mm_s,
        (long)status.key1_phase_request_speed_mm_s,
        (long)status.key1_slewed_center_speed_mm_s,
        status.key1_phase_speed_blend_active ? 1U : 0U,
        key1_speed_limit_reason_name(
            status.key1_speed_limit_reason),
        (long)status.key1_wheel_target_max_mm_s,
        status.key1_wheel_target_limit_active ? 1U : 0U,
        key1_da_speed_state_name(status.key1_da_speed_state),
        (unsigned long)status.key1_da_pending_ms,
        (unsigned long)status.key1_da_active_ms,
        (long)status.key1_da_speed_request_mm_s,
        (long)status.key1_da_speed_slewed_mm_s,
        status.key1_da_min_speed_applied ? 1U : 0U,
        status.key1_da_stutter_detected ? 1U : 0U,
        (long)status.key1_da_target_drop_mm_s,
        status.key1_a_search_detect_only ? 1U : 0U,
        status.key1_final_decel_active ? 1U : 0U,
        status.load_comp_active ? 1U : 0U,
        (long)status.load_comp_deficit_permille,
        (long)status.load_comp_boost_mm_s,
        (unsigned int)status.cruise_scale_permille,
        (long)status.effective_pwm_max_ticks,
        status.behind_schedule ? 1U : 0U,
        (unsigned long)status.lap_distance_mm,
        (unsigned long)status.left_distance_mm,
        (unsigned long)status.right_distance_mm,
        (unsigned int)status.lap_count,
        (unsigned long)status.lap_time_ms,
        (unsigned long)status.key2_distance_target_mm,
        (unsigned long)status.key2_distance_remaining_mm,
        status.key2_stop_triggered ? 1U : 0U,
        (unsigned long)status.target_lap_ms,
        (unsigned long)status.score_deadline_ms,
        status.score_overtime ? 1U : 0U,
        (unsigned long)status.safety_timeout_ms,
        status.a_search_active ? 1U : 0U,
        (unsigned long)status.a_search_enable_mm,
        (unsigned long)status.a_search_soft_end_mm,
        (unsigned long)status.a_search_hard_end_mm,
        status.a_marker_valid ? 1U : 0U,
        status.marker_event_pulse ? 1U : 0U,
        status.marker_rearmed ? 1U : 0U,
        (unsigned int)status.marker_event_count,
        status.finish_approach ? 1U : 0U,
        status.key3_a_marker_detected ? 1U : 0U,
        (unsigned long)status.key3_post_a_remaining_mm,
        (unsigned long)status.key3_marker_distance_mm,
        (unsigned long)status.key3_stop_target_mm,
        (unsigned long)status.key1_predicted_a_marker_mm,
        (unsigned long)status.key1_brake_trigger_mm,
        status.steer_response_ok ? 1U : 0U,
        status.steer_polarity_fault ? 1U : 0U,
        status.steer_polarity_fault ? 1U : 0U,
        (long)status.steer_error_magnitude_before,
        (long)status.steer_error_magnitude_after,
        (unsigned long)status.key1_required_avg_speed_mm_s,
        (long)status.key1_measured_max_left_speed_mm_s,
        (long)status.key1_measured_max_right_speed_mm_s,
        (long)status.key1_measured_max_center_speed_mm_s,
        status.key1_speed_capability_valid ? 1U : 0U,
        status.key1_speed_capability_ok ? 1U : 0U,
        (unsigned long)status.finish_marker_mm,
        (unsigned long)status.finish_stop_target_mm,
        (unsigned long)status.finish_brake_trigger_mm,
        (unsigned long)status.finish_distance_remaining_mm,
        status.finish_braking ? 1U : 0U,
        (long)status.stop_position_compensation_mm,
        finish_state_name(status.finish_stop_state),
        (unsigned long)status.finish_hold_ms,
        (unsigned long)status.finish_hold_remaining_ms,
        status.lap_time_latched ? 1U : 0U,
        status.motor_zero_confirmed ? 1U : 0U,
        ((status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) ||
         (status.task_mode == H_TASK_KEY3_STABLE_FULL_LAP)) ?
            "KEY1_SHARED" : "N/A",
        ((status.task_mode == H_TASK_KEY3_STABLE_FULL_LAP) &&
         status.a_search_active) ? 1U : 0U,
        ((status.task_mode == H_TASK_KEY3_STABLE_FULL_LAP) &&
         (status.finish_stop_state == FINISH_STOP_A_PREBRAKE)) ?
            1U : 0U,
        ((status.task_mode == H_TASK_KEY3_STABLE_FULL_LAP) &&
         status.a_marker_valid) ? 1U : 0U,
        (status.task_mode == H_TASK_KEY3_STABLE_FULL_LAP) ?
            (long)status.stop_position_compensation_mm : 0L,
        (unsigned long)status.line_lost_ms,
        (unsigned long)status.lost_recovery_distance_mm,
        (unsigned long)status.lost_timeout_limit_ms,
        (status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) ?
            (!status.key1_speed_capability_valid ?
             "PENDING" :
             (status.key1_speed_capability_ok ?
              "OK" : "HARDWARE_SPEED_LIMIT")) : "N/A",
        stop_reason_name(status.stop_reason));
    uart_write(line);

    if (auxiliary_divider < RUN_AUX_TELEMETRY_DIVIDER) {
        auxiliary_divider++;
    }
    if ((auxiliary_divider < RUN_AUX_TELEMETRY_DIVIDER) &&
        status.running) {
        return;
    }
    auxiliary_divider = 0U;

    (void)snprintf(line, sizeof(line),
        "RUN_AUX,TIME_MS=%lu,DIST_MM=%lu,"
        "RUN_PROFILE=%s,LOST_RECOVERY_DIR=%s,"
        "S1=%u,S2=%u,S3=%u,S4=%u,S5=%u,S6=%u,S7=%u,S8=%u,"
        "PWM_ADJ_L=%ld,PWM_ADJ_R=%ld,"
        "TRIM_L=%ld,TRIM_R=%ld,PWM_PRE_LIMIT_L=%ld,"
        "PWM_PRE_LIMIT_R=%ld,PWM_OUT_LIMIT=%ld,"
        "START_STATE=%s,START_ACCEPT=%u,START_REASON=%s,"
        "MARKER_RAW_MASK=%02X,MARKER_UNION_MASK=%02X,"
        "MARKER_PEAK_COUNT=%u,MARKER_LEFT_SEEN=%u,"
        "MARKER_CENTER_SEEN=%u,MARKER_RIGHT_SEEN=%u,"
        "FINISH_CANDIDATE=%u,FINISH_CONFIRM_MS=%lu,"
        "MARKER_EVENT_DISTANCE_MM=%lu,"
        "MARKER_LEVEL=%u,MARKER_LATCHED=%u,"
        "AB_TARGET_MM=%lu,AB_MS=%lu,AB_PASSED=%u,"
        "KEY2_STOP_DISTANCE_MM=%lu,"
        "ENCODER_DIFF_MM=%ld,ENCODER_DIFF_WARN=%u,"
        "BALL_TARGET=%s,BALL_ERROR_MM=%s,"
        "BALL_SPEED_LIMIT_ACTIVE=%u,"
        "KEY1_FAST_A_SEARCH_ACTIVE=%u,"
        "KEY1_FINISH_DECEL_STAGE=%s,"
        "KEY1_FINISH_ENTRY_TARGET_SPEED_MM_S=%ld,"
        "KEY1_FINISH_ENTRY_ACTUAL_SPEED_MM_S=%ld,"
        "KEY1_FINISH_ENTRY_SPEED_OK=%u,"
        "KEY1_FINISH_SPEED_GOVERNOR_ACTIVE=%u,"
        "KEY2_B_CROSS_LATCHED=%u,"
        "KEY2_B_CROSS_DISTANCE_MM=%lu,KEY2_B_CROSS_MS=%lu,"
        "KEY2_POST_B_PASS_ACTIVE=%u,"
        "KEY2_POST_B_PASS_TARGET_MM=%lu,"
        "KEY2_POST_B_PASS_TRAVEL_MM=%lu,"
        "KEY2_POST_B_PASS_REMAIN_MM=%lu,"
        "KEY2_FINAL_STOP_DISTANCE_MM=%lu,"
        "KEY2_FINAL_STOP_MS=%lu,"
        "KEY2_BC_MID_TARGET_DISTANCE_MM=%lu,"
        "KEY2_BC_PROGRESS_PERMILLE=%u,"
        "KEY2_BC_MID_REMAIN_MM=%lu,"
        "KEY2_BC_MID_DECEL_ACTIVE=%u,"
        "KEY3_A_CROSS_LATCHED=%u,"
        "KEY3_A_CROSS_DISTANCE_MM=%lu,KEY3_A_CROSS_MS=%lu,"
        "KEY3_POST_A_PASS_ACTIVE=%u,"
        "KEY3_POST_A_PASS_TARGET_MM=%lu,"
        "KEY3_POST_A_PASS_TRAVEL_MM=%lu,"
        "KEY3_POST_A_PASS_REMAIN_MM=%lu,"
        "KEY3_FINAL_STOP_DISTANCE_MM=%lu,"
        "KEY3_FINAL_STOP_MS=%lu,"
        "KEY3_AB_MID_TARGET_MM=%lu,"
        "KEY3_AB_MID_REMAIN_MM=%lu,"
        "KEY3_AB_MID_DECEL_ACTIVE=%u,"
        "KEY3_POST_A_SPEED_TRANSITION_ACTIVE=%u,"
        "KEY3_POST_A_ENTRY_TARGET_MM_S=%ld,"
        "KEY3_POST_A_ENTRY_ACTUAL_MM_S=%ld,"
        "KEY3_POST_A_REQUEST_SPEED_MM_S=%ld,"
        "KEY3_POST_A_SLEWED_SPEED_MM_S=%ld,"
        "KEY3_POST_A_SPEED_DELTA_PER_TICK=%ld,"
        "KEY3_POST_A_ACCEL_LIMIT_ACTIVE=%u,"
        "KEY3_POST_A_CURVE_FF_BLEND_ACTIVE=%u,"
        "KEY3_POST_A_CURVE_FF_BLEND_REMAIN_MS=%lu,"
        "KEY1_GEOMETRY_B_MM=%lu,KEY1_GEOMETRY_C_MM=%lu,"
        "KEY1_GEOMETRY_D_MM=%lu,KEY1_GEOMETRY_A_MM=%lu,"
        "KEY1_PHASE_GATE_STATE=%s,KEY1_PHASE_ARMED=%u,"
        "KEY1_PHASE_CONFIRMING=%u,KEY1_PHASE_CONFIRM_MS=%lu,"
        "KEY1_PHASE_FORCE_ACTIVE=%u,"
        "KEY1_PHASE_ENTRY_OFFSET_MM=%ld,"
        "KEY1_BC_PROGRESS_CAL_PERMILLE=%u,"
        "KEY1_DA_PROGRESS_CAL_PERMILLE=%u,"
        "KEY1_TRACK_GEOMETRY_PHASE=%s,"
        "KEY1_FINISH_DETECTION_PHASE=%u,"
        "KEY1_SPEED_REDUCTION_SOURCE=%s,"
        "KEY1_PHASE_ENTRY_BLEND_REMAIN_MM=%lu,"
        "STABLE_START_STATE=%s,"
        "STABLE_START_LINE_CONFIRM_MS=%lu,"
        "STABLE_START_STEER_LIMIT_MM_S=%ld,"
        "STABLE_START_STEER_SCALE_PERMILLE=%u,"
        "STABLE_START_SYNC_ERROR_MM_S=%ld,"
        "STABLE_START_SYNC_CORR_MM_S=%ld,"
        "STABLE_START_MIN_WHEEL_APPLIED=%u,"
        "STABLE_START_COMPLETE=%u,"
        "POST_PASS_SPEED_TARGET_MM_S=%ld,"
        "POST_PASS_TIMEOUT_REMAIN_MS=%lu,"
        "POST_PASS_TIMEOUT=%u,POST_PASS_ENCODER_STALL=%u,"
        "KEY1_FINISH_STATE=%s,"
        "KEY1_MARKER_SEARCH_ACTIVE=%u,"
        "KEY1_MARKER_CANDIDATE_ACTIVE=%u,"
        "KEY1_MARKER_CANDIDATE_MS=%lu,"
        "KEY1_MARKER_CANDIDATE_TRAVEL_MM=%lu,"
        "KEY1_MARKER_PEAK_COUNT=%u,"
        "KEY1_MARKER_SPAN_VALID=%u,"
        "KEY1_MARKER_DISTANCE_GATE_OK=%u,"
        "KEY1_MARKER_STRONG_CONFIRM=%u,"
        "KEY1_A_MARKER_CONFIRMED=%u,"
        "KEY1_STOP_SOURCE=%s,"
        "KEY1_CONFIRMED_MARKER_MM=%lu,"
        "KEY1_MARKER_TO_STOP_OFFSET_MM=%lu,"
        "KEY1_ACTUAL_STOP_TARGET_MM=%lu,"
        "KEY1_STOP_IMMEDIATE_AFTER_CONFIRM=%u,"
        "KEY1_FINAL_PARALLEL_ALIGN_ACTIVE=%u,"
        "KEY1_FINAL_PARALLEL_ALIGN_DELTA_MM_S=%ld,"
        "KEY1_FINAL_ALIGN_LEFT_ADD_MM_S=%ld,"
        "KEY1_FINAL_ALIGN_RIGHT_SUB_MM_S=%ld,"
        "KEY1_FINAL_ALIGN_BLOCK_REASON=%s,"
        "KEY1_MARKER_CRAWL_ACTIVE=%u,"
        "KEY1_MARKER_CRAWL_SPEED_MM_S=%ld,"
        "KEY2_AB_NORMAL_SPEED_MM_S=%ld,"
        "KEY2_PWM_MAX_EFFECTIVE=%ld,"
        "KEY2_PWM_LIMIT_ACTIVE=%u,"
        "KEY3_CRUISE_SCALE_PERMILLE=%u,"
        "KEY3_BASE_CENTER_SPEED_MM_S=%ld,"
        "KEY3_SCALED_CENTER_SPEED_MM_S=%ld,"
        "KEY3_TARGET_LAP_MS=%lu,"
        "KEY1_FINISH_SPEED_STATE=%s,"
        "KEY1_FINISH_REQUEST_SPEED_MM_S=%ld,"
        "KEY1_FINISH_ACTUAL_SPEED_MM_S=%ld,"
        "KEY1_CRAWL_PI_L=%ld,KEY1_CRAWL_PI_R=%ld,"
        "KEY1_CRAWL_PI_CLAMP_ACTIVE=%u,"
        "KEY1_CRAWL_STALL_ACTIVE=%u,KEY1_CRAWL_STALL_MS=%lu,"
        "KEY1_CRAWL_BREAKAWAY_ACTIVE=%u,KEY1_CRAWL_PWM_FF_MIN=%ld,"
        "KEY1_MARKER_CLASS=%s,"
        "KEY1_MARKER_REQUIRED_CONFIRM_MS=%lu,"
        "KEY1_MARKER_CONFIRM_MS=%lu,"
        "KEY1_START_HEADING_MDEG=%ld,"
        "KEY1_CURRENT_HEADING_MDEG=%ld,"
        "KEY1_HEADING_ERROR_MDEG=%ld,KEY1_GYRO_Z_MDPS=%ld,"
        "KEY1_ENCODER_HEADING_MDEG=%ld,"
        "KEY1_HEADING_BLEND_PERMILLE=%u,"
        "KEY1_HEADING_CORR_MM_S=%ld,"
        "KEY1_HEADING_ALIGN_ACTIVE=%u,KEY1_HEADING_ALIGN_OK=%u,"
        "KEY1_FINAL_ALIGN_ACTIVE=%u,KEY1_FINAL_ALIGN_MS=%lu,"
        "KEY1_FINAL_ALIGN_EXTRA_MM=%lu,"
        "KEY1_HEADING_ALIGN_UNAVAILABLE=%u,"
        "BUTTON_TO_MOTION_MS=%lu,MOTION_START_TIMESTAMP_MS=%lu,"
        "SCORE_EVENT_TIMESTAMP_MS=%lu,SCORE_ELAPSED_MS=%lu,"
        "FINAL_STOP_ELAPSED_MS=%lu,DISPLAY_SCORE_MS=%lu,"
        "KEY1_FINAL_STOP_ELAPSED_MS=%lu,"
        "KEY2_FINAL_STOP_ELAPSED_MS=%lu,"
        "KEY3_FINAL_STOP_ELAPSED_MS=%lu,"
        "DISPLAY_SOURCE=%s,"
        "MOTOR_ZERO_CONFIRMED=%u\r\n",
        (unsigned long)status.run_time_ms,
        (unsigned long)status.lap_distance_mm,
        run_profile_name(status.run_profile),
        lost_direction_name(status.lost_recovery_direction),
        (unsigned int)((status.sensor_high_mask >> 0U) & 1U),
        (unsigned int)((status.sensor_high_mask >> 1U) & 1U),
        (unsigned int)((status.sensor_high_mask >> 2U) & 1U),
        (unsigned int)((status.sensor_high_mask >> 3U) & 1U),
        (unsigned int)((status.sensor_high_mask >> 4U) & 1U),
        (unsigned int)((status.sensor_high_mask >> 5U) & 1U),
        (unsigned int)((status.sensor_high_mask >> 6U) & 1U),
        (unsigned int)((status.sensor_high_mask >> 7U) & 1U),
        (long)pwm_adjust_left,
        (long)pwm_adjust_right,
        (long)status.left_trim_pwm,
        (long)status.right_trim_pwm,
        (long)status.left_pre_limit_pwm,
        (long)status.right_pre_limit_pwm,
        (long)status.output_limit_pwm,
        start_state_name(status.start_state),
        status.start_accept ? 1U : 0U,
        start_reason_name(status.start_reason),
        (unsigned int)status.sensor_raw_black_mask,
        (unsigned int)status.marker_union_mask,
        (unsigned int)status.marker_peak_count,
        status.marker_left_seen ? 1U : 0U,
        status.marker_center_seen ? 1U : 0U,
        status.marker_right_seen ? 1U : 0U,
        status.finish_candidate ? 1U : 0U,
        (unsigned long)status.finish_confirm_ms,
        (unsigned long)status.marker_event_distance_mm,
        status.marker_level ? 1U : 0U,
        status.marker_latched ? 1U : 0U,
        (unsigned long)status.ab_target_mm,
        (unsigned long)status.ab_time_ms,
        status.ab_passed ? 1U : 0U,
        (unsigned long)status.key2_distance_target_mm,
        (long)status.encoder_diff_mm,
        status.encoder_diff_warn ? 1U : 0U,
        status.ball_target_preserved ?
            "EXTERNAL_PRESERVED" :
            ((status.task_mode == H_TASK_KEY2_STABLE_AB) ?
             "CENTER_EXTERNAL" : "EXTERNAL"),
        status.ball_feedback_available ? "0" : "NA",
        status.ball_speed_limit_active ? 1U : 0U,
        status.key1_fast_a_search_active ? 1U : 0U,
        key1_finish_decel_stage_name(
            status.key1_finish_decel_stage),
        (long)status.key1_finish_entry_target_speed_mm_s,
        (long)status.key1_finish_entry_actual_speed_mm_s,
        status.key1_finish_entry_speed_ok ? 1U : 0U,
        status.key1_finish_speed_governor_active ? 1U : 0U,
        status.key2_b_cross_latched ? 1U : 0U,
        (unsigned long)status.key2_b_cross_distance_mm,
        (unsigned long)status.key2_b_cross_ms,
        status.key2_post_b_pass_active ? 1U : 0U,
        (unsigned long)status.key2_post_b_pass_target_mm,
        (unsigned long)status.key2_post_b_pass_travel_mm,
        (unsigned long)status.key2_post_b_pass_remaining_mm,
        (unsigned long)status.key2_final_stop_distance_mm,
        (unsigned long)status.key2_final_stop_ms,
        (unsigned long)status.key2_bc_mid_target_distance_mm,
        (unsigned int)status.key2_bc_progress_permille,
        (unsigned long)status.key2_bc_mid_remaining_mm,
        status.key2_bc_mid_decel_active ? 1U : 0U,
        status.key3_a_cross_latched ? 1U : 0U,
        (unsigned long)status.key3_a_cross_distance_mm,
        (unsigned long)status.key3_a_cross_ms,
        status.key3_post_a_pass_active ? 1U : 0U,
        (unsigned long)status.key3_post_a_pass_target_mm,
        (unsigned long)status.key3_post_a_pass_travel_mm,
        (unsigned long)status.key3_post_a_pass_remaining_mm,
        (unsigned long)status.key3_final_stop_distance_mm,
        (unsigned long)status.key3_final_stop_ms,
        (unsigned long)status.key3_ab_mid_target_mm,
        (unsigned long)status.key3_ab_mid_remaining_mm,
        status.key3_ab_mid_decel_active ? 1U : 0U,
        status.key3_post_a_speed_transition_active ? 1U : 0U,
        (long)status.key3_post_a_entry_target_mm_s,
        (long)status.key3_post_a_entry_actual_mm_s,
        (long)status.key3_post_a_request_speed_mm_s,
        (long)status.key3_post_a_slewed_speed_mm_s,
        (long)status.key3_post_a_speed_delta_per_tick,
        status.key3_post_a_accel_limit_active ? 1U : 0U,
        status.key3_post_a_curve_ff_blend_active ? 1U : 0U,
        (unsigned long)
            status.key3_post_a_curve_ff_blend_remaining_ms,
        (unsigned long)status.key1_geometry_b_mm,
        (unsigned long)status.key1_geometry_c_mm,
        (unsigned long)status.key1_geometry_d_mm,
        (unsigned long)status.key1_geometry_a_mm,
        key1_phase_gate_state_name(
            status.key1_phase_gate_state),
        status.key1_phase_armed ? 1U : 0U,
        status.key1_phase_confirming ? 1U : 0U,
        (unsigned long)status.key1_phase_confirm_ms,
        status.key1_phase_force_active ? 1U : 0U,
        (long)status.key1_phase_entry_offset_mm,
        (unsigned int)status.key1_bc_progress_cal_permille,
        (unsigned int)status.key1_da_progress_cal_permille,
        segment_name(status.key1_track_geometry_phase),
        status.key1_finish_detection_phase ? 1U : 0U,
        key1_speed_reduction_source_name(
            status.key1_speed_reduction_source),
        (unsigned long)
            status.key1_phase_entry_blend_remaining_mm,
        stable_start_state_name(status.stable_start_state),
        (unsigned long)status.stable_start_line_confirm_ms,
        (long)status.stable_start_steer_limit_mm_s,
        (unsigned int)
            status.stable_start_steer_scale_permille,
        (long)status.stable_start_sync_error_mm_s,
        (long)status.stable_start_sync_corr_mm_s,
        status.stable_start_min_wheel_applied ? 1U : 0U,
        status.stable_start_complete ? 1U : 0U,
        (long)status.post_pass_speed_target_mm_s,
        (unsigned long)status.post_pass_timeout_remaining_ms,
        status.post_pass_timeout ? 1U : 0U,
        status.post_pass_encoder_stall ? 1U : 0U,
        key1_finish_state_name(status.key1_finish_state),
        status.key1_marker_search_active ? 1U : 0U,
        status.key1_marker_candidate_active ? 1U : 0U,
        (unsigned long)status.key1_marker_candidate_ms,
        (unsigned long)status.key1_marker_candidate_travel_mm,
        (unsigned int)status.key1_marker_peak_count,
        status.key1_marker_span_valid ? 1U : 0U,
        status.key1_marker_distance_gate_ok ? 1U : 0U,
        status.key1_marker_strong_confirm ? 1U : 0U,
        status.key1_a_marker_confirmed ? 1U : 0U,
        key1_stop_source_name(status.key1_stop_source),
        (unsigned long)status.key1_confirmed_marker_mm,
        (unsigned long)status.key1_marker_to_stop_offset_mm,
        (unsigned long)status.key1_actual_stop_target_mm,
        status.key1_stop_immediate_after_confirm ? 1U : 0U,
        status.key1_final_parallel_align_active ? 1U : 0U,
        (long)status.key1_final_parallel_align_delta_mm_s,
        (long)status.key1_final_align_left_add_mm_s,
        (long)status.key1_final_align_right_sub_mm_s,
        key1_final_align_block_reason_name(
            status.key1_final_align_block_reason),
        status.key1_marker_crawl_active ? 1U : 0U,
        (long)status.key1_marker_crawl_speed_mm_s,
        (long)status.key2_ab_normal_speed_mm_s,
        (long)status.key2_pwm_max_effective,
        status.key2_pwm_limit_active ? 1U : 0U,
        (unsigned int)status.cruise_scale_permille,
        (long)status.key3_base_center_speed_mm_s,
        (long)status.key3_scaled_center_speed_mm_s,
        (unsigned long)status.target_lap_ms,
        key1_finish_speed_state_name(
            status.key1_finish_speed_state),
        (long)status.key1_finish_request_speed_mm_s,
        (long)status.key1_finish_actual_speed_mm_s,
        (long)status.key1_crawl_pi_l,
        (long)status.key1_crawl_pi_r,
        status.key1_crawl_pi_clamp_active ? 1U : 0U,
        status.key1_crawl_stall_active ? 1U : 0U,
        (unsigned long)status.key1_crawl_stall_ms,
        status.key1_crawl_breakaway_active ? 1U : 0U,
        (long)status.key1_crawl_pwm_ff_min,
        key1_marker_class_name(status.key1_marker_class),
        (unsigned long)status.key1_marker_required_confirm_ms,
        (unsigned long)status.key1_marker_candidate_ms,
        (long)status.key1_start_heading_mdeg,
        (long)status.key1_current_heading_mdeg,
        (long)status.key1_heading_error_mdeg,
        (long)status.key1_gyro_z_mdps,
        (long)status.key1_encoder_heading_mdeg,
        (unsigned int)status.key1_heading_blend_permille,
        (long)status.key1_heading_corr_mm_s,
        status.key1_heading_align_active ? 1U : 0U,
        status.key1_heading_align_ok ? 1U : 0U,
        status.key1_final_align_active ? 1U : 0U,
        (unsigned long)status.key1_final_align_ms,
        (unsigned long)status.key1_final_align_extra_mm,
        status.key1_heading_align_unavailable ? 1U : 0U,
        (unsigned long)status.button_to_motion_ms,
        (unsigned long)status.motion_start_timestamp_ms,
        (unsigned long)status.score_event_timestamp_ms,
        (unsigned long)status.score_elapsed_ms,
        (unsigned long)status.final_stop_elapsed_ms,
        (unsigned long)status.display_score_ms,
        (unsigned long)
            ((status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) ?
             status.final_stop_elapsed_ms : 0U),
        (unsigned long)
            ((status.task_mode == H_TASK_KEY2_STABLE_AB) ?
             status.final_stop_elapsed_ms : 0U),
        (unsigned long)
            ((status.task_mode == H_TASK_KEY3_STABLE_FULL_LAP) ?
             status.final_stop_elapsed_ms : 0U),
        display_source_name(status.display_source),
        status.motor_zero_confirmed ? 1U : 0U);
    uart_write(line);
}

static void service_run_stream(void)
{
    line_follower_status_t status;

    control_loop_get_status(&status);
    if (status.running && !s_run_stream_active) {
        s_run_stream_active = true;
        uart_write(
            "DATA,AUTO=ON,RATE=5HZ,TYPE=RUN_DATA,"
            "RAW=RAW_HI+S1..S8,PWM=PWM_L+PWM_R+PWM_ADJ_L+PWM_ADJ_R\r\n");
        run_data_write();
    } else if (!status.running && s_run_stream_active) {
        run_data_write();
        s_run_stream_active = false;
        uart_write("DATA,AUTO=OFF,REASON=RUN_STOPPED\r\n");
    }
}

static void service_imu(void)
{
    icm42688_sample_t sample;

    if (!control_loop_take_imu_sample_due()) {
        return;
    }
    if (s_imu_initialized && icm42688_service_gyro_z() &&
        icm42688_take_sample(&sample)) {
        control_loop_set_imu_sample(sample.gyro_z_mdps,
                                    sample.calibrated);
    } else {
        control_loop_invalidate_imu_sample();
    }
}

static void refresh_oled(void)
{
    line_follower_status_t status;

    uint32_t refresh_ticks;
    bool score_dirty;

    control_loop_get_status(&status);
    refresh_ticks = status.score_event_latched ?
        OLED_SCORE_REFRESH_PERIOD_TICKS :
        OLED_NORMAL_REFRESH_PERIOD_TICKS;
    score_dirty = status.score_event_latched &&
        (status.display_score_ms != s_last_oled_score_ms);
    if (!score_dirty &&
        ((uint32_t)(status.control_ticks - s_last_oled_tick) <
         refresh_ticks)) {
        return;
    }
    s_last_oled_tick = status.control_ticks;
    s_last_oled_score_ms = status.display_score_ms;
    oled_ssd1306_update_status(status.display_score_ms,
                               status.lap_distance_mm,
                               status.running,
                               status.completed,
                               status.safety_stop,
                               oled_task_number(&status),
                               oled_result_text(&status));
}

/* 应用层初始化入口；reset_cause 表示芯片本次启动前记录的硬件复位原因。 */
void app_init(uint32_t reset_cause)
{
    /* 保存初始化阶段读取到的 IMU 样本，供控制环建立初始姿态数据。 */
    icm42688_sample_t sample;
    /* 记录 OLED 初始化是否成功，用于稍后的串口启动诊断。 */
    bool oled_ready;
    /* 存放复位原因的格式化文本。 */
    char reset_text[64];
    /* 存放电源保护及电机安全状态的格式化文本。 */
    char power_text[160];
    char pwm_text[192];

    /* 将静态存储区绑定到串口接收环形缓冲区，并清空缓冲区读写状态。 */
    ring_buffer_init(&s_uart_rx, s_uart_rx_storage,
                     (uint16_t)sizeof(s_uart_rx_storage));
    /* 初始化日志模块，使后续启动过程可以记录诊断事件。 */
    log_init();
    /* 清零当前已接收的串口命令长度，表示命令缓冲区为空。 */
    s_uart_command_length = 0U;
    /* 清零命令空闲计数，重新开始统计串口命令的接收间隔。 */
    s_uart_command_idle_ticks = 0U;
    /* 默认关闭连续遥测数据流，避免上电后串口持续刷屏。 */
    s_stream_enabled = false;
    s_run_stream_active = false;
    /* 清零 OLED 上次刷新时刻，使显示刷新计时从本次启动开始。 */
    s_last_oled_tick = 0U;
    s_last_oled_score_ms = UINT32_MAX;
    /* 将当前电机测试模式复位为“无测试”。 */
    s_motor_test_mode = ROBOT_MOTOR_TEST_NONE;
    /* 清除尚未执行的电机测试请求。 */
    s_motor_test_pending_mode = ROBOT_MOTOR_TEST_NONE;
    /* 清零电机测试开始时刻。 */
    s_motor_test_start_tick = 0U;
    /* 清零电机测试上次处理时刻。 */
    s_motor_test_last_tick = 0U;
    /* 将电机测试 PWM 指令清零，确保不会继承旧的测试输出。 */
    s_motor_test_pwm = 0;
    /* 保存系统传入的复位原因，供运行期状态查询和诊断使用。 */
    s_reset_cause = reset_cause;
    /* 判断本次启动是否由电源跌落导致的欠压复位（BOR）。 */
    s_bor_recovery_active =
        ((DL_SYSCTL_RESET_CAUSE)reset_cause ==
         DL_SYSCTL_RESET_CAUSE_BOR_SUPPLY_FAILURE);
    /* 若发生欠压复位，则设置电源恢复保护截止时刻；否则不启用等待。 */
    s_bor_recovery_deadline_tick = s_bor_recovery_active ?
        BOR_RECOVERY_GUARD_TICKS : 0U;

    /* 初始化电机驱动，并保持驱动处于其安全初始状态。 */
    motor_driver_init();
    /* 初始化运动控制器及其速度、方向和安全控制状态。 */
    motion_controller_init();
    /* 初始化左右轮编码器及其计数状态。 */
    encoder_init();
    /* 初始化八路红外传感器的 UART1 接收、帧解析和滤波状态。 */
    yahboom_ir8_sensor_init();

    /* 初始化 ICM42688，并保存器件是否成功就绪。 */
    s_imu_initialized = icm42688_init();
    /* 只有 IMU 初始化成功后，才进行陀螺仪零偏校准。 */
    if (s_imu_initialized) {
        /* 用指定数量的静止样本校准陀螺仪，并以校准结果更新就绪状态。 */
        s_imu_initialized =
            icm42688_calibrate_gyro(ICM42688_CALIBRATION_SAMPLES);
    }
    /* 初始化 OLED，并保存探测结果供启动信息输出。 */
    oled_ready = oled_ssd1306_init();
    /* 初始化主控制环；欠压恢复标志会使控制环在保护期内禁止运动。 */
    control_loop_init(s_bor_recovery_active);
    /* IMU 就绪且能够取得首个样本时，将该样本送入控制环。 */
    if (s_imu_initialized && icm42688_get_sample(&sample)) {
        /* 写入 Z 轴角速度以及该样本是否已经过校准。 */
        control_loop_set_imu_sample(sample.gyro_z_mdps,
                                    sample.calibrated);
    }

    /* 清除调试串口此前残留的中断挂起标志，避免启用后立即误触发。 */
    NVIC_ClearPendingIRQ(DEBUG_UART_INST_INT_IRQN);
    /* 开启调试串口中断，使接收数据能够进入环形缓冲区。 */
    NVIC_EnableIRQ(DEBUG_UART_INST_INT_IRQN);
    /* 以运行时间、里程和各状态均为零/假的初始画面刷新 OLED。 */
    oled_ssd1306_update_status(
        0U, 0U, false, false, false, 0U, "");
    /* 输出固件版本特征、硬件配置、控制参数和默认运行状态。 */
    uart_write("H_TRACK_READY,SENSOR=YB-MUX04,IF=UART1,TX=PA17,RX=PA18,BAUD=115200,WARMUP=3S,DEFAULT=CRAWL,SP=448,RAMP=SPEED_MM_S,PWM=SAFE_V13,DUTY=SPEED_PI,MOTOR_CTRL=ENCODER_CLOSED_LOOP,CAP=320/980_KEY2/1100_KEY3/3040_KEY1,CTRL=RAW_PD+DA_EDGE_TIME_HYST+TRACK_FF+WHEEL_PI,STABLE_START=200MM_S2_1500MS,MAIX_ACCEL=PA22_ACTIVE_HIGH_750/1500/1500MS,MTEST=ENCODER,GEO=65/200/220,RADIUS=500,MARK=RAW_WINDOW_100MS+KEY1_STRONG_GATE,UART_RX=IRQ+POLL,STREAM=AUTO_RUN_3HZ,PB21=KEY3_ALIAS_STOP,BLACK=LOW,DIR=CLOCKWISE,");
    (void)snprintf(pwm_text, sizeof(pwm_text),
        "PWM_TIMER_PERIOD=%u,KEY1_PWM_MAX=%ld,KEY2_PWM_MAX=%ld,"
        "KEY3_PWM_MAX=%ld,KEY1_PWM_HEADROOM_PERCENT=%u,",
        (unsigned int)MOTOR_PWM_PERIOD_TICKS,
        (long)KEY1_PWM_MAX_TICKS,
        (long)KEY2_PWM_MAX_TICKS,
        (long)KEY3_PWM_MAX_TICKS,
        (unsigned int)KEY1_PWM_HEADROOM_PERCENT);
    uart_write(pwm_text);
    /* 将复位原因名称和底层数值格式化到复位诊断缓冲区。 */
    (void)snprintf(reset_text, sizeof(reset_text), "RST=%s(%lu),",
        /* 第一个参数写入可读名称，第二个参数写入复位原因的原始数值。 */
        reset_cause_name(reset_cause), (unsigned long)reset_cause);
    /* 通过串口发送本次启动的复位原因。 */
    uart_write(reset_text);
    /* 格式化电源恢复保护、电机输出和诊断互锁的当前状态。 */
    (void)snprintf(power_text, sizeof(power_text),
        "PWR_GUARD=%u,PWR_WAIT_MS=%lu,MOTOR_EN=%u,LP=%ld,RP=%ld,RUN_REQ=NONE,DIAG=%u,",
        /* PWR_GUARD：欠压恢复保护是否正在生效。 */
        s_bor_recovery_active ? 1U : 0U,
        /* PWR_WAIT_MS：解除欠压恢复保护前还需等待的毫秒数。 */
        (unsigned long)power_recovery_wait_ms(),
        /* MOTOR_EN：电机驱动当前是否已经使能。 */
        motor_driver_is_enabled() ? 1U : 0U,
        /* LP：左电机当前的 PWM 输出值。 */
        (long)motor_driver_get_left_pwm(),
        /* RP：右电机当前的 PWM 输出值。 */
        (long)motor_driver_get_right_pwm(),
        /* DIAG：控制环的诊断互锁当前是否生效。 */
        control_loop_diagnostic_interlocked() ? 1U : 0U);
    /* 通过串口发送电源与电机安全状态。 */
    uart_write(power_text);
    /* 输出 ICM42688 的初始化及校准结果。 */
    uart_write(s_imu_initialized ? "ICM42688=OK," : "ICM42688=FAILED,");
    /* 输出 OLED 探测结果，并用换行结束整条启动状态消息。 */
    uart_write(oled_ready ? "OLED=OK\r\n" : "OLED=NOT_FOUND\r\n");
    /* 仅在检测到欠压复位时记录欠压及电源恢复保护事件。 */
    if (s_bor_recovery_active) {
        /* 记录导致本次安全启动的欠压复位原因。 */
        robot_log_brownout_reset_detected(reset_cause);
        /* 记录已经开始的欠压恢复保护时长，单位为毫秒。 */
        robot_log_power_recovery_started(BOR_RECOVERY_GUARD_MS);
    }
    /* 汇总记录本次安全启动时的复位、电源、电机及互锁状态。 */
    robot_log_power_safe_boot(
        /* 记录可读的复位原因名称及其原始枚举值。 */
        reset_cause_name(reset_cause), reset_cause,
        /* 记录欠压恢复保护是否生效。 */
        s_bor_recovery_active ? 1U : 0U,
        /* 记录保护解除前的剩余等待时间。 */
        power_recovery_wait_ms(),
        /* 记录电机驱动是否使能。 */
        motor_driver_is_enabled() ? 1U : 0U,
        /* 记录左右电机当前的 PWM 输出值。 */
        motor_driver_get_left_pwm(), motor_driver_get_right_pwm(),
        /* 记录控制环诊断互锁是否生效。 */
        control_loop_diagnostic_interlocked() ? 1U : 0U);
    /* 写入启动完成日志，表示应用层全部初始化步骤已经结束。 */
    LOG_INFO("SYSTEM", "boot complete");
}

void app_process(void)
{
    /* RX interrupt plus foreground polling: short commands remain usable on
     * boards/debug probes where the UART RX IRQ path is unreliable. */
    NVIC_DisableIRQ(DEBUG_UART_INST_INT_IRQN);
    uart_drain_rx_fifo();
    NVIC_EnableIRQ(DEBUG_UART_INST_INT_IRQN);
    /* 轮询传感器串口，并在未收到数据或链路中断时重发数字流命令。 */
    yahboom_ir8_sensor_service(log_platform_timestamp_ms());
    service_power_recovery();
    process_uart_rx();
    service_motor_test();
    service_imu();
    refresh_oled();
    service_run_stream();
    if ((s_stream_enabled || s_run_stream_active) &&
        (LINE_TELEMETRY_ENABLE != 0) &&
        control_loop_take_telemetry_due()) {
        if (s_run_stream_active) {
            run_data_write();
        } else {
            telemetry_write();
        }
    }
    log_process();
    __WFI();
}

void app_uart_rx_isr(void)
{
    (void)DL_UART_Main_getPendingInterrupt(DEBUG_UART_INST);
    uart_drain_rx_fifo();
}
