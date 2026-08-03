#include <system/control_loop.h>

#include <common/math_utils.h>
#include <config/robot_config.h>
#include <control/line_controller.h>
#include <control/motion_controller.h>
#include <control/yaw_controller.h>
#include <drivers/encoder.h>
#include <drivers/yahboom_ir8_sensor.h>
#include <drivers/motor_driver.h>
#include <ti_msp_dl_config.h>

#define PI_SCALED_100000 314159L
#define PI_MRAD 3142L
#define TWO_PI_MRAD 6283L

#if (WHEEL_SPEED_WINDOW_TICKS < 1U)
#error "WHEEL_SPEED_WINDOW_TICKS must be at least one control tick"
#endif

typedef enum {
    REMOTE_REQUEST_NONE = 0,
    REMOTE_REQUEST_START = 1,
    REMOTE_REQUEST_STOP = 2
} remote_request_t;

typedef struct {
    uint8_t union_mask;
    uint8_t peak_black_count;
    uint8_t valid_sample_count;
    bool left_group_seen;
    bool center_group_seen;
    bool right_group_seen;
    uint32_t window_start_ms;
    uint32_t candidate_start_ms;
} finish_marker_detector_t;

typedef struct {
    bool marker_level;
    bool marker_event_pulse;
    bool marker_latched;
    bool marker_rearmed;
    uint8_t marker_event_count;
    uint32_t marker_enter_ms;
    uint32_t marker_leave_ms;
    uint32_t marker_event_distance_mm;
} marker_event_state_t;

typedef struct {
    uint8_t mask;
    uint8_t black_count;
    uint32_t time_ms;
} finish_marker_sample_t;

typedef struct {
    int32_t left_max_speed_mm_s;
    int32_t right_max_speed_mm_s;
    int32_t center_max_speed_mm_s;
    uint32_t valid_sample_ms;
    bool valid;
} key1_speed_capability_t;

typedef struct {
    uint32_t key2_distance_target_mm;
    uint32_t a_marker_calibrated_mm;
    uint32_t a_marker_min_distance_mm;
    uint32_t a_search_enable_mm;
    uint32_t a_search_soft_end_mm;
    uint32_t a_search_hard_end_mm;
    uint32_t key1_brake_lead_mm;
    uint32_t key1_approach_start_mm;
    uint32_t key1_brake_trigger_mm;
    uint32_t key1_fallback_stop_mm;
    uint32_t key1_post_marker_mm;
} finish_runtime_config_t;

static const finish_runtime_config_t s_finish_config = {
    KEY2_STOP_DISTANCE_MM,
    A_MARKER_CALIBRATED_ODOM_MM,
    A_MARKER_MIN_DISTANCE_MM,
    A_SEARCH_ENABLE_MM,
    A_SEARCH_SOFT_END_MM,
    A_SEARCH_HARD_END_MM,
    KEY1_STOP_LEAD_MM,
    KEY1_FINAL_APPROACH_START_MM,
    KEY1_BRAKE_TRIGGER_MM,
    KEY1_A_FALLBACK_STOP_MM,
    KEY1_POST_MARKER_MM
};

static volatile line_follower_status_t s_status;
static volatile bool s_telemetry_due;
static volatile bool s_imu_sample_due;
static volatile int32_t s_imu_gyro_z_mdps;
static volatile bool s_imu_sample_valid;
static volatile bool s_imu_calibrated;
static volatile uint16_t s_imu_age_ticks;
static int64_t s_yaw_fraction;
static uint16_t s_direction_check_ticks;
static uint8_t s_left_mismatch_ticks;
static uint8_t s_right_mismatch_ticks;
static uint16_t s_left_stall_ticks;
static uint16_t s_right_stall_ticks;
static uint32_t s_start_valid_ticks[START_VALID_MIN_SAMPLES];
static uint8_t s_start_valid_count;
static uint8_t s_start_valid_index;
static uint16_t s_start_acquire_ticks;
static uint8_t s_start_acquire_good_samples;
static uint32_t s_start_acquire_frame_count;
static uint16_t s_stable_start_line_confirm_ticks;
static uint16_t s_stable_start_speed_stable_ticks;
static int32_t s_stable_start_filtered_position;
static uint16_t s_lap_depart_ticks;
static uint16_t s_marker_confirm_samples;
static uint16_t s_marker_release_samples;
static uint32_t s_marker_last_frame_count;
static uint32_t s_marker_last_event_ms;
static uint16_t s_key1_marker_candidate_ticks;
static uint32_t s_key1_marker_candidate_start_mm;
static key1_marker_class_t s_key1_marker_candidate_class;
static finish_marker_detector_t s_marker_detector;
static marker_event_state_t s_marker_state;
static finish_marker_sample_t
    s_marker_samples[FINISH_WINDOW_MAX_SAMPLES];
static uint8_t s_marker_sample_head;
static uint8_t s_marker_sample_count;
static int32_t s_run_left_start_total;
static int32_t s_run_right_start_total;
static uint8_t s_button_ticks;
static bool s_button_latched;
static uint8_t s_q2_key1_ticks;
static bool s_q2_key1_latched;
static uint8_t s_q4_key2_ticks;
static bool s_q4_key2_latched;
static uint8_t s_q56_key3_ticks;
static bool s_q56_key3_latched;
static volatile remote_request_t s_remote_request;
/* Written only by the diagnostic APIs below; read by those APIs and the ISR. */
static volatile bool s_diagnostic_requested;
static volatile bool s_diagnostic_active;
static volatile bool s_power_recovery_active;
static volatile uint16_t s_speed_scale_q10;
static int32_t s_left_speed_history[WHEEL_SPEED_WINDOW_TICKS];
static int32_t s_right_speed_history[WHEEL_SPEED_WINDOW_TICKS];
static uint8_t s_speed_history_index;
static uint8_t s_speed_history_count;
static uint32_t s_saturation_ticks;
static uint16_t s_steer_response_ticks;
static int8_t s_steer_response_sign;
static int32_t s_steer_response_start_magnitude;
static int32_t s_steer_response_previous_magnitude;
static uint32_t s_finish_hold_start_tick;
static int64_t s_key1_capability_speed_sum;
static int64_t s_key1_capability_left_speed_sum;
static int64_t s_key1_capability_right_speed_sum;
static uint16_t s_key1_capability_sample_ticks;
static key1_speed_capability_t s_key1_speed_capability;
static task_timing_state_t s_key1_timing;
static task_timing_state_t s_key2_timing;
static task_timing_state_t s_key3_timing;
static uint16_t s_motion_start_confirm_ticks;
static uint16_t s_key1_final_heading_ok_ticks;
static uint32_t s_key1_final_align_start_ms;
static uint32_t s_key1_final_align_start_mm;
static int32_t s_key1_final_parallel_align_delta_mm_s;
static int32_t s_key3_post_a_slewed_speed_mm_s;
static int32_t s_key3_post_a_slewed_speed_q8;
static int32_t s_key3_post_a_curve_ff_entry_mm_s;
static int32_t s_key3_post_a_map_ff_entry_mrad_s;
static uint32_t s_key3_post_a_curve_ff_blend_remaining_ms;

/*
 * MaixCAM2 startup-acceleration flag:
 *   LOW  = idle, normal running, stopped, or faulted
 *   HIGH = the task-specific startup speed ramp is active
 *
 * PA22 is configured as a push-pull 3.3 V output by SysConfig. The signal is
 * asserted in the same 5 ms control cycle that the first motion command is
 * allowed to reach the motor controller, then cleared at the end of the
 * task-specific startup ramp.
 */
static void maix_accel_signal_set(bool active)
{
    if (active) {
        DL_GPIO_setPins(MAIX_ACCEL_SIGNAL_PORT,
                        MAIX_ACCEL_SIGNAL_ACCEL_PIN);
    } else {
        DL_GPIO_clearPins(MAIX_ACCEL_SIGNAL_PORT,
                          MAIX_ACCEL_SIGNAL_ACCEL_PIN);
    }
}

static uint32_t maix_accel_signal_duration_ms(h_task_mode_t task)
{
    switch (task) {
    case H_TASK_KEY1_FAST_LAP_STOP_A:
        return KEY1_STARTUP_RAMP_MS;
    case H_TASK_KEY2_STABLE_AB:
        return KEY2_STARTUP_RAMP_MS;
    case H_TASK_KEY3_STABLE_FULL_LAP:
        return KEY3_STARTUP_RAMP_MS;
    default:
        return 0U;
    }
}

static void update_maix_accel_signal(void)
{
    uint32_t active_duration_ms =
        maix_accel_signal_duration_ms(s_status.task_mode);

    maix_accel_signal_set(
        s_status.running && (active_duration_ms > 0U) &&
        (s_status.run_time_ms <= active_duration_ms));
}

static uint32_t monotonic_ms(void)
{
    return s_status.control_ticks * (CONTROL_PERIOD_US / 1000U);
}

static uint32_t elapsed_ms_safe(uint32_t start_ms, uint32_t end_ms)
{
    return (end_ms >= start_ms) ? (end_ms - start_ms) : 0U;
}

static task_timing_state_t *timing_for_task(h_task_mode_t task)
{
    if (task == H_TASK_KEY1_FAST_LAP_STOP_A) {
        return &s_key1_timing;
    }
    if (task == H_TASK_KEY2_STABLE_AB) {
        return &s_key2_timing;
    }
    return &s_key3_timing;
}

static void reset_task_timing(task_timing_state_t *timing,
                              uint32_t now_ms)
{
    timing->button_press_ms = now_ms;
    timing->motor_enable_ms = now_ms;
    timing->motion_start_ms = 0U;
    timing->score_event_ms = 0U;
    timing->final_stop_ms = 0U;
    timing->motion_start_latched = false;
    timing->score_event_latched = false;
    timing->final_stop_latched = false;
}

static void copy_task_timing_to_status(void)
{
    task_timing_state_t *timing = timing_for_task(s_status.task_mode);
    uint32_t now_ms = monotonic_ms();

    s_status.motion_start_latched = timing->motion_start_latched;
    s_status.score_event_latched = timing->score_event_latched;
    s_status.final_stop_latched = timing->final_stop_latched;
    s_status.motion_start_timestamp_ms = timing->motion_start_ms;
    s_status.score_event_timestamp_ms = timing->score_event_ms;
    s_status.button_to_motion_ms = timing->motion_start_latched ?
        elapsed_ms_safe(timing->button_press_ms,
                        timing->motion_start_ms) : 0U;
    s_status.score_elapsed_ms =
        (timing->motion_start_latched &&
         timing->score_event_latched) ?
        elapsed_ms_safe(timing->motion_start_ms,
                        timing->score_event_ms) : 0U;
    s_status.final_stop_elapsed_ms =
        (timing->motion_start_latched &&
         timing->final_stop_latched) ?
        elapsed_ms_safe(timing->motion_start_ms,
                        timing->final_stop_ms) : 0U;
    s_status.display_score_ms = timing->score_event_latched ?
        s_status.score_elapsed_ms :
        (timing->motion_start_latched ?
         elapsed_ms_safe(timing->motion_start_ms, now_ms) : 0U);
    if (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) {
        s_status.display_source = DISPLAY_SOURCE_KEY1_LAP;
    } else if (s_status.task_mode == H_TASK_KEY2_STABLE_AB) {
        s_status.display_source = DISPLAY_SOURCE_KEY2_AB;
    } else if (s_status.task_mode == H_TASK_KEY3_STABLE_FULL_LAP) {
        s_status.display_source = DISPLAY_SOURCE_KEY3_LAP;
    } else {
        s_status.display_source = DISPLAY_SOURCE_DEBUG_TOTAL;
    }
}

static void latch_score_event(void)
{
    task_timing_state_t *timing = timing_for_task(s_status.task_mode);

    if (!timing->score_event_latched &&
        timing->motion_start_latched) {
        timing->score_event_ms = monotonic_ms();
        timing->score_event_latched = true;
    }
    copy_task_timing_to_status();
}

static void latch_final_stop(void)
{
    task_timing_state_t *timing = timing_for_task(s_status.task_mode);

    if (!timing->final_stop_latched &&
        timing->motion_start_latched) {
        timing->final_stop_ms = monotonic_ms();
        timing->final_stop_latched = true;
    }
    copy_task_timing_to_status();
}

static int32_t wrap_heading_mdeg(int32_t heading_mdeg)
{
    while (heading_mdeg > 180000L) {
        heading_mdeg -= 360000L;
    }
    while (heading_mdeg < -180000L) {
        heading_mdeg += 360000L;
    }
    return heading_mdeg;
}

static int32_t scale_q10(int32_t value, uint16_t scale)
{
    return (int32_t)(((int64_t)value * scale) / SPEED_SCALE_FULL_Q10);
}

static uint16_t smoothstep_scale_q10(uint16_t linear_q10)
{
    int64_t x;
    int64_t smooth;

    if (linear_q10 >= SPEED_SCALE_FULL_Q10) {
        return SPEED_SCALE_FULL_Q10;
    }
    x = linear_q10;
    smooth = x * x *
        ((3LL * SPEED_SCALE_FULL_Q10) - (2LL * x));
    smooth /= (int64_t)SPEED_SCALE_FULL_Q10 *
        SPEED_SCALE_FULL_Q10;
    return (uint16_t)smooth;
}

static int32_t maximum_i32(int32_t left, int32_t right)
{
    return (left > right) ? left : right;
}

static uint32_t saturating_add_u32(uint32_t value, uint32_t increment)
{
    return (increment > (UINT32_MAX - value)) ?
        UINT32_MAX : (value + increment);
}

static int32_t interpolate_speed_by_remaining(
    uint32_t remaining_mm,
    uint32_t far_distance_mm,
    uint32_t near_distance_mm,
    int32_t far_speed_mm_s,
    int32_t near_speed_mm_s)
{
    uint32_t span_mm;
    uint32_t progress_mm;

    if (remaining_mm >= far_distance_mm) {
        return far_speed_mm_s;
    }
    if ((remaining_mm <= near_distance_mm) ||
        (far_distance_mm <= near_distance_mm)) {
        return near_speed_mm_s;
    }
    span_mm = far_distance_mm - near_distance_mm;
    progress_mm = far_distance_mm - remaining_mm;
    return far_speed_mm_s +
        (int32_t)(((int64_t)(near_speed_mm_s - far_speed_mm_s) *
                   progress_mm) / span_mm);
}

static bool stable_task_startup_enabled(void)
{
    return (s_status.task_mode == H_TASK_KEY2_STABLE_AB) ||
        (s_status.task_mode == H_TASK_KEY3_STABLE_FULL_LAP);
}

/*
 * KEY2/KEY3 share a short launch-only controller. It confirms the line with
 * the motors stopped, then releases steering continuously while the existing
 * wheel-speed PI loops establish motion. KEY1 never enters this branch.
 */
static void stable_task_startup_controller_update(
    const yahboom_ir8_sample_t *line,
    line_command_t *command)
{
    uint32_t run_time_ms = s_status.run_time_ms;
    uint16_t steer_scale_permille;
    int32_t steer_limit;
    int32_t limited_correction;
    bool speed_ready;

    if (!stable_task_startup_enabled()) {
        s_status.stable_start_state = STARTUP_NORMAL_TRACK;
        s_status.stable_start_line_confirm_ms = 0U;
        s_status.stable_start_steer_limit_mm_s = 0;
        s_status.stable_start_steer_scale_permille = 1000U;
        s_status.stable_start_sync_error_mm_s = 0;
        s_status.stable_start_sync_corr_mm_s = 0;
        s_status.stable_start_min_wheel_applied = false;
        s_status.stable_start_complete = true;
        return;
    }

    if (line->raw_line_valid && line->line_valid) {
        if (s_stable_start_line_confirm_ticks <
            STABLE_START_LINE_CONFIRM_TICKS) {
            s_stable_start_line_confirm_ticks++;
        }
        if (s_stable_start_line_confirm_ticks == 1U) {
            s_stable_start_filtered_position = line->raw_position;
        } else {
            s_stable_start_filtered_position +=
                (line->raw_position -
                 s_stable_start_filtered_position) / 4;
        }
    } else {
        s_stable_start_line_confirm_ticks = 0U;
    }
    s_status.stable_start_line_confirm_ms =
        (uint32_t)s_stable_start_line_confirm_ticks *
        (CONTROL_PERIOD_US / 1000U);

    if (s_status.stable_start_state == STARTUP_LINE_ACQUIRE) {
        command->linear_mm_s = 0;
        command->angular_mrad_s = 0;
        command->map_feedforward_mrad_s = 0;
        command->line_correction_mrad_s = 0;
        command->center_target_mm_s = 0;
        command->curve_feedforward_mm_s = 0;
        command->line_correction_speed_mm_s = 0;
        s_status.stable_start_steer_limit_mm_s = 0;
        s_status.stable_start_steer_scale_permille = 0U;
        if (s_stable_start_line_confirm_ticks <
            STABLE_START_LINE_CONFIRM_TICKS) {
            return;
        }
        s_status.stable_start_state = STARTUP_STRAIGHT_LAUNCH;
    }

    if (run_time_ms < STABLE_START_STRAIGHT_END_MS) {
        s_status.stable_start_state = STARTUP_STRAIGHT_LAUNCH;
        steer_scale_permille = 200U;
    } else if (run_time_ms < STABLE_START_BLEND_MID_MS) {
        s_status.stable_start_state = STARTUP_STEERING_BLEND;
        steer_scale_permille = (uint16_t)(
            200U + ((run_time_ms - STABLE_START_STRAIGHT_END_MS) *
            400U) /
            (STABLE_START_BLEND_MID_MS -
             STABLE_START_STRAIGHT_END_MS));
    } else if (run_time_ms < STABLE_START_BLEND_END_MS) {
        s_status.stable_start_state = STARTUP_STEERING_BLEND;
        steer_scale_permille = (uint16_t)(
            600U + ((run_time_ms - STABLE_START_BLEND_MID_MS) *
            400U) /
            (STABLE_START_BLEND_END_MS -
             STABLE_START_BLEND_MID_MS));
    } else {
        steer_scale_permille = 1000U;
    }

    speed_ready =
        (s_status.left_speed_mm_s >= STABLE_START_SPEED_READY_MM_S) &&
        (s_status.right_speed_mm_s >= STABLE_START_SPEED_READY_MM_S) &&
        (abs_i32(s_status.left_speed_mm_s -
                 s_status.right_speed_mm_s) <=
         STABLE_START_SPEED_DIFF_MAX_MM_S) &&
        line->line_valid;
    if ((run_time_ms >= STABLE_START_BLEND_END_MS) && speed_ready) {
        if (s_stable_start_speed_stable_ticks <
            STABLE_START_SPEED_STABLE_TICKS) {
            s_stable_start_speed_stable_ticks++;
        }
    } else {
        s_stable_start_speed_stable_ticks = 0U;
    }
    if (((run_time_ms >= STABLE_START_BLEND_END_MS) &&
         (s_stable_start_speed_stable_ticks >=
          STABLE_START_SPEED_STABLE_TICKS)) ||
        (run_time_ms >= STABLE_START_SYNC_DISABLE_MS)) {
        s_status.stable_start_state = STARTUP_NORMAL_TRACK;
        s_status.stable_start_steer_limit_mm_s = 0;
        s_status.stable_start_steer_scale_permille = 1000U;
        s_status.stable_start_sync_error_mm_s = 0;
        s_status.stable_start_sync_corr_mm_s = 0;
        s_status.stable_start_complete = true;
        return;
    }

    steer_limit = (int32_t)(((int64_t)
        maximum_i32(command->center_target_mm_s, 0) *
        STABLE_START_STEER_RATIO_PERCENT) / 100LL);
    if (steer_limit > STABLE_START_STEER_MAX_MM_S) {
        steer_limit = STABLE_START_STEER_MAX_MM_S;
    }
    limited_correction = clamp_i32(
        command->line_correction_speed_mm_s,
        -steer_limit, steer_limit);
    limited_correction = (int32_t)(
        ((int64_t)limited_correction * steer_scale_permille) /
        1000LL);
    command->line_correction_speed_mm_s = limited_correction;
    command->line_correction_mrad_s = (int32_t)(
        ((int64_t)command->line_correction_mrad_s *
         steer_scale_permille) / 1000LL);
    command->curve_feedforward_mm_s = (int32_t)(
        ((int64_t)command->curve_feedforward_mm_s *
         steer_scale_permille) / 1000LL);
    command->map_feedforward_mrad_s = (int32_t)(
        ((int64_t)command->map_feedforward_mrad_s *
         steer_scale_permille) / 1000LL);
    command->angular_mrad_s =
        command->map_feedforward_mrad_s +
        command->line_correction_mrad_s;
    s_status.stable_start_steer_limit_mm_s = steer_limit;
    s_status.stable_start_steer_scale_permille =
        steer_scale_permille;
    s_status.stable_start_complete = false;
}

static int32_t wrap_yaw(int32_t yaw)
{
    while (yaw > PI_MRAD) {
        yaw -= TWO_PI_MRAD;
    }
    while (yaw < -PI_MRAD) {
        yaw += TWO_PI_MRAD;
    }
    return yaw;
}

static int32_t gyro_mdps_to_mrad_s(int32_t mdps)
{
    return (int32_t)(((int64_t)mdps * 3142LL) / 180000LL);
}

static int32_t wheel_mm_s_to_q8(int32_t speed_mm_s);

static int32_t signed_counter_delta(int32_t current, int32_t previous)
{
    uint32_t delta = (uint32_t)current - (uint32_t)previous;

    if (delta <= (uint32_t)INT32_MAX) {
        return (int32_t)delta;
    }
    return (int32_t)((int64_t)delta - 4294967296LL);
}

static int32_t encoder_window_speed_mm_s(int32_t count_delta,
                                         uint32_t elapsed_ticks)
{
    int64_t numerator;
    int64_t denominator;

    if (elapsed_ticks == 0U) {
        return 0;
    }
    numerator = (int64_t)count_delta * PI_SCALED_100000 *
        FOLLOWER_WHEEL_DIAMETER_MM * ENCODER_DISTANCE_SCALE_NUM *
        1000000LL;
    denominator =
        (int64_t)FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV * 100000LL *
        ENCODER_DISTANCE_SCALE_DEN * elapsed_ticks * CONTROL_PERIOD_US;
    return (int32_t)(numerator / denominator);
}

static void reset_speed_measurement(int32_t left_total,
                                    int32_t right_total)
{
    uint8_t i;

    for (i = 0U; i < WHEEL_SPEED_WINDOW_TICKS; ++i) {
        s_left_speed_history[i] = left_total;
        s_right_speed_history[i] = right_total;
    }
    s_speed_history_index = 0U;
    s_speed_history_count = 0U;
    s_status.left_speed_mm_s = 0;
    s_status.right_speed_mm_s = 0;
    s_status.left_measured_q8 = 0;
    s_status.right_measured_q8 = 0;
}

static void update_speed_measurement(int32_t left_total,
                                     int32_t right_total)
{
    int32_t previous_left =
        s_left_speed_history[s_speed_history_index];
    int32_t previous_right =
        s_right_speed_history[s_speed_history_index];
    uint32_t elapsed_ticks;
    int32_t measured_left;
    int32_t measured_right;

    s_left_speed_history[s_speed_history_index] = left_total;
    s_right_speed_history[s_speed_history_index] = right_total;
    s_speed_history_index++;
    if (s_speed_history_index >= WHEEL_SPEED_WINDOW_TICKS) {
        s_speed_history_index = 0U;
    }
    if (s_speed_history_count < WHEEL_SPEED_WINDOW_TICKS) {
        s_speed_history_count++;
    }
    elapsed_ticks = s_speed_history_count;
    measured_left = encoder_window_speed_mm_s(
        signed_counter_delta(left_total, previous_left), elapsed_ticks);
    measured_right = encoder_window_speed_mm_s(
        signed_counter_delta(right_total, previous_right), elapsed_ticks);
    s_status.left_speed_mm_s +=
        (measured_left - s_status.left_speed_mm_s) /
        WHEEL_SPEED_IIR_DIVISOR;
    s_status.right_speed_mm_s +=
        (measured_right - s_status.right_speed_mm_s) /
        WHEEL_SPEED_IIR_DIVISOR;
    s_status.left_measured_q8 =
        wheel_mm_s_to_q8(s_status.left_speed_mm_s);
    s_status.right_measured_q8 =
        wheel_mm_s_to_q8(s_status.right_speed_mm_s);
}

static int32_t wheel_mm_s_to_q8(int32_t speed_mm_s)
{
    int64_t numerator = (int64_t)speed_mm_s *
        FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV * CONTROL_PERIOD_US *
        SPEED_Q_ONE;
    int64_t denominator = (int64_t)PI_SCALED_100000 *
        FOLLOWER_WHEEL_DIAMETER_MM * 10L;
    int32_t result = (int32_t)(numerator / denominator);
    return clamp_i32(result, -FOLLOWER_TARGET_MAX_Q8,
                     FOLLOWER_TARGET_MAX_Q8);
}

static uint8_t bit_count8(uint8_t value)
{
    uint8_t count = 0U;

    while (value != 0U) {
        count += (uint8_t)(value & 1U);
        value >>= 1U;
    }
    return count;
}

static uint32_t encoder_delta_abs(int32_t current, int32_t start)
{
    int64_t delta = (int64_t)current - (int64_t)start;

    if (delta < 0) {
        delta = -delta;
    }
    return (delta > UINT32_MAX) ? UINT32_MAX : (uint32_t)delta;
}

static uint32_t encoder_counts_to_mm(uint32_t counts)
{
    uint64_t numerator = (uint64_t)counts *
        (uint64_t)PI_SCALED_100000 * WHEEL_DIAMETER_MM *
        ENCODER_DISTANCE_SCALE_NUM;
    uint64_t denominator =
        (uint64_t)ENCODER_COUNTS_PER_WHEEL_REV * 100000ULL *
        ENCODER_DISTANCE_SCALE_DEN;

    return (uint32_t)(numerator / denominator);
}

static void update_task_distances(int32_t left_total, int32_t right_total)
{
    int64_t difference;

    s_status.left_distance_mm = encoder_counts_to_mm(
        encoder_delta_abs(left_total, s_run_left_start_total));
    s_status.right_distance_mm = encoder_counts_to_mm(
        encoder_delta_abs(right_total, s_run_right_start_total));
    s_status.lap_distance_mm =
        (s_status.left_distance_mm + s_status.right_distance_mm) / 2U;
    difference = (int64_t)s_status.left_distance_mm -
                 (int64_t)s_status.right_distance_mm;
    s_status.encoder_diff_mm = (int32_t)clamp_i32(
        (difference > INT32_MAX) ? INT32_MAX :
        ((difference < INT32_MIN) ? INT32_MIN :
         (int32_t)difference),
        INT32_MIN, INT32_MAX);
    s_status.encoder_diff_warn =
        (difference >= (int64_t)ENCODER_DIFF_WARN_MM) ||
        (difference <= -(int64_t)ENCODER_DIFF_WARN_MM);
}

static void service_motion_start(void)
{
    task_timing_state_t *timing = timing_for_task(s_status.task_mode);
    int32_t average_speed_mm_s =
        (abs_i32(s_status.left_speed_mm_s) +
         abs_i32(s_status.right_speed_mm_s)) / 2;
    bool encoder_motion =
        (s_status.left_distance_mm > 0U) ||
        (s_status.right_distance_mm > 0U);
    bool confirmed_motion =
        (s_status.lap_distance_mm >= MOTION_START_MIN_DISTANCE_MM) ||
        (((s_status.left_distance_mm > 0U) &&
          (s_status.right_distance_mm > 0U)) &&
         (average_speed_mm_s >= MOTION_START_MIN_SPEED_MM_S));

    if (!timing->motion_start_latched &&
        motor_driver_is_enabled() && encoder_motion &&
        confirmed_motion) {
        if (s_motion_start_confirm_ticks < UINT16_MAX) {
            s_motion_start_confirm_ticks++;
        }
        if (((uint32_t)s_motion_start_confirm_ticks *
             (CONTROL_PERIOD_US / 1000U)) >=
            MOTION_START_CONFIRM_MS) {
            timing->motion_start_ms = monotonic_ms();
            timing->motion_start_latched = true;
            if (s_status.task_mode ==
                H_TASK_KEY1_FAST_LAP_STOP_A) {
                s_status.key1_start_heading_mdeg =
                    wrap_heading_mdeg((int32_t)(
                        ((int64_t)s_status.yaw_mrad * 180000LL) /
                        PI_MRAD));
                s_status.key1_heading_align_unavailable =
                    !s_status.imu_fresh || !s_status.imu_bias_ready;
            }
        }
    } else if (!timing->motion_start_latched) {
        s_motion_start_confirm_ticks = 0U;
    }
    copy_task_timing_to_status();
}

static void copy_marker_state_to_status(void)
{
    s_status.marker_level = s_marker_state.marker_level;
    s_status.marker_event_pulse =
        s_marker_state.marker_event_pulse;
    s_status.marker_latched = s_marker_state.marker_latched;
    s_status.marker_rearmed = s_marker_state.marker_rearmed;
    s_status.marker_event_count =
        s_marker_state.marker_event_count;
    s_status.marker_event_distance_mm =
        s_marker_state.marker_event_distance_mm;
}

static void reset_key1_marker_gate(void)
{
    s_key1_marker_candidate_ticks = 0U;
    s_key1_marker_candidate_start_mm = 0U;
    s_key1_marker_candidate_class = KEY1_MARKER_CLASS_NONE;
    s_status.key1_finish_state = KEY1_FINISH_IDLE;
    s_status.key1_marker_search_active = false;
    s_status.key1_marker_candidate_active = false;
    s_status.key1_marker_candidate_ms = 0U;
    s_status.key1_marker_candidate_travel_mm = 0U;
    s_status.key1_marker_peak_count = 0U;
    s_status.key1_marker_span_valid = false;
    s_status.key1_marker_distance_gate_ok = false;
    s_status.key1_marker_strong_confirm = false;
    s_status.key1_marker_class = KEY1_MARKER_CLASS_NONE;
    s_status.key1_marker_required_confirm_ms = 0U;
    s_status.key1_a_marker_confirmed = false;
    s_status.key1_stop_source = KEY1_STOP_SOURCE_NONE;
    s_status.key1_confirmed_marker_mm = 0U;
    s_status.key1_marker_to_stop_offset_mm =
        KEY1_MARKER_TO_STOP_OFFSET_MM;
    s_status.key1_actual_stop_target_mm = 0U;
    s_status.key1_stop_immediate_after_confirm = false;
    s_status.key1_marker_crawl_active = false;
    s_status.key1_marker_crawl_speed_mm_s = 0;
    s_key1_final_parallel_align_delta_mm_s = 0;
    s_status.key1_final_parallel_align_active = false;
    s_status.key1_final_parallel_align_delta_mm_s = 0;
    s_status.key1_final_align_left_add_mm_s = 0;
    s_status.key1_final_align_right_sub_mm_s = 0;
    s_status.key1_final_align_block_reason =
        KEY1_FINAL_ALIGN_BLOCK_NOT_KEY1;
}

static void update_key1_marker_gate(
    const yahboom_ir8_sample_t *line,
    uint32_t distance_mm)
{
    bool span_valid;
    bool raw_candidate;
    bool line_stable;
    bool union_stable;
    uint16_t required_ticks = 0U;
    uint32_t required_ms = 0U;
    uint32_t required_travel_mm = 0U;
    uint8_t peak_count;
    key1_marker_class_t marker_class = KEY1_MARKER_CLASS_NONE;

    if (s_status.task_mode != H_TASK_KEY1_FAST_LAP_STOP_A) {
        return;
    }
    if (s_status.key1_a_marker_confirmed) {
        return;
    }

    span_valid =
        ((line->raw_black_mask & 0x07U) != 0U) &&
        ((line->raw_black_mask & 0x18U) != 0U) &&
        ((line->raw_black_mask & 0xE0U) != 0U);
    if (line->raw_active_count >= 7U) {
        marker_class = KEY1_MARKER_CLASS_STRONG_7_8;
        required_ms = KEY1_STRONG_MARKER_CONFIRM_MS;
        required_travel_mm = KEY1_STRONG_MARKER_MIN_TRAVEL_MM;
    } else if (line->raw_active_count == 6U) {
        marker_class = KEY1_MARKER_CLASS_MEDIUM_6;
        required_ms = KEY1_MEDIUM_MARKER_CONFIRM_MS;
        required_travel_mm = KEY1_MEDIUM_MARKER_MIN_TRAVEL_MM;
    } else if (line->raw_active_count == 5U) {
        marker_class = KEY1_MARKER_CLASS_WEAK_5;
        required_ms = KEY1_WEAK_MARKER_CONFIRM_MS;
        required_travel_mm = KEY1_WEAK_MARKER_MIN_TRAVEL_MM;
    }
    raw_candidate =
        line->communication_ok && line->raw_line_valid &&
        (marker_class != KEY1_MARKER_CLASS_NONE) && span_valid;
    peak_count = s_marker_detector.peak_black_count;
    if (line->raw_active_count > peak_count) {
        peak_count = line->raw_active_count;
    }
    union_stable =
        s_marker_detector.left_group_seen &&
        s_marker_detector.center_group_seen &&
        s_marker_detector.right_group_seen;

    s_status.key1_marker_search_active =
        (distance_mm >= A_SEARCH_ENABLE_MM) &&
        !s_status.key1_a_marker_confirmed;
    s_status.key1_marker_candidate_active = raw_candidate;
    s_status.key1_marker_span_valid = span_valid;
    s_status.key1_marker_peak_count = peak_count;
    s_status.key1_marker_distance_gate_ok =
        distance_mm >= KEY1_A_MARKER_MIN_DISTANCE_MM;
    s_status.key1_marker_strong_confirm =
        marker_class == KEY1_MARKER_CLASS_STRONG_7_8;
    s_status.key1_marker_class = marker_class;
    s_status.key1_marker_required_confirm_ms = required_ms;

    if (raw_candidate &&
        (marker_class == s_key1_marker_candidate_class)) {
        if (s_key1_marker_candidate_ticks < UINT16_MAX) {
            s_key1_marker_candidate_ticks++;
        }
    } else if (raw_candidate) {
        s_key1_marker_candidate_class = marker_class;
        s_key1_marker_candidate_ticks = 1U;
        s_key1_marker_candidate_start_mm = distance_mm;
    } else {
        s_key1_marker_candidate_class = KEY1_MARKER_CLASS_NONE;
        s_key1_marker_candidate_ticks = 0U;
        s_key1_marker_candidate_start_mm = distance_mm;
    }
    s_status.key1_marker_candidate_travel_mm =
        (raw_candidate &&
         (distance_mm >= s_key1_marker_candidate_start_mm)) ?
        (distance_mm - s_key1_marker_candidate_start_mm) : 0U;
    s_status.key1_marker_candidate_ms =
        (uint32_t)s_key1_marker_candidate_ticks *
        (CONTROL_PERIOD_US / 1000U);

    line_stable =
        line->communication_ok && line->raw_line_valid &&
        (s_status.line_lost_ticks == 0U) &&
        (s_status.line_mode != LINE_MODE_SEARCH) &&
        (s_status.line_mode != LINE_MODE_FINISH_REACQUIRE) &&
        (s_status.line_mode != LINE_MODE_LOST_STOP);
    if (required_ms > 0U) {
        required_ticks = (uint16_t)(
            (required_ms * 1000U + CONTROL_PERIOD_US - 1U) /
            CONTROL_PERIOD_US);
    }

    if (!s_status.key1_a_marker_confirmed &&
        s_status.key1_marker_search_active &&
        s_status.key1_marker_distance_gate_ok &&
        raw_candidate && line_stable &&
        ((marker_class != KEY1_MARKER_CLASS_WEAK_5) ||
         union_stable) &&
        (s_status.key1_marker_candidate_travel_mm >=
         required_travel_mm) &&
        (s_key1_marker_candidate_ticks >= required_ticks)) {
        s_status.key1_a_marker_confirmed = true;
        s_status.key1_confirmed_marker_mm = distance_mm;
        s_status.key1_finish_state =
            KEY1_FINISH_MARKER_CONFIRMED;
        /* KEY1 uses this independently confirmed real marker position. */
        s_marker_state.marker_level = true;
        s_marker_state.marker_latched = true;
        s_marker_state.marker_event_distance_mm = distance_mm;
        copy_marker_state_to_status();
    }
}

static void reset_marker_detector(uint32_t now_ms,
                                  bool started_on_marker)
{
    uint8_t i;

    s_marker_detector.union_mask = 0U;
    s_marker_detector.peak_black_count = 0U;
    s_marker_detector.valid_sample_count = 0U;
    s_marker_detector.left_group_seen = false;
    s_marker_detector.center_group_seen = false;
    s_marker_detector.right_group_seen = false;
    s_marker_detector.window_start_ms = now_ms;
    s_marker_detector.candidate_start_ms = 0U;
    s_marker_state.marker_level = started_on_marker;
    s_marker_state.marker_event_pulse = false;
    s_marker_state.marker_latched = false;
    s_marker_state.marker_rearmed = !started_on_marker;
    s_marker_state.marker_event_count = 0U;
    s_marker_state.marker_enter_ms =
        started_on_marker ? now_ms : 0U;
    s_marker_state.marker_leave_ms = 0U;
    s_marker_state.marker_event_distance_mm = 0U;
    s_marker_sample_head = 0U;
    s_marker_sample_count = 0U;
    s_marker_confirm_samples = 0U;
    s_marker_release_samples = 0U;
    s_marker_last_frame_count = UINT32_MAX;
    s_marker_last_event_ms = 0U;
    for (i = 0U; i < FINISH_WINDOW_MAX_SAMPLES; ++i) {
        s_marker_samples[i].mask = 0U;
        s_marker_samples[i].black_count = 0U;
        s_marker_samples[i].time_ms = 0U;
    }
    copy_marker_state_to_status();
}

static void rebuild_marker_window(uint32_t now_ms)
{
    uint8_t i;
    uint8_t kept = 0U;
    uint8_t union_mask = 0U;
    uint8_t peak_count = 0U;
    bool left_seen = false;
    bool center_seen = false;
    bool right_seen = false;

    for (i = 0U; i < s_marker_sample_count; ++i) {
        uint8_t index = (uint8_t)(
            (s_marker_sample_head + FINISH_WINDOW_MAX_SAMPLES -
             s_marker_sample_count + i) % FINISH_WINDOW_MAX_SAMPLES);
        finish_marker_sample_t sample = s_marker_samples[index];

        if ((uint32_t)(now_ms - sample.time_ms) <=
            A_MARKER_WINDOW_MS) {
            union_mask |= sample.mask;
            if (sample.black_count > peak_count) {
                peak_count = sample.black_count;
            }
            left_seen |= (sample.mask & 0x07U) != 0U;
            center_seen |= (sample.mask & 0x18U) != 0U;
            right_seen |= (sample.mask & 0xE0U) != 0U;
            if (kept == 0U) {
                s_marker_detector.window_start_ms = sample.time_ms;
            }
            kept++;
        }
    }
    s_marker_detector.union_mask = union_mask;
    s_marker_detector.peak_black_count = peak_count;
    s_marker_detector.valid_sample_count = kept;
    s_marker_detector.left_group_seen = left_seen;
    s_marker_detector.center_group_seen = center_seen;
    s_marker_detector.right_group_seen = right_seen;
}

static bool update_marker_detector(const yahboom_ir8_sample_t *line,
                                   uint32_t now_ms,
                                   uint32_t distance_mm)
{
    bool instant_candidate;
    bool window_candidate;
    bool candidate;
    bool event = false;
    bool previous_event_pulse;
    finish_marker_sample_t *slot;

    previous_event_pulse = s_marker_state.marker_event_pulse;
    s_marker_state.marker_event_pulse = false;
    if (previous_event_pulse) {
        /*
         * Keep REARMED visible during the same cycle as a returning marker
         * pulse so the task can prove that the event was admissible. Consume
         * it on the following control call; leaving this marker must rearm
         * the detector again before another event is accepted.
         */
        s_marker_state.marker_rearmed = false;
    }
    copy_marker_state_to_status();
    if ((line == 0) || !line->communication_ok || !line->new_frame ||
        (line->frame_count == s_marker_last_frame_count)) {
        return false;
    }
    s_marker_last_frame_count = line->frame_count;

    slot = &s_marker_samples[s_marker_sample_head];
    slot->mask = line->raw_black_mask;
    slot->black_count = line->raw_active_count;
    slot->time_ms = now_ms;
    s_marker_sample_head = (uint8_t)(
        (s_marker_sample_head + 1U) % FINISH_WINDOW_MAX_SAMPLES);
    if (s_marker_sample_count < FINISH_WINDOW_MAX_SAMPLES) {
        s_marker_sample_count++;
    }
    rebuild_marker_window(now_ms);

    instant_candidate =
        (line->raw_active_count >= A_MARKER_INSTANT_MIN_COUNT) &&
        ((line->raw_black_mask & 0x07U) != 0U) &&
        ((line->raw_black_mask & 0x18U) != 0U) &&
        ((line->raw_black_mask & 0xE0U) != 0U);
    window_candidate =
        (bit_count8(s_marker_detector.union_mask) >=
         A_MARKER_UNION_MIN_COUNT) &&
        (s_marker_detector.peak_black_count >=
         A_MARKER_PEAK_MIN_COUNT) &&
        s_marker_detector.left_group_seen &&
        s_marker_detector.right_group_seen;
    candidate = instant_candidate || window_candidate;
    s_status.finish_candidate = candidate;
    s_marker_state.marker_level = candidate;

    if (candidate) {
        if (s_marker_confirm_samples == 0U) {
            s_marker_detector.candidate_start_ms = now_ms;
            s_marker_state.marker_enter_ms = now_ms;
        }
        if (s_marker_confirm_samples < UINT16_MAX) {
            s_marker_confirm_samples++;
        }
        s_marker_release_samples = 0U;
    } else {
        s_marker_confirm_samples = 0U;
        if (line->raw_line_valid &&
            (line->raw_active_count < A_MARKER_PEAK_MIN_COUNT)) {
            if (s_marker_release_samples < UINT16_MAX) {
                s_marker_release_samples++;
            }
        } else {
            s_marker_release_samples = 0U;
        }
    }

    if (!s_marker_state.marker_latched &&
        (s_marker_confirm_samples >= A_MARKER_CONFIRM_SAMPLES) &&
        ((s_marker_state.marker_event_count == 0U) ||
         s_marker_state.marker_rearmed) &&
        ((s_marker_last_event_ms == 0U) ||
         ((uint32_t)(now_ms - s_marker_last_event_ms) >=
          FINISH_EVENT_LOCKOUT_MS))) {
        s_marker_state.marker_latched = true;
        s_marker_state.marker_event_pulse = true;
        if (s_marker_state.marker_event_count < UINT8_MAX) {
            s_marker_state.marker_event_count++;
        }
        s_marker_state.marker_event_distance_mm = distance_mm;
        s_marker_last_event_ms = now_ms;
        event = true;
    }
    if (s_marker_state.marker_latched && !candidate &&
        (s_marker_release_samples >= FINISH_RELEASE_SAMPLES) &&
        ((uint32_t)(now_ms - s_marker_last_event_ms) >=
         FINISH_EVENT_LOCKOUT_MS) &&
        (distance_mm >= s_marker_state.marker_event_distance_mm) &&
        ((distance_mm - s_marker_state.marker_event_distance_mm) >=
         LAP_DEPART_MIN_DISTANCE_MM)) {
        s_marker_state.marker_latched = false;
        s_marker_state.marker_rearmed = true;
        s_marker_state.marker_leave_ms = now_ms;
    }

    s_status.marker_union_mask = s_marker_detector.union_mask;
    s_status.marker_peak_count = s_marker_detector.peak_black_count;
    s_status.marker_left_seen = s_marker_detector.left_group_seen;
    s_status.marker_center_seen = s_marker_detector.center_group_seen;
    s_status.marker_right_seen = s_marker_detector.right_group_seen;
    copy_marker_state_to_status();
    s_status.finish_confirm_ms = candidate ?
        ((uint32_t)(now_ms -
         s_marker_detector.candidate_start_ms) +
         (CONTROL_PERIOD_US / 1000U)) : 0U;
    return event;
}

static int32_t update_key1_heading_alignment(
    const line_command_t *command,
    bool have_imu)
{
    int64_t encoder_difference_mm;
    uint32_t distance_mm = s_status.lap_distance_mm;
    uint16_t blend_permille = 0U;
    int32_t correction_mm_s = 0;
    bool valid_context;

    if (s_status.task_mode != H_TASK_KEY1_FAST_LAP_STOP_A) {
        return 0;
    }

    s_status.key1_current_heading_mdeg = wrap_heading_mdeg(
        (int32_t)(((int64_t)s_status.yaw_mrad * 180000LL) /
                  PI_MRAD));
    encoder_difference_mm =
        (int64_t)s_status.right_distance_mm -
        (int64_t)s_status.left_distance_mm;
    s_status.key1_encoder_heading_mdeg = wrap_heading_mdeg(
        (int32_t)((encoder_difference_mm * 180000LL) /
        ((int64_t)PI_MRAD * FOLLOWER_TRACK_WIDTH_MM / 1000LL)));
    s_status.key1_heading_error_mdeg = wrap_heading_mdeg(
        s_status.key1_start_heading_mdeg -
        s_status.key1_current_heading_mdeg);
    s_status.key1_gyro_z_mdps = s_imu_gyro_z_mdps;
    s_status.key1_heading_align_ok =
        abs_i32(s_status.key1_heading_error_mdeg) <=
        KEY1_FINAL_HEADING_OK_MDEG;

    valid_context =
        s_status.motion_start_latched && have_imu &&
        s_status.imu_bias_ready && s_status.imu_used &&
        s_status.line_valid &&
        (command->mode == LINE_MODE_TRACK) &&
        !command->edge_warning &&
        !command->key1_arc_line_grace_active &&
        (distance_mm >= KEY1_HEADING_ALIGN_ENABLE_MM);
    if (!have_imu || !s_status.imu_bias_ready ||
        !s_status.imu_used) {
        if (distance_mm >= KEY1_HEADING_ALIGN_ENABLE_MM) {
            s_status.key1_heading_align_unavailable = true;
        }
    }
    if (!valid_context) {
        s_status.key1_heading_blend_permille = 0U;
        s_status.key1_heading_corr_mm_s = 0;
        s_status.key1_heading_align_active = false;
        return 0;
    }

    if (s_status.key1_final_align_active ||
        (distance_mm >= KEY1_HEADING_ALIGN_FULL_MM)) {
        blend_permille = 1000U;
    } else {
        blend_permille = (uint16_t)(
            ((uint64_t)(distance_mm -
             KEY1_HEADING_ALIGN_ENABLE_MM) * 1000ULL) /
            (KEY1_HEADING_ALIGN_FULL_MM -
             KEY1_HEADING_ALIGN_ENABLE_MM));
    }
    if (abs_i32(command->filtered_error) >
        KEY1_HEADING_LINE_ERROR_REDUCE) {
        blend_permille = (uint16_t)(
            ((uint32_t)blend_permille *
             KEY1_HEADING_REDUCED_BLEND_PERMILLE) / 1000U);
    }
    correction_mm_s = (int32_t)(
        ((int64_t)KEY1_HEADING_KP_MM_S_PER_DEG *
         s_status.key1_heading_error_mdeg) / 1000LL) -
        (int32_t)(((int64_t)KEY1_HEADING_KD_MM_S_PER_DPS *
                   s_status.measured_yaw_rate_mrad_s * 180LL) /
                  PI_MRAD);
    correction_mm_s = (int32_t)(
        ((int64_t)correction_mm_s * blend_permille) / 1000LL);
    correction_mm_s *= KEY1_HEADING_CORR_SIGN;
    correction_mm_s = clamp_i32(
        correction_mm_s,
        -(s_status.key1_final_align_active ?
          KEY1_FINAL_ALIGN_CORR_MAX_MM_S :
          KEY1_HEADING_CORR_MAX_MM_S),
        s_status.key1_final_align_active ?
          KEY1_FINAL_ALIGN_CORR_MAX_MM_S :
          KEY1_HEADING_CORR_MAX_MM_S);
    s_status.key1_heading_blend_permille = blend_permille;
    s_status.key1_heading_corr_mm_s = correction_mm_s;
    s_status.key1_heading_align_active = true;
    return correction_mm_s;
}

/*
 * Apply the photo-verified KEY1 parking trim after line/yaw steering has been
 * composed, but before wheel caps and the inner-wheel floor. This keeps the
 * line controller authoritative and sends the symmetric trim through the
 * normal left/right speed PI loops.
 */
static void update_key1_final_parallel_alignment(
    const line_command_t *command,
    int32_t *left_raw,
    int32_t *right_raw)
{
    uint32_t distance_mm = s_status.lap_distance_mm;
    bool marker_near = false;
    bool marker_context;

    s_status.key1_final_parallel_align_active = false;
    s_status.key1_final_align_left_add_mm_s = 0;
    s_status.key1_final_align_right_sub_mm_s = 0;

    if (s_status.task_mode != H_TASK_KEY1_FAST_LAP_STOP_A) {
        s_status.key1_final_align_block_reason =
            KEY1_FINAL_ALIGN_BLOCK_NOT_KEY1;
    } else if ((s_status.finish_stop_state == FINISH_STOP_HOLD) ||
               (s_status.key1_finish_state == KEY1_FINISH_HOLD)) {
        s_status.key1_final_align_block_reason =
            KEY1_FINAL_ALIGN_BLOCK_FINISH_HOLD;
    } else if (s_status.key1_a_marker_confirmed) {
        s_status.key1_final_align_block_reason =
            KEY1_FINAL_ALIGN_BLOCK_MARKER_CONFIRMED;
    } else {
        if ((s_status.key1_predicted_a_marker_mm >= distance_mm) &&
            ((s_status.key1_predicted_a_marker_mm - distance_mm) <= 80U)) {
            marker_near = true;
        }
        marker_context =
            s_status.key1_marker_candidate_active ||
            s_status.key1_marker_search_active ||
            s_status.key1_marker_crawl_active ||
            marker_near;
        if ((distance_mm < KEY1_FINAL_PARALLEL_ALIGN_ENABLE_MM) ||
            !s_status.a_search_active || !marker_context) {
            s_status.key1_final_align_block_reason =
                KEY1_FINAL_ALIGN_BLOCK_TOO_EARLY;
        } else if ((command->mode == LINE_MODE_SEARCH) ||
                   (command->mode == LINE_MODE_FINISH_REACQUIRE) ||
                   (command->mode == LINE_MODE_LOST_STOP)) {
            s_status.key1_final_align_block_reason =
                KEY1_FINAL_ALIGN_BLOCK_LOST;
        } else if (!s_status.line_valid ||
                   (command->mode != LINE_MODE_TRACK)) {
            s_status.key1_final_align_block_reason =
                KEY1_FINAL_ALIGN_BLOCK_LINE_INVALID;
        } else if (s_status.edge_warning) {
            s_status.key1_final_align_block_reason =
                KEY1_FINAL_ALIGN_BLOCK_EDGE;
        } else if (abs_i32(command->filtered_error) >
                   KEY1_HEADING_LINE_ERROR_REDUCE) {
            s_status.key1_final_align_block_reason =
                KEY1_FINAL_ALIGN_BLOCK_LINE_PRIORITY;
        } else {
            int32_t requested =
                KEY1_FINAL_PARALLEL_ALIGN_DELTA_MM_S;

            if (requested > KEY1_FINAL_PARALLEL_ALIGN_MAX_MM_S) {
                requested = KEY1_FINAL_PARALLEL_ALIGN_MAX_MM_S;
            }
            if (s_key1_final_parallel_align_delta_mm_s < requested) {
                s_key1_final_parallel_align_delta_mm_s +=
                    KEY1_FINAL_PARALLEL_ALIGN_SLEW_MM_S_PER_TICK;
                if (s_key1_final_parallel_align_delta_mm_s > requested) {
                    s_key1_final_parallel_align_delta_mm_s = requested;
                }
            } else if (s_key1_final_parallel_align_delta_mm_s > requested) {
                s_key1_final_parallel_align_delta_mm_s = requested;
            }
            s_key1_final_parallel_align_delta_mm_s = clamp_i32(
                s_key1_final_parallel_align_delta_mm_s,
                0, KEY1_FINAL_PARALLEL_ALIGN_MAX_MM_S);
            *left_raw += s_key1_final_parallel_align_delta_mm_s;
            *right_raw -= s_key1_final_parallel_align_delta_mm_s;
            s_status.key1_final_parallel_align_active = true;
            s_status.key1_final_align_left_add_mm_s =
                s_key1_final_parallel_align_delta_mm_s;
            s_status.key1_final_align_right_sub_mm_s =
                s_key1_final_parallel_align_delta_mm_s;
            s_status.key1_final_align_block_reason =
                KEY1_FINAL_ALIGN_BLOCK_NONE;
        }
    }

    if (!s_status.key1_final_parallel_align_active) {
        /* Marker confirmation and every safety/line-priority exit are direct. */
        s_key1_final_parallel_align_delta_mm_s = 0;
    }
    s_status.key1_final_parallel_align_delta_mm_s =
        s_key1_final_parallel_align_delta_mm_s;
}

static void reset_key3_post_a_transition(void)
{
    s_key3_post_a_slewed_speed_mm_s = 0;
    s_key3_post_a_slewed_speed_q8 = 0;
    s_key3_post_a_curve_ff_entry_mm_s = 0;
    s_key3_post_a_map_ff_entry_mrad_s = 0;
    s_key3_post_a_curve_ff_blend_remaining_ms = 0U;
    s_status.key3_post_a_speed_transition_active = false;
    s_status.key3_post_a_entry_target_mm_s = 0;
    s_status.key3_post_a_entry_actual_mm_s = 0;
    s_status.key3_post_a_request_speed_mm_s = 0;
    s_status.key3_post_a_slewed_speed_mm_s = 0;
    s_status.key3_post_a_speed_delta_per_tick = 0;
    s_status.key3_post_a_accel_limit_active = false;
    s_status.key3_post_a_curve_ff_blend_active = false;
    s_status.key3_post_a_curve_ff_blend_remaining_ms = 0U;
}

static void latch_key3_post_a_transition(void)
{
    int32_t entry_target = maximum_i32(s_status.center_target_mm_s, 0);
    int32_t entry_actual = maximum_i32(s_status.center_actual_mm_s, 0);
    int32_t actual_ceiling;

    if (entry_actual >
        (INT32_MAX - KEY3_POST_A_ENTRY_ACTUAL_HEADROOM_MM_S)) {
        actual_ceiling = INT32_MAX;
    } else {
        actual_ceiling =
            entry_actual + KEY3_POST_A_ENTRY_ACTUAL_HEADROOM_MM_S;
    }
    s_key3_post_a_slewed_speed_mm_s =
        (entry_target < actual_ceiling) ? entry_target : actual_ceiling;
    s_key3_post_a_slewed_speed_q8 =
        s_key3_post_a_slewed_speed_mm_s * KEY3_POST_A_SPEED_Q_ONE;
    s_key3_post_a_curve_ff_entry_mm_s =
        s_status.curve_feedforward_mm_s;
    s_key3_post_a_map_ff_entry_mrad_s =
        s_status.map_feedforward_mrad_s;
    s_key3_post_a_curve_ff_blend_remaining_ms =
        KEY3_POST_A_CURVE_FF_BLEND_MS;
    s_status.key3_post_a_speed_transition_active = true;
    s_status.key3_post_a_entry_target_mm_s = entry_target;
    s_status.key3_post_a_entry_actual_mm_s = entry_actual;
    s_status.key3_post_a_request_speed_mm_s =
        KEY3_POST_A_CRUISE_SPEED_MM_S;
    s_status.key3_post_a_slewed_speed_mm_s =
        s_key3_post_a_slewed_speed_mm_s;
    s_status.key3_post_a_speed_delta_per_tick = 0;
    s_status.key3_post_a_accel_limit_active = false;
    s_status.key3_post_a_curve_ff_blend_active =
        KEY3_POST_A_CURVE_FF_BLEND_MS > 0U;
    s_status.key3_post_a_curve_ff_blend_remaining_ms =
        KEY3_POST_A_CURVE_FF_BLEND_MS;
}

static void apply_key3_post_a_transition(line_command_t *command)
{
    int32_t request;
    int32_t previous_speed;
    int32_t requested_delta_q8;
    int32_t applied_delta_q8;
    int32_t request_q8;

    if ((s_status.task_mode != H_TASK_KEY3_STABLE_FULL_LAP) ||
        !s_status.key3_post_a_pass_active) {
        s_status.key3_post_a_speed_transition_active = false;
        s_status.key3_post_a_speed_delta_per_tick = 0;
        s_status.key3_post_a_accel_limit_active = false;
        s_status.key3_post_a_curve_ff_blend_active = false;
        s_status.key3_post_a_curve_ff_blend_remaining_ms = 0U;
        return;
    }

    request = s_status.post_pass_speed_target_mm_s;
    if (request < 0) {
        request = 0;
    }
    request_q8 = request * KEY3_POST_A_SPEED_Q_ONE;
    requested_delta_q8 =
        request_q8 - s_key3_post_a_slewed_speed_q8;
    applied_delta_q8 = clamp_i32(
        requested_delta_q8,
        -(KEY3_POST_A_SLEW_DOWN_MM_S_PER_TICK *
          KEY3_POST_A_SPEED_Q_ONE),
        KEY3_POST_A_SLEW_UP_Q8_PER_TICK);
    previous_speed = s_key3_post_a_slewed_speed_mm_s;
    s_key3_post_a_slewed_speed_q8 += applied_delta_q8;
    s_key3_post_a_slewed_speed_mm_s =
        (s_key3_post_a_slewed_speed_q8 +
         (KEY3_POST_A_SPEED_Q_ONE / 2L)) /
        KEY3_POST_A_SPEED_Q_ONE;
    command->center_target_mm_s = s_key3_post_a_slewed_speed_mm_s;
    command->linear_mm_s = s_key3_post_a_slewed_speed_mm_s;
    s_status.key3_post_a_request_speed_mm_s = request;
    s_status.key3_post_a_slewed_speed_mm_s =
        s_key3_post_a_slewed_speed_mm_s;
    s_status.key3_post_a_speed_delta_per_tick =
        s_key3_post_a_slewed_speed_mm_s - previous_speed;
    s_status.key3_post_a_accel_limit_active =
        applied_delta_q8 != requested_delta_q8;
    s_status.key3_post_a_speed_transition_active =
        s_key3_post_a_slewed_speed_q8 != request_q8;

    if (s_key3_post_a_curve_ff_blend_remaining_ms > 0U) {
        uint32_t remaining =
            s_key3_post_a_curve_ff_blend_remaining_ms;
        uint32_t tick_ms = CONTROL_PERIOD_US / 1000U;
        uint16_t retain_linear_q10 = (uint16_t)(
            ((uint64_t)remaining * SPEED_SCALE_FULL_Q10) /
            KEY3_POST_A_CURVE_FF_BLEND_MS);
        uint16_t retain_q10 =
            smoothstep_scale_q10(retain_linear_q10);

        command->curve_feedforward_mm_s = scale_q10(
            s_key3_post_a_curve_ff_entry_mm_s, retain_q10);
        command->map_feedforward_mrad_s = scale_q10(
            s_key3_post_a_map_ff_entry_mrad_s, retain_q10);
        command->angular_mrad_s =
            command->map_feedforward_mrad_s +
            command->line_correction_mrad_s;
        s_status.key3_post_a_curve_ff_blend_active = true;
        s_status.key3_post_a_curve_ff_blend_remaining_ms = remaining;
        s_key3_post_a_curve_ff_blend_remaining_ms =
            (remaining > tick_ms) ? (remaining - tick_ms) : 0U;
    } else {
        s_status.key3_post_a_curve_ff_blend_active = false;
        s_status.key3_post_a_curve_ff_blend_remaining_ms = 0U;
    }
}

static void command_to_speed_targets(const line_command_t *command,
                                     int32_t yaw_correction_mm_s,
                                     int32_t *left_mm_s,
                                     int32_t *right_mm_s)
{
    int32_t left_raw = command->center_target_mm_s +
        command->curve_feedforward_mm_s +
        command->line_correction_speed_mm_s -
        yaw_correction_mm_s;
    int32_t right_raw = command->center_target_mm_s -
        command->curve_feedforward_mm_s -
        command->line_correction_speed_mm_s +
        yaw_correction_mm_s;
    int32_t steering_before_limit;
    int32_t wheel_target_max =
        ((s_status.task_mode ==
          H_TASK_KEY1_FAST_LAP_STOP_A) &&
         (command->key1_wheel_target_max_mm_s > 0)) ?
        command->key1_wheel_target_max_mm_s :
        WHEEL_TARGET_MAX_MM_S;
    int32_t largest;

    s_status.stable_start_sync_error_mm_s = 0;
    s_status.stable_start_sync_corr_mm_s = 0;
    s_status.stable_start_min_wheel_applied = false;
    if (stable_task_startup_enabled() &&
        !s_status.stable_start_complete &&
        (s_status.stable_start_state != STARTUP_LINE_ACQUIRE) &&
        (s_status.run_time_ms >= STABLE_START_SYNC_ENABLE_MS) &&
        (s_status.run_time_ms < STABLE_START_SYNC_DISABLE_MS) &&
        (command->mode == LINE_MODE_TRACK)) {
        int32_t sync_error =
            s_status.right_speed_mm_s - s_status.left_speed_mm_s;
        int32_t sync_correction = clamp_i32(
            (int32_t)(((int64_t)sync_error *
                       STABLE_START_SYNC_K_NUM) /
                      STABLE_START_SYNC_K_DEN),
            -STABLE_START_SYNC_MAX_MM_S,
            STABLE_START_SYNC_MAX_MM_S);

        left_raw += sync_correction;
        right_raw -= sync_correction;
        s_status.stable_start_sync_error_mm_s = sync_error;
        s_status.stable_start_sync_corr_mm_s = sync_correction;
    }
    update_key1_final_parallel_alignment(
        command, &left_raw, &right_raw);
    steering_before_limit = left_raw - right_raw;
    s_status.steering_limited_by_saturation = false;
    s_status.center_speed_preserved = false;
    s_status.inner_speed_limit_active = false;
    s_status.inner_limit_side = INNER_LIMIT_SIDE_NONE;
    s_status.inner_limit_value_mm_s = 0;
    s_status.inner_limit_preserved_steering = true;
    s_status.inner_limit_steering_lost = false;
    s_status.key1_wheel_target_max_mm_s =
        (s_status.task_mode ==
         H_TASK_KEY1_FAST_LAP_STOP_A) ?
        wheel_target_max : WHEEL_TARGET_MAX_MM_S;
    s_status.key1_wheel_target_limit_active = false;
    s_status.wheel_target_scale_permille = 1000U;
    /*
     * The line controller already fades its own correction during launch, but
     * yaw feedback and wheel-speed synchronization are added afterwards.  Cap
     * their combined result here so a transient line offset cannot turn into
     * a large left/right acceleration split while carrying the ball.
     */
    if (stable_task_startup_enabled() &&
        !s_status.stable_start_complete &&
        (s_status.stable_start_state != STARTUP_LINE_ACQUIRE) &&
        (command->mode == LINE_MODE_TRACK)) {
        int32_t center = (left_raw + right_raw) / 2;
        int32_t steering = (left_raw - right_raw) / 2;
        int32_t steering_limit = (int32_t)(
            ((int64_t)maximum_i32(center, 0) *
             STABLE_START_STEER_RATIO_PERCENT) / 100LL);
        int32_t limited_steering;

        if (steering_limit > STABLE_START_TOTAL_STEER_MAX_MM_S) {
            steering_limit = STABLE_START_TOTAL_STEER_MAX_MM_S;
        }
        limited_steering = clamp_i32(
            steering, -steering_limit, steering_limit);
        if (limited_steering != steering) {
            left_raw = center + limited_steering;
            right_raw = center - limited_steering;
            s_status.steering_limited_by_saturation = true;
            s_status.center_speed_preserved = true;
        }
    }
    s_status.wheel_target_raw_left_mm_s = left_raw;
    s_status.wheel_target_raw_right_mm_s = right_raw;
    /*
     * Preserve the requested left/right ratio before applying the inner-wheel
     * floor. This makes the KEY1 task limit a true common software cap.
     */
    largest = maximum_i32(
        maximum_i32(left_raw, 0), maximum_i32(right_raw, 0));
    if (largest > wheel_target_max) {
        s_status.wheel_target_scale_permille =
            (uint16_t)(((int64_t)wheel_target_max * 1000LL) /
                       largest);
        left_raw = (int32_t)(
            ((int64_t)left_raw * wheel_target_max) / largest);
        right_raw = (int32_t)(
            ((int64_t)right_raw * wheel_target_max) / largest);
        s_status.steering_limited_by_saturation = true;
        s_status.key1_wheel_target_limit_active =
            s_status.task_mode ==
            H_TASK_KEY1_FAST_LAP_STOP_A;
    }
    if (command->min_inner_speed_active &&
        (command->min_inner_speed_mm_s > 0)) {
        if (command->individual_inner_limit) {
            /*
             * Clamp only the wheel that is actually on the inside of the
             * requested turn.  Do not rebuild both targets around the center:
            * doing so erased all steering whenever center == minimum.
             */
            if (steering_before_limit > 0) {
                if (right_raw < command->min_inner_speed_mm_s) {
                    right_raw = command->min_inner_speed_mm_s;
                    s_status.inner_speed_limit_active = true;
                    s_status.inner_limit_side =
                        INNER_LIMIT_SIDE_RIGHT;
                    s_status.inner_limit_value_mm_s =
                        command->min_inner_speed_mm_s;
                }
                if (left_raw > wheel_target_max) {
                    left_raw = wheel_target_max;
                    s_status.steering_limited_by_saturation = true;
                    s_status.key1_wheel_target_limit_active =
                        s_status.task_mode ==
                        H_TASK_KEY1_FAST_LAP_STOP_A;
                }
            } else if (steering_before_limit < 0) {
                if (left_raw < command->min_inner_speed_mm_s) {
                    left_raw = command->min_inner_speed_mm_s;
                    s_status.inner_speed_limit_active = true;
                    s_status.inner_limit_side =
                        INNER_LIMIT_SIDE_LEFT;
                    s_status.inner_limit_value_mm_s =
                        command->min_inner_speed_mm_s;
                }
                if (right_raw > wheel_target_max) {
                    right_raw = wheel_target_max;
                    s_status.steering_limited_by_saturation = true;
                    s_status.key1_wheel_target_limit_active =
                        s_status.task_mode ==
                        H_TASK_KEY1_FAST_LAP_STOP_A;
                }
            }
        } else {
            int32_t steering = (left_raw - right_raw) / 2;
            int32_t steering_limit =
                command->center_target_mm_s -
                command->min_inner_speed_mm_s;
            int32_t outer_headroom =
                wheel_target_max -
                command->center_target_mm_s;
            int32_t limited_steering;

            if (steering_limit < 0) {
                steering_limit = 0;
            }
            if (outer_headroom < 0) {
                outer_headroom = 0;
            }
            if (outer_headroom < steering_limit) {
                steering_limit = outer_headroom;
            }
            limited_steering =
                clamp_i32(steering, -steering_limit, steering_limit);
            if (limited_steering != steering) {
                left_raw =
                    command->center_target_mm_s + limited_steering;
                right_raw =
                    command->center_target_mm_s - limited_steering;
                s_status.center_speed_preserved = true;
                s_status.inner_speed_limit_active = true;
                s_status.inner_limit_value_mm_s =
                    command->min_inner_speed_mm_s;
            }
        }
    }
    if (stable_task_startup_enabled() &&
        !s_status.stable_start_complete &&
        (s_status.stable_start_state != STARTUP_LINE_ACQUIRE) &&
        (command->mode == LINE_MODE_TRACK) &&
        (command->center_target_mm_s > 0)) {
        int32_t startup_min =
            (command->center_target_mm_s < STABLE_START_MIN_WHEEL_MM_S) ?
            command->center_target_mm_s : STABLE_START_MIN_WHEEL_MM_S;

        /* Ramp the anti-stall floor with the center command; never jump from
         * zero directly to the old fixed 60 mm/s floor. */
        if (left_raw < startup_min) {
            left_raw = startup_min;
            s_status.stable_start_min_wheel_applied = true;
        }
        if (right_raw < startup_min) {
            right_raw = startup_min;
            s_status.stable_start_min_wheel_applied = true;
        }
    }
    left_raw = maximum_i32(left_raw, 0);
    right_raw = maximum_i32(right_raw, 0);
    largest = maximum_i32(left_raw, right_raw);
    if (largest > wheel_target_max) {
        s_status.wheel_target_scale_permille =
            (uint16_t)(((int64_t)wheel_target_max * 1000LL) /
                       largest);
        left_raw = (int32_t)(
            ((int64_t)left_raw * wheel_target_max) / largest);
        right_raw = (int32_t)(
            ((int64_t)right_raw * wheel_target_max) / largest);
        s_status.steering_limited_by_saturation = true;
        s_status.key1_wheel_target_limit_active =
            s_status.task_mode ==
            H_TASK_KEY1_FAST_LAP_STOP_A;
    }
    if (steering_before_limit != 0) {
        int32_t steering_after_limit = left_raw - right_raw;

        s_status.inner_limit_preserved_steering =
            ((steering_before_limit > 0) &&
             (steering_after_limit > 0)) ||
            ((steering_before_limit < 0) &&
             (steering_after_limit < 0));
        s_status.inner_limit_steering_lost =
            !s_status.inner_limit_preserved_steering;
    }
    *left_mm_s = left_raw;
    *right_mm_s = right_raw;
}

static void begin_direction_check(void)
{
    s_direction_check_ticks = 0U;
    s_left_mismatch_ticks = 0U;
    s_right_mismatch_ticks = 0U;
    s_status.direction_check_active = true;
}

static bool update_mismatch_counter(int32_t target_q8, int32_t measured_q8,
                                    uint8_t *counter)
{
    bool mismatch =
        ((target_q8 >= DIRECTION_TARGET_THRESHOLD_Q8) &&
         (measured_q8 <= -DIRECTION_MEASURED_THRESHOLD_Q8)) ||
        ((target_q8 <= -DIRECTION_TARGET_THRESHOLD_Q8) &&
         (measured_q8 >= DIRECTION_MEASURED_THRESHOLD_Q8));

    if (mismatch) {
        if (*counter < DIRECTION_MISMATCH_LIMIT_TICKS) {
            (*counter)++;
        }
    } else {
        *counter = 0U;
    }
    return *counter >= DIRECTION_MISMATCH_LIMIT_TICKS;
}

static bool update_stall_counter(int32_t target_q8, int32_t measured_q8,
                                 int32_t applied_pwm, uint16_t *counter)
{
    bool stalled =
        (abs_i32(target_q8) >= STALL_TARGET_THRESHOLD_Q8) &&
        (abs_i32(measured_q8) <= STALL_MEASURED_THRESHOLD_Q8) &&
        (abs_i32(applied_pwm) >= STALL_PWM_THRESHOLD_TICKS);

    if (stalled) {
        if (*counter < STALL_CONFIRM_TICKS) {
            (*counter)++;
        }
    } else {
        *counter = 0U;
    }
    return *counter >= STALL_CONFIRM_TICKS;
}

static bool direction_feedback_failed(void)
{
    if (!s_status.direction_check_active) {
        return s_status.left_direction_fault ||
               s_status.right_direction_fault;
    }
    if (update_mismatch_counter(s_status.left_target_q8,
                                s_status.left_measured_q8,
                                &s_left_mismatch_ticks)) {
        s_status.left_direction_fault = true;
    }
    if (update_mismatch_counter(s_status.right_target_q8,
                                s_status.right_measured_q8,
                                &s_right_mismatch_ticks)) {
        s_status.right_direction_fault = true;
    }
    s_direction_check_ticks++;
    if (s_direction_check_ticks >= DIRECTION_CHECK_WINDOW_TICKS) {
        s_status.direction_check_active = false;
    }
    return s_status.left_direction_fault ||
           s_status.right_direction_fault;
}

static bool finish_marker_candidate(const yahboom_ir8_sample_t *line)
{
    uint8_t black;

    if ((line == 0) || !line->communication_ok) {
        return false;
    }
    black = line->raw_black_mask;
    return (line->raw_active_count >= A_MARKER_INSTANT_MIN_COUNT) &&
           ((black & 0x07U) != 0U) &&
           ((black & 0x18U) != 0U) &&
           ((black & 0xE0U) != 0U);
}

static void reset_start_valid_history(void)
{
    uint8_t i;

    s_start_valid_count = 0U;
    s_start_valid_index = 0U;
    for (i = 0U; i < START_VALID_MIN_SAMPLES; ++i) {
        s_start_valid_ticks[i] = 0U;
    }
}

static void update_start_readiness(const yahboom_ir8_sample_t *line)
{
    bool recent_enough = false;

    if (!line->communication_ok) {
        reset_start_valid_history();
        s_status.sensor_start_ready = false;
        return;
    }

    if (line->new_frame && line->raw_line_valid) {
        s_start_valid_ticks[s_start_valid_index] =
            s_status.control_ticks;
        s_start_valid_index++;
        if (s_start_valid_index >= START_VALID_MIN_SAMPLES) {
            s_start_valid_index = 0U;
        }
        if (s_start_valid_count < START_VALID_MIN_SAMPLES) {
            s_start_valid_count++;
        }
    }

    if (s_start_valid_count >= START_VALID_MIN_SAMPLES) {
        uint32_t oldest_tick =
            s_start_valid_ticks[s_start_valid_index];
        recent_enough =
            (uint32_t)(s_status.control_ticks - oldest_tick) <=
            START_VALID_WINDOW_TICKS;
    }
    if (!recent_enough &&
        (s_start_valid_count >= START_VALID_MIN_SAMPLES)) {
        reset_start_valid_history();
    }
    s_status.sensor_start_ready =
        s_status.sensor_warmup_done && recent_enough;
}

static void set_start_rejected(start_reason_t reason)
{
    s_status.start_state = START_STATE_REJECTED;
    s_status.start_accept = false;
    s_status.start_reason = reason;
}

static void update_steer_response_diagnostic(void)
{
    int32_t magnitude = abs_i32(s_status.line_error);
    int8_t error_sign =
        (s_status.line_error > 0) ? 1 :
        ((s_status.line_error < 0) ? -1 : 0);
    int8_t correction_sign =
        (s_status.line_correction_speed_mm_s > 0) ? 1 :
        ((s_status.line_correction_speed_mm_s < 0) ? -1 : 0);
    int8_t expected_sign =
        (int8_t)(error_sign * (int8_t)LINE_STEER_SIGN);

    if ((s_status.task_mode != H_TASK_KEY1_FAST_LAP_STOP_A) ||
        !s_status.line_valid ||
        (s_status.line_mode != LINE_MODE_TRACK) ||
        ((s_status.track_segment != TRACK_PHASE_AB_STRAIGHT) &&
         (s_status.track_segment != TRACK_PHASE_CD_STRAIGHT)) ||
        (s_status.line_zone == LINE_ZONE_EDGE_WARNING) ||
        (s_status.line_zone == LINE_ZONE_LOST) ||
        (magnitude <= STEER_RESPONSE_ERROR_MIN) ||
        (correction_sign != expected_sign)) {
        s_steer_response_ticks = 0U;
        s_steer_response_sign = 0;
        s_steer_response_start_magnitude = 0;
        s_steer_response_previous_magnitude = 0;
        return;
    }
    if ((s_steer_response_ticks == 0U) ||
        (s_steer_response_sign != error_sign)) {
        s_steer_response_ticks = 1U;
        s_steer_response_sign = error_sign;
        s_steer_response_start_magnitude = magnitude;
        s_steer_response_previous_magnitude = magnitude;
        s_status.steer_error_magnitude_before = magnitude;
        return;
    }
    if (magnitude <= s_steer_response_previous_magnitude) {
        s_steer_response_ticks = 1U;
        s_steer_response_start_magnitude = magnitude;
        s_steer_response_previous_magnitude = magnitude;
        s_status.steer_error_magnitude_before = magnitude;
        return;
    }
    s_steer_response_previous_magnitude = magnitude;
    if (s_steer_response_ticks < STEER_RESPONSE_WINDOW_TICKS) {
        s_steer_response_ticks++;
    }
    if (s_steer_response_ticks >= STEER_RESPONSE_WINDOW_TICKS) {
        s_status.steer_error_magnitude_after = magnitude;
        s_status.steer_response_ok = false;
        s_status.steer_polarity_fault = true;
        s_steer_response_ticks = 1U;
        s_steer_response_start_magnitude = magnitude;
        s_steer_response_previous_magnitude = magnitude;
        s_status.steer_error_magnitude_before = magnitude;
    }
}

static void update_key1_speed_capability(void)
{
    bool stable_full_output =
        (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) &&
        s_status.line_valid &&
        (s_status.line_mode == LINE_MODE_TRACK) &&
        ((s_status.track_segment == TRACK_PHASE_AB_STRAIGHT) ||
         (s_status.track_segment == TRACK_PHASE_CD_STRAIGHT)) &&
        (s_status.line_zone != LINE_ZONE_EDGE_WARNING) &&
        !s_status.finish_approach &&
        !s_status.finish_braking &&
        (abs_i32(s_status.line_error) <=
         KEY1_CAPABILITY_ERROR_MAX) &&
        ((s_status.left_pwm >= KEY1_CAPABILITY_PWM_MIN) ||
         (s_status.right_pwm >= KEY1_CAPABILITY_PWM_MIN));

    if (!stable_full_output) {
        s_key1_capability_speed_sum = 0;
        s_key1_capability_left_speed_sum = 0;
        s_key1_capability_right_speed_sum = 0;
        s_key1_capability_sample_ticks = 0U;
        return;
    }
    s_key1_capability_speed_sum +=
        s_status.center_actual_mm_s;
    s_key1_capability_left_speed_sum +=
        s_status.left_speed_mm_s;
    s_key1_capability_right_speed_sum +=
        s_status.right_speed_mm_s;
    if (s_key1_capability_sample_ticks <
        KEY1_CAPABILITY_SAMPLE_TICKS) {
        s_key1_capability_sample_ticks++;
    }
    if (s_key1_capability_sample_ticks >=
        KEY1_CAPABILITY_SAMPLE_TICKS) {
        int32_t center_average = (int32_t)(
            s_key1_capability_speed_sum /
            KEY1_CAPABILITY_SAMPLE_TICKS);
        int32_t left_average = (int32_t)(
            s_key1_capability_left_speed_sum /
            KEY1_CAPABILITY_SAMPLE_TICKS);
        int32_t right_average = (int32_t)(
            s_key1_capability_right_speed_sum /
            KEY1_CAPABILITY_SAMPLE_TICKS);

        if (left_average >
            s_key1_speed_capability.left_max_speed_mm_s) {
            s_key1_speed_capability.left_max_speed_mm_s =
                left_average;
        }
        if (right_average >
            s_key1_speed_capability.right_max_speed_mm_s) {
            s_key1_speed_capability.right_max_speed_mm_s =
                right_average;
        }
        if (center_average >
            s_key1_speed_capability.center_max_speed_mm_s) {
            s_key1_speed_capability.center_max_speed_mm_s =
                center_average;
        }
        s_key1_speed_capability.valid_sample_ms =
            KEY1_CAPABILITY_SAMPLE_MS;
        s_key1_speed_capability.valid = true;
        s_status.key1_measured_max_left_speed_mm_s =
            s_key1_speed_capability.left_max_speed_mm_s;
        s_status.key1_measured_max_right_speed_mm_s =
            s_key1_speed_capability.right_max_speed_mm_s;
        s_status.key1_measured_max_center_speed_mm_s =
            s_key1_speed_capability.center_max_speed_mm_s;
        s_status.key1_speed_capability_valid =
            s_key1_speed_capability.valid;
        s_status.key1_speed_capability_ok =
            s_key1_speed_capability.valid &&
            (s_key1_speed_capability.center_max_speed_mm_s >=
             (int32_t)s_status.key1_required_avg_speed_mm_s);
        s_key1_capability_speed_sum = 0;
        s_key1_capability_left_speed_sum = 0;
        s_key1_capability_right_speed_sum = 0;
        s_key1_capability_sample_ticks = 0U;
    }
}

static void update_saturation_diagnostic(void)
{
    if (s_status.left_speed_saturated ||
        s_status.right_speed_saturated) {
        if (s_saturation_ticks <
            (UINT32_MAX / (CONTROL_PERIOD_US / 1000U))) {
            s_saturation_ticks++;
        }
    } else {
        s_saturation_ticks = 0U;
    }
    s_status.saturation_duration_ms =
        s_saturation_ticks * (CONTROL_PERIOD_US / 1000U);
}

static void reset_key1_bc_cd_diagnostics(void)
{
    s_status.inner_limit_side = INNER_LIMIT_SIDE_NONE;
    s_status.inner_limit_value_mm_s = 0;
    s_status.inner_limit_preserved_steering = true;
    s_status.inner_limit_steering_lost = false;
    s_status.key1_bc_control_active = false;
    s_status.key1_bc_curve_ff_raw_mm_s = 0;
    s_status.key1_bc_line_corr_raw_mm_s = 0;
    s_status.key1_bc_line_corr_filtered_mm_s = 0;
    s_status.key1_bc_total_steer_raw_mm_s = 0;
    s_status.key1_bc_total_steer_limited_mm_s = 0;
    s_status.key1_bc_steer_min_active = false;
    s_status.key1_bc_steer_max_active = false;
    s_status.key1_bc_oscillation_active = false;
    s_status.key1_bc_osc_sign_cross_count = 0U;
    s_status.key1_bc_osc_hold_remaining_ms = 0U;
    s_status.key1_bc_cd_state = KEY1_BC_TRACK;
    s_status.key1_bc_exit_blend_remaining_mm = 0U;
    s_status.key1_cd_reacquire_active = false;
    s_status.key1_cd_reacquire_ms = 0U;
    s_status.key1_cd_center_confirm_ms = 0U;
    s_status.key1_arc_section = KEY1_ARC_SECTION_NONE;
    s_status.key1_arc_progress_permille = 0U;
    s_status.key1_arc_q1_active = false;
    s_status.key1_arc_curve_ff_raw_mm_s = 0;
    s_status.key1_arc_line_corr_raw_mm_s = 0;
    s_status.key1_arc_line_corr_filtered_mm_s = 0;
    s_status.key1_arc_total_steer_raw_mm_s = 0;
    s_status.key1_arc_total_steer_limited_mm_s = 0;
    s_status.key1_arc_steer_direction_preserved = true;
    s_status.key1_arc_steer_min_active = false;
    s_status.key1_arc_steer_max_active = false;
    s_status.key1_arc_edge_state = KEY1_ARC_EDGE_CLEAR;
    s_status.key1_arc_edge_enter_ms = 0U;
    s_status.key1_arc_edge_exit_ms = 0U;
    s_status.key1_arc_line_union_mask = 0U;
    s_status.key1_arc_last_valid_age_ms = 0U;
    s_status.key1_arc_line_grace_active = false;
    s_status.key1_arc_line_grace_ms = 0U;
    s_status.key1_phase_base_speed_mm_s = 0;
    s_status.key1_phase_request_speed_mm_s = 0;
    s_status.key1_slewed_center_speed_mm_s = 0;
    s_status.key1_phase_speed_blend_active = false;
    s_status.key1_speed_limit_reason = KEY1_SPEED_LIMIT_NONE;
    s_status.key1_wheel_target_max_mm_s =
        WHEEL_TARGET_MAX_MM_S;
    s_status.key1_wheel_target_limit_active = false;
    s_status.key1_fast_a_search_active = false;
    s_status.key1_finish_decel_stage =
        KEY1_FINISH_DECEL_NONE;
    s_status.key1_finish_entry_target_speed_mm_s =
        KEY1_VALIDATED_BRAKE_ENTRY_SPEED_MM_S;
    s_status.key1_finish_entry_actual_speed_mm_s = 0;
    s_status.key1_finish_entry_speed_ok = true;
    s_status.key1_finish_speed_governor_active = false;
}

static void stop_vehicle(bool safety_stop, line_mode_t terminal_mode,
                         stop_reason_t stop_reason)
{
    /* Every normal, completed, user, and fault stop drives the external
     * acceleration indication back to its safe inactive level. */
    maix_accel_signal_set(false);
    if (s_status.running) {
        latch_final_stop();
    }
    s_status.running = false;
    s_status.completed = (terminal_mode == LINE_MODE_COMPLETE);
    s_status.safety_stop = safety_stop;
    s_status.line_mode = terminal_mode;
    s_status.command_linear_mm_s = 0;
    s_status.command_angular_mrad_s = 0;
    s_status.map_feedforward_mrad_s = 0;
    s_status.line_correction_mrad_s = 0;
    s_status.line_integral = 0;
    s_status.center_target_mm_s = 0;
    s_status.center_actual_mm_s = 0;
    s_status.curve_feedforward_mm_s = 0;
    s_status.line_correction_speed_mm_s = 0;
    s_status.schedule_speed_boost_mm_s = 0;
    s_status.behind_schedule = false;
    s_status.key1_effective_center_target_mm_s = 0;
    s_status.key1_center_speed_priority = false;
    s_status.key1_steering_clamp_active = false;
    s_status.key1_min_inner_speed_applied_mm_s = 0;
    s_key1_final_parallel_align_delta_mm_s = 0;
    s_status.key1_final_parallel_align_active = false;
    s_status.key1_final_parallel_align_delta_mm_s = 0;
    s_status.key1_final_align_left_add_mm_s = 0;
    s_status.key1_final_align_right_sub_mm_s = 0;
    if (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) {
        s_status.key1_final_align_block_reason =
            s_status.key1_a_marker_confirmed ?
            KEY1_FINAL_ALIGN_BLOCK_MARKER_CONFIRMED :
            KEY1_FINAL_ALIGN_BLOCK_FINISH_HOLD;
    }
    s_status.key3_post_a_speed_transition_active = false;
    s_status.key3_post_a_speed_delta_per_tick = 0;
    s_status.key3_post_a_accel_limit_active = false;
    s_status.key3_post_a_curve_ff_blend_active = false;
    s_status.key3_post_a_curve_ff_blend_remaining_ms = 0U;
    reset_key1_bc_cd_diagnostics();
    s_status.left_target_q8 = 0;
    s_status.right_target_q8 = 0;
    s_status.left_target_mm_s = 0;
    s_status.right_target_mm_s = 0;
    s_status.wheel_target_raw_left_mm_s = 0;
    s_status.wheel_target_raw_right_mm_s = 0;
    s_status.wheel_target_scale_permille = 1000U;
    s_status.inner_speed_limit_active = false;
    s_status.left_pwm = 0;
    s_status.right_pwm = 0;
    s_status.control_mode = MOTION_CONTROL_STOP;
    s_status.target_base_pwm = 0;
    s_status.base_pwm = 0;
    s_status.correction_raw_pwm = 0;
    s_status.correction_limit_pwm = 0;
    s_status.correction_output_pwm = 0;
    s_status.left_trim_pwm = 0;
    s_status.right_trim_pwm = 0;
    s_status.left_pre_limit_pwm = 0;
    s_status.right_pre_limit_pwm = 0;
    s_status.output_limit_pwm = 0;
    s_status.left_speed_error_mm_s = 0;
    s_status.right_speed_error_mm_s = 0;
    s_status.left_pwm_feedforward = 0;
    s_status.right_pwm_feedforward = 0;
    s_status.left_pwm_pi = 0;
    s_status.right_pwm_pi = 0;
    s_status.left_speed_saturated = false;
    s_status.right_speed_saturated = false;
    s_status.saturation_duration_ms = 0U;
    s_status.steering_limited_by_saturation = false;
    s_status.center_speed_preserved = false;
    s_status.imu_used = false;
    s_status.direction_check_active = false;
    s_status.stop_reason = stop_reason;
    if (safety_stop ||
        (stop_reason == STOP_REASON_KEY1_A_MARKER_STOP) ||
        (stop_reason == STOP_REASON_KEY2_B_PASSED_AND_STOPPED) ||
        (stop_reason ==
         STOP_REASON_KEY2_B_PASSED_AND_BC_MID_STOPPED) ||
        (stop_reason == STOP_REASON_KEY3_A_MARKER_STOP) ||
        (stop_reason == STOP_REASON_KEY3_A_PASSED_AND_STOPPED) ||
        (stop_reason ==
         STOP_REASON_KEY3_A_PASSED_AND_AB_MID_STOPPED)) {
        motion_controller_emergency_stop();
    } else {
        motion_controller_stop();
    }
    line_controller_stop();
    yaw_controller_reset();
}

/*
 * KEY1 与 KEY3 唯一的最终停车执行入口。触发位置仍由各自状态机决定，
 * 但目标清零、PI清零、PWM清零和保持状态完全一致。
 */
static void finish_stop_execute(h_task_mode_t task)
{
    stop_reason_t reason;

    if (task == H_TASK_KEY1_FAST_LAP_STOP_A) {
        reason = STOP_REASON_KEY1_A_MARKER_STOP;
        s_status.key1_finish_state = KEY1_FINISH_HOLD;
    } else if (task == H_TASK_KEY2_STABLE_AB) {
        reason =
            STOP_REASON_KEY2_B_PASSED_AND_BC_MID_STOPPED;
        s_status.key2_final_stop_ms = s_status.run_time_ms;
        s_status.key2_final_stop_distance_mm =
            s_status.lap_distance_mm;
    } else {
        reason =
            STOP_REASON_KEY3_A_PASSED_AND_AB_MID_STOPPED;
        s_status.key3_final_stop_ms = s_status.run_time_ms;
        s_status.key3_final_stop_distance_mm =
            s_status.lap_distance_mm;
    }

    stop_vehicle(false, LINE_MODE_STOP, reason);
    s_status.post_pass_speed_target_mm_s = 0;
    s_status.post_pass_timeout_remaining_ms = 0U;
    s_finish_hold_start_tick = s_status.control_ticks;
    s_status.completed = false;
    s_status.finish_stop_state = FINISH_STOP_HOLD;
    s_status.lap_state = LAP_STOPPING;
    if (task == H_TASK_KEY2_STABLE_AB) {
        s_status.key2_ab_state = KEY2_FINISH_HOLD;
    }
    s_status.finish_hold_ms = FINISH_HOLD_MS;
    s_status.finish_hold_remaining_ms = FINISH_HOLD_MS;
    if (task != H_TASK_KEY2_STABLE_AB) {
        s_status.lap_time_latched = true;
    }
    s_status.motor_zero_confirmed =
        (motor_driver_get_left_pwm() == 0) &&
        (motor_driver_get_right_pwm() == 0);
}

static bool service_finish_hold(void)
{
    uint32_t elapsed_ticks;
    uint32_t elapsed_ms;

    if (s_status.finish_stop_state != FINISH_STOP_HOLD) {
        return false;
    }
    motion_controller_emergency_stop();
    elapsed_ticks =
        s_status.control_ticks - s_finish_hold_start_tick;
    elapsed_ms = elapsed_ticks * (CONTROL_PERIOD_US / 1000U);
    s_status.run_time_ms += CONTROL_PERIOD_US / 1000U;
    s_status.left_target_mm_s = 0;
    s_status.right_target_mm_s = 0;
    s_status.wheel_target_raw_left_mm_s = 0;
    s_status.wheel_target_raw_right_mm_s = 0;
    s_status.wheel_target_scale_permille = 1000U;
    s_status.inner_speed_limit_active = false;
    s_status.left_target_q8 = 0;
    s_status.right_target_q8 = 0;
    s_status.left_pwm = motor_driver_get_left_pwm();
    s_status.right_pwm = motor_driver_get_right_pwm();
    s_status.motor_zero_confirmed =
        (s_status.left_pwm == 0) && (s_status.right_pwm == 0);
    s_status.finish_hold_remaining_ms =
        (elapsed_ms < FINISH_HOLD_MS) ?
        (FINISH_HOLD_MS - elapsed_ms) : 0U;
    if (elapsed_ticks < FINISH_HOLD_TICKS) {
        return true;
    }
    s_status.finish_stop_state = FINISH_STOP_COMPLETE;
    s_status.lap_state = LAP_COMPLETE;
    if (s_status.task_mode == H_TASK_KEY2_STABLE_AB) {
        s_status.key2_ab_state = KEY2_COMPLETE;
    }
    s_status.line_mode = LINE_MODE_COMPLETE;
    s_status.completed = true;
    return false;
}

static void start_vehicle(bool have_imu, h_task_mode_t task,
                           key_mode_t key_mode, run_profile_t profile,
                           const yahboom_ir8_sample_t *line)
{
    bool on_finish_marker = finish_marker_candidate(line);
    int32_t left_start = encoder_get_left_total();
    int32_t right_start = encoder_get_right_total();
    int32_t start_position =
        line->raw_line_valid ? line->raw_position : line->position;
    bool startup_acquire =
        on_finish_marker || !line->raw_line_valid ||
        !line->line_valid ||
        (abs_i32(start_position) >= START_POSITION_MAX_ABS);
    task_timing_state_t *timing = timing_for_task(task);

    /* Remain low while startup line acquisition is pending. The ISR asserts
     * the signal immediately before the first accelerating motor command. */
    maix_accel_signal_set(false);
    reset_task_timing(timing, monotonic_ms());
    s_motion_start_confirm_ticks = 0U;
    s_key1_final_heading_ok_ticks = 0U;
    s_key1_final_align_start_ms = 0U;
    s_key1_final_align_start_mm = 0U;
    reset_key3_post_a_transition();
    (void)have_imu;
    s_status.completed = false;
    s_status.safety_stop = false;
    s_status.left_direction_fault = false;
    s_status.right_direction_fault = false;
    s_status.left_stall_fault = false;
    s_status.right_stall_fault = false;
    s_left_stall_ticks = 0U;
    s_right_stall_ticks = 0U;
    s_status.left_stall_ticks = 0U;
    s_status.right_stall_ticks = 0U;
    s_status.left_measured_q8 = 0;
    s_status.right_measured_q8 = 0;
    s_status.left_speed_mm_s = 0;
    s_status.right_speed_mm_s = 0;
    s_status.left_target_mm_s = 0;
    s_status.right_target_mm_s = 0;
    s_status.wheel_target_raw_left_mm_s = 0;
    s_status.wheel_target_raw_right_mm_s = 0;
    s_status.wheel_target_scale_permille = 1000U;
    s_status.inner_speed_limit_active = false;
    s_status.left_speed_error_mm_s = 0;
    s_status.right_speed_error_mm_s = 0;
    s_status.left_pwm_feedforward = 0;
    s_status.right_pwm_feedforward = 0;
    s_status.left_pwm_pi = 0;
    s_status.right_pwm_pi = 0;
    s_status.left_speed_saturated = false;
    s_status.right_speed_saturated = false;
    s_status.saturation_duration_ms = 0U;
    s_status.steering_limited_by_saturation = false;
    s_status.center_speed_preserved = false;
    s_status.control_position = start_position;
    s_status.center_target_mm_s = 0;
    s_status.center_actual_mm_s = 0;
    s_status.curve_feedforward_mm_s = 0;
    s_status.line_correction_speed_mm_s = 0;
    s_status.line_oscillation_active = false;
    s_status.line_error_sign_change_count = 0U;
    s_status.edge_mode_toggle_count = 0U;
    s_status.command_oscillation_active = false;
    s_status.command_oscillation_reason =
        COMMAND_OSC_REASON_NONE;
    s_status.center_target_delta_mm_s = 0;
    s_status.line_correction_delta_mm_s = 0;
    s_status.wheel_target_diff_delta_mm_s = 0;
    s_status.schedule_progress_permille = 0;
    s_status.schedule_speed_boost_mm_s = 0;
    s_status.behind_schedule = false;
    s_status.key1_effective_center_target_mm_s = 0;
    s_status.key1_progress_error_permille = 0;
    s_status.key1_progress_boost_allowed = false;
    s_status.key1_progress_boost_block_reason =
        KEY1_BOOST_BLOCK_NOT_KEY1;
    s_status.key1_center_speed_priority = false;
    s_status.key1_steering_clamp_active = false;
    s_status.key1_min_inner_speed_applied_mm_s = 0;
    reset_key1_bc_cd_diagnostics();
    s_status.score_deadline_ms =
        (task == H_TASK_KEY1_FAST_LAP_STOP_A) ?
        KEY1_SCORE_DEADLINE_MS :
        ((task == H_TASK_KEY2_STABLE_AB) ?
         KEY2_SCORE_DEADLINE_MS : KEY3_SCORE_DEADLINE_MS);
    s_status.score_overtime = false;
    s_status.safety_timeout_ms =
        (task == H_TASK_KEY1_FAST_LAP_STOP_A) ?
        KEY1_SAFETY_TIMEOUT_MS :
        ((task == H_TASK_KEY2_STABLE_AB) ?
         KEY2_SAFETY_TIMEOUT_MS : KEY3_SAFETY_TIMEOUT_MS);
    s_status.lap_distance_mm = 0U;
    s_status.left_distance_mm = 0U;
    s_status.right_distance_mm = 0U;
    s_status.run_time_ms = 0U;
    s_status.key_mode = key_mode;
    s_status.task_mode = task;
    s_status.run_profile = profile;
    s_status.start_state = startup_acquire ?
        START_STATE_ACQUIRE : START_STATE_TRACK;
    s_status.start_accept = true;
    s_status.start_reason = on_finish_marker ?
        START_REASON_FINISH_MARKER :
        (startup_acquire ? START_REASON_EDGE_ACQUIRE :
                           START_REASON_VALID_LINE);
    s_status.started_on_finish_marker = on_finish_marker;
    s_status.lap_state =
        ((task == H_TASK_KEY1_FAST_LAP_STOP_A) ||
         (task == H_TASK_KEY3_STABLE_FULL_LAP)) ?
        (on_finish_marker ? LAP_WAIT_DEPART : LAP_ARMING) :
        LAP_IDLE;
    s_status.key2_ab_state =
        (task == H_TASK_KEY2_STABLE_AB) ?
        KEY2_TRACK_TO_B : KEY2_AB_IDLE;
    s_status.lap_armed = false;
    s_status.lap_count = 0U;
    s_status.lap_time_ms = 0U;
    s_status.finish_candidate = on_finish_marker;
    s_status.finish_confirm_ms = 0U;
    s_status.marker_union_mask = line->raw_black_mask;
    s_status.marker_peak_count = line->raw_active_count;
    s_status.marker_left_seen =
        (line->raw_black_mask & 0x07U) != 0U;
    s_status.marker_center_seen =
        (line->raw_black_mask & 0x18U) != 0U;
    s_status.marker_right_seen =
        (line->raw_black_mask & 0xE0U) != 0U;
    s_status.marker_level = on_finish_marker;
    s_status.marker_event_pulse = false;
    s_status.marker_latched = false;
    s_status.marker_rearmed = !on_finish_marker;
    s_status.marker_event_count = 0U;
    s_status.marker_event_distance_mm = 0U;
    s_status.finish_approach = false;
    s_status.a_search_active = false;
    s_status.a_marker_valid = false;
    s_status.a_search_enable_mm =
        s_finish_config.a_search_enable_mm;
    s_status.a_search_soft_end_mm =
        s_finish_config.a_search_soft_end_mm;
    s_status.a_search_hard_end_mm =
        s_finish_config.a_search_hard_end_mm;
    s_status.ab_target_mm = (task == H_TASK_KEY2_STABLE_AB) ?
        s_finish_config.key2_distance_target_mm : 0U;
    s_status.ab_time_ms = 0U;
    s_status.ab_passed = false;
    s_status.key2_distance_target_mm =
        (task == H_TASK_KEY2_STABLE_AB) ?
        s_finish_config.key2_distance_target_mm : 0U;
    s_status.key2_distance_remaining_mm =
        s_status.key2_distance_target_mm;
    s_status.key2_stop_triggered = false;
    s_status.key2_b_cross_latched = false;
    s_status.key2_b_cross_distance_mm = 0U;
    s_status.key2_b_cross_ms = 0U;
    s_status.key2_post_b_pass_active = false;
    s_status.key2_post_b_pass_target_mm =
        (task == H_TASK_KEY2_STABLE_AB) ?
        KEY2_POST_B_PASS_MM : 0U;
    s_status.key2_post_b_pass_travel_mm = 0U;
    s_status.key2_post_b_pass_remaining_mm =
        s_status.key2_post_b_pass_target_mm;
    s_status.key2_final_stop_distance_mm = 0U;
    s_status.key2_final_stop_ms = 0U;
    s_status.key2_bc_mid_target_distance_mm =
        (task == H_TASK_KEY2_STABLE_AB) ?
        KEY2_BC_MID_TARGET_DISTANCE_MM : 0U;
    s_status.key2_bc_progress_permille = 0U;
    s_status.key2_bc_mid_remaining_mm =
        s_status.key2_bc_mid_target_distance_mm;
    s_status.key2_bc_mid_decel_active = false;
    s_status.key3_a_marker_detected = false;
    s_status.key3_marker_distance_mm = 0U;
    s_status.key3_stop_target_mm = 0U;
    s_status.key3_post_a_remaining_mm = 0U;
    s_status.key3_a_cross_latched = false;
    s_status.key3_a_cross_distance_mm = 0U;
    s_status.key3_a_cross_ms = 0U;
    s_status.key3_post_a_pass_active = false;
    s_status.key3_post_a_pass_target_mm =
        (task == H_TASK_KEY3_STABLE_FULL_LAP) ?
        KEY3_POST_A_PASS_MM : 0U;
    s_status.key3_post_a_pass_travel_mm = 0U;
    s_status.key3_post_a_pass_remaining_mm =
        s_status.key3_post_a_pass_target_mm;
    s_status.key3_final_stop_distance_mm = 0U;
    s_status.key3_final_stop_ms = 0U;
    s_status.key3_ab_mid_target_mm = 0U;
    s_status.key3_ab_mid_remaining_mm =
        (task == H_TASK_KEY3_STABLE_FULL_LAP) ?
        KEY3_POST_A_TO_AB_MID_MM : 0U;
    s_status.key3_ab_mid_decel_active = false;
    s_status.post_pass_speed_target_mm_s = 0;
    s_status.post_pass_timeout_remaining_ms = 0U;
    s_status.post_pass_timeout = false;
    s_status.post_pass_encoder_stall = false;
    s_stable_start_line_confirm_ticks = 0U;
    s_stable_start_speed_stable_ticks = 0U;
    s_stable_start_filtered_position = start_position;
    s_status.stable_start_state =
        ((task == H_TASK_KEY2_STABLE_AB) ||
         (task == H_TASK_KEY3_STABLE_FULL_LAP)) ?
        STARTUP_LINE_ACQUIRE : STARTUP_NORMAL_TRACK;
    s_status.stable_start_line_confirm_ms = 0U;
    s_status.stable_start_steer_limit_mm_s = 0;
    s_status.stable_start_steer_scale_permille =
        (task == H_TASK_KEY1_FAST_LAP_STOP_A) ? 1000U : 0U;
    s_status.stable_start_sync_error_mm_s = 0;
    s_status.stable_start_sync_corr_mm_s = 0;
    s_status.stable_start_min_wheel_applied = false;
    s_status.stable_start_complete =
        task == H_TASK_KEY1_FAST_LAP_STOP_A;
    s_status.key3_odom_fallback_active = false;
    s_status.key1_predicted_a_marker_mm =
        (task == H_TASK_KEY1_FAST_LAP_STOP_A) ?
        s_finish_config.a_marker_calibrated_mm : 0U;
    s_status.key1_brake_trigger_mm =
        (task == H_TASK_KEY1_FAST_LAP_STOP_A) ?
        s_finish_config.key1_brake_trigger_mm : 0U;
    s_status.finish_stop_state = FINISH_STOP_IDLE;
    s_status.finish_hold_ms = FINISH_HOLD_MS;
    s_status.finish_hold_remaining_ms = 0U;
    s_status.lap_time_latched = false;
    s_status.motor_zero_confirmed = true;
    s_status.finish_marker_mm = 0U;
    /*
     * KEY1 has no final stop target until its independent marker gate
     * confirms the real baseline. The predicted distance remains available
     * only through key1_predicted_a_marker_mm for diagnostics and pre-braking.
     */
    s_status.finish_stop_target_mm = 0U;
    s_status.finish_brake_trigger_mm =
        s_status.key1_brake_trigger_mm;
    s_status.finish_distance_remaining_mm = 0U;
    s_status.finish_braking = false;
    s_status.stop_position_compensation_mm =
        (task == H_TASK_KEY1_FAST_LAP_STOP_A) ?
        -(int32_t)s_finish_config.key1_brake_lead_mm :
        ((task == H_TASK_KEY3_STABLE_FULL_LAP) ?
         -(int32_t)s_finish_config.key1_brake_lead_mm : 0);
    s_status.encoder_diff_mm = 0;
    s_status.encoder_diff_warn = false;
    s_status.line_zone = LINE_ZONE_CENTER;
    s_status.edge_warning = false;
    s_status.last_valid_error = 0;
    s_status.lost_recovery_direction = 0;
    s_status.lost_recovery_distance_mm = 0U;
    s_status.lost_timeout_limit_ms = LINE_LOST_TIMEOUT_MS;
    /*
     * No ball controller or reliable ball-error signal exists in this
     * project. KEY3 therefore deliberately leaves the external target alone.
     */
    s_status.ball_target_preserved =
        (task == H_TASK_KEY3_STABLE_FULL_LAP);
    s_status.ball_feedback_available = false;
    s_status.ball_error_mm = 0;
    s_status.ball_speed_limit_active = false;
    s_status.stop_reason = STOP_REASON_NONE;
    s_status.steer_response_ok = true;
    s_status.steer_polarity_fault = false;
    s_status.steer_sign_applied = LINE_STEER_SIGN;
    s_status.steer_error_magnitude_before = 0;
    s_status.steer_error_magnitude_after = 0;
    s_status.key1_required_avg_speed_mm_s =
        (task == H_TASK_KEY1_FAST_LAP_STOP_A) ?
        KEY1_REQUIRED_AVG_SPEED_MM_S : 0U;
    s_status.key1_measured_max_left_speed_mm_s = 0;
    s_status.key1_measured_max_right_speed_mm_s = 0;
    s_status.key1_measured_max_center_speed_mm_s = 0;
    s_status.key1_speed_capability_valid = false;
    s_status.key1_speed_capability_ok = false;
    s_start_acquire_ticks = 0U;
    s_start_acquire_good_samples = 0U;
    s_start_acquire_frame_count = line->frame_count;
    s_lap_depart_ticks = 0U;
    s_saturation_ticks = 0U;
    s_steer_response_ticks = 0U;
    s_steer_response_sign = 0;
    s_steer_response_start_magnitude = 0;
    s_steer_response_previous_magnitude = 0;
    s_finish_hold_start_tick = 0U;
    s_key1_capability_speed_sum = 0;
    s_key1_capability_left_speed_sum = 0;
    s_key1_capability_right_speed_sum = 0;
    s_key1_capability_sample_ticks = 0U;
    s_key1_speed_capability.left_max_speed_mm_s = 0;
    s_key1_speed_capability.right_max_speed_mm_s = 0;
    s_key1_speed_capability.center_max_speed_mm_s = 0;
    s_key1_speed_capability.valid_sample_ms = 0U;
    s_key1_speed_capability.valid = false;
    s_run_left_start_total = left_start;
    s_run_right_start_total = right_start;
    reset_speed_measurement(left_start, right_start);
    reset_marker_detector(0U, on_finish_marker);
    reset_key1_marker_gate();
    s_status.cruise_scale_permille = 1000U;
    s_status.key3_base_center_speed_mm_s = 0;
    s_status.key3_scaled_center_speed_mm_s = 0;
    s_status.effective_pwm_max_ticks = 0;
    s_status.key2_ab_normal_speed_mm_s =
        (task == H_TASK_KEY2_STABLE_AB) ?
        KEY2_AB_NORMAL_SPEED_MM_S : 0;
    s_status.key2_pwm_max_effective =
        (task == H_TASK_KEY2_STABLE_AB) ?
        KEY2_PWM_MAX_TICKS : 0;
    s_status.key2_pwm_limit_active = false;
    motion_controller_set_gentle_start(true);
    motion_controller_start();
    line_controller_start(
        left_start, right_start, profile, false);
    s_status.yaw_mrad = 0;
    s_status.key1_start_heading_mdeg = 0;
    s_status.key1_current_heading_mdeg = 0;
    s_status.key1_heading_error_mdeg = 0;
    s_status.key1_gyro_z_mdps = 0;
    s_status.key1_encoder_heading_mdeg = 0;
    s_status.key1_heading_blend_permille = 0U;
    s_status.key1_heading_corr_mm_s = 0;
    s_status.key1_heading_align_active = false;
    s_status.key1_heading_align_ok = false;
    s_status.key1_final_align_active = false;
    s_status.key1_final_align_ms = 0U;
    s_status.key1_final_align_extra_mm = 0U;
    s_status.key1_heading_align_unavailable = false;
    s_yaw_fraction = 0;
    yaw_controller_reset();
    begin_direction_check();
    s_status.running = true;
    copy_task_timing_to_status();
}

static bool service_startup_acquire(const yahboom_ir8_sample_t *line)
{
    bool centered;

    if (s_status.start_state != START_STATE_ACQUIRE) {
        return true;
    }
    if (s_start_acquire_ticks < UINT16_MAX) {
        s_start_acquire_ticks++;
    }

    centered = line->line_valid && line->raw_line_valid &&
        !line->junction && !finish_marker_candidate(line) &&
        (abs_i32(line->raw_position) < START_POSITION_MAX_ABS);
    if (line->new_frame &&
        (line->frame_count != s_start_acquire_frame_count)) {
        s_start_acquire_frame_count = line->frame_count;
        if (centered) {
            if (s_start_acquire_good_samples <
                START_VALID_MIN_SAMPLES) {
                s_start_acquire_good_samples++;
            }
        } else {
            s_start_acquire_good_samples = 0U;
        }
    }
    if (s_start_acquire_good_samples >= START_VALID_MIN_SAMPLES) {
        s_status.start_state = START_STATE_TRACK;
        return true;
    }
    if (s_start_acquire_ticks >= START_ACQUIRE_TIMEOUT_TICKS) {
        s_status.start_state = START_STATE_REJECTED;
        s_status.start_reason = START_REASON_ACQUIRE_TIMEOUT;
        stop_vehicle(true, LINE_MODE_LOST_STOP,
                     STOP_REASON_START_ACQUIRE_TIMEOUT);
        return false;
    }
    return true;
}

static void prepare_finish_speed_limit(void)
{
    int32_t speed_limit = 0;
    uint32_t distance_mm = s_status.lap_distance_mm;
    bool post_pass_active = false;
    bool force_ab_phase = false;

    s_status.finish_braking = false;
    s_status.post_pass_speed_target_mm_s = 0;
    s_status.key2_bc_mid_decel_active = false;
    s_status.key3_ab_mid_decel_active = false;
    if (s_status.key2_post_b_pass_active) {
        uint32_t remaining_mm =
            (distance_mm < KEY2_BC_MID_TARGET_DISTANCE_MM) ?
            (KEY2_BC_MID_TARGET_DISTANCE_MM - distance_mm) : 0U;

        post_pass_active = true;
        s_status.key2_bc_mid_remaining_mm = remaining_mm;
        if (remaining_mm <= KEY2_BC_MID_CRAWL_DISTANCE_MM) {
            speed_limit = interpolate_speed_by_remaining(
                remaining_mm,
                KEY2_BC_MID_CRAWL_DISTANCE_MM,
                0U,
                KEY2_BC_MID_APPROACH_SPEED_MM_S,
                KEY2_BC_MID_CRAWL_SPEED_MM_S);
            s_status.key2_bc_mid_decel_active = true;
        } else if (remaining_mm <=
                   KEY2_BC_MID_DECEL_DISTANCE_MM) {
            speed_limit = interpolate_speed_by_remaining(
                remaining_mm,
                KEY2_BC_MID_DECEL_DISTANCE_MM,
                KEY2_BC_MID_CRAWL_DISTANCE_MM,
                KEY2_SPEED_STRAIGHT_MM_S,
                KEY2_BC_MID_APPROACH_SPEED_MM_S);
            s_status.key2_bc_mid_decel_active = true;
        }
        s_status.post_pass_speed_target_mm_s =
            (speed_limit > 0) ? speed_limit :
            KEY2_SPEED_STRAIGHT_MM_S;
    } else if (s_status.key3_post_a_pass_active) {
        uint32_t remaining_mm =
            s_status.key3_post_a_pass_remaining_mm;

        post_pass_active = true;
        force_ab_phase = true;
        if (remaining_mm <= KEY3_AB_MID_CRAWL_DISTANCE_MM) {
            speed_limit = interpolate_speed_by_remaining(
                remaining_mm,
                KEY3_AB_MID_CRAWL_DISTANCE_MM,
                0U,
                KEY3_AB_MID_APPROACH_SPEED_MM_S,
                KEY3_AB_MID_CRAWL_SPEED_MM_S);
            s_status.key3_ab_mid_decel_active = true;
        } else if (remaining_mm <=
                   KEY3_AB_MID_DECEL_DISTANCE_MM) {
            speed_limit = interpolate_speed_by_remaining(
                remaining_mm,
                KEY3_AB_MID_DECEL_DISTANCE_MM,
                KEY3_AB_MID_CRAWL_DISTANCE_MM,
                KEY3_POST_A_CRUISE_SPEED_MM_S,
                KEY3_AB_MID_APPROACH_SPEED_MM_S);
            s_status.key3_ab_mid_decel_active = true;
        } else {
            speed_limit = KEY3_POST_A_CRUISE_SPEED_MM_S;
        }
        s_status.post_pass_speed_target_mm_s = speed_limit;
    } else if (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) {
        s_status.finish_brake_trigger_mm =
            s_finish_config.key1_brake_trigger_mm;
        s_status.key1_finish_actual_speed_mm_s =
            s_status.center_actual_mm_s;
        if (s_status.key1_a_marker_confirmed) {
            s_status.finish_stop_target_mm =
                s_status.key1_actual_stop_target_mm;
            s_status.finish_distance_remaining_mm =
                (distance_mm < s_status.finish_stop_target_mm) ?
                (s_status.finish_stop_target_mm - distance_mm) : 0U;
            speed_limit = s_status.key1_final_align_active ?
                KEY1_FINAL_ALIGN_SPEED_MM_S :
                KEY1_MARKER_CANDIDATE_SPEED_MM_S;
            s_status.key1_finish_speed_state =
                KEY1_FINISH_SPEED_STOP;
            s_status.key1_marker_crawl_active = true;
            s_status.key1_marker_crawl_speed_mm_s = speed_limit;
            s_status.key1_finish_state = KEY1_FINISH_STOP_OFFSET;
            s_status.finish_braking = true;
        } else if (distance_mm >= KEY1_FINISH_SEARCH_ENTRY_MM) {
            if (s_status.key1_marker_candidate_active) {
                speed_limit = KEY1_MARKER_CANDIDATE_SPEED_MM_S;
                s_status.key1_finish_speed_state =
                    KEY1_FINISH_SPEED_MARKER_CANDIDATE;
                s_status.key1_finish_state =
                    KEY1_FINISH_MARKER_CONFIRMING;
            } else {
                speed_limit =
                    (distance_mm >= KEY1_MARKER_SEARCH_SOFT_END_MM) ?
                    KEY1_MARKER_CRAWL_MIN_SPEED_MM_S :
                    KEY1_MARKER_CRAWL_SPEED_MM_S;
                s_status.key1_finish_speed_state =
                    KEY1_FINISH_SPEED_MARKER_SEARCH;
                s_status.key1_finish_state =
                    KEY1_FINISH_MARKER_CRAWL;
            }
            s_status.finish_stop_target_mm = 0U;
            s_status.finish_distance_remaining_mm = 0U;
            s_status.finish_stop_state = FINISH_STOP_A_PREBRAKE;
            s_status.key1_marker_crawl_active = true;
            s_status.key1_marker_crawl_speed_mm_s = speed_limit;
            s_status.finish_braking = true;
        } else if (distance_mm >=
                   KEY1_FINISH_FAST_APPROACH_END_MM) {
            speed_limit = 0;
            s_status.finish_stop_state = FINISH_STOP_A_PREBRAKE;
            s_status.key1_finish_state = KEY1_FINISH_PREBRAKE;
            s_status.key1_finish_speed_state =
                KEY1_FINISH_SPEED_CONTROLLED_DECEL;
            s_status.key1_marker_crawl_active = true;
            s_status.key1_marker_crawl_speed_mm_s = speed_limit;
            s_status.finish_braking = true;
        } else if (distance_mm >= KEY1_FAST_A_SEARCH_END_MM) {
            s_status.finish_stop_state = FINISH_STOP_A_APPROACH;
            s_status.key1_finish_state = KEY1_FINISH_APPROACH;
            s_status.key1_finish_speed_state =
                KEY1_FINISH_SPEED_FAST_APPROACH;
            s_status.finish_braking = true;
            s_status.key1_marker_crawl_active = false;
            s_status.key1_marker_crawl_speed_mm_s = 0;
        } else {
            s_status.finish_stop_target_mm = 0U;
            s_status.finish_distance_remaining_mm = 0U;
            s_status.key1_finish_speed_state =
                KEY1_FINISH_SPEED_IDLE;
            s_status.key1_marker_crawl_active = false;
            s_status.key1_marker_crawl_speed_mm_s = 0;
        }
        s_status.key1_finish_request_speed_mm_s =
            (speed_limit > 0) ? speed_limit :
            s_status.key1_phase_request_speed_mm_s;
    } else if (s_status.task_mode ==
               H_TASK_KEY3_STABLE_FULL_LAP) {
        s_status.finish_stop_target_mm =
            s_finish_config.a_marker_calibrated_mm;
        s_status.finish_brake_trigger_mm =
            s_finish_config.key1_brake_trigger_mm;
        s_status.finish_distance_remaining_mm =
            (distance_mm < s_status.finish_stop_target_mm) ?
            (s_status.finish_stop_target_mm - distance_mm) : 0U;
        if (distance_mm >= s_finish_config.key1_brake_trigger_mm) {
            speed_limit = KEY1_FINAL_CRAWL_SPEED_MM_S;
            s_status.finish_stop_state = FINISH_STOP_A_PREBRAKE;
            s_status.finish_braking = true;
        } else if (distance_mm >=
                   s_finish_config.key1_approach_start_mm) {
            speed_limit = KEY1_FINAL_APPROACH_SPEED_MM_S;
            s_status.finish_stop_state = FINISH_STOP_A_APPROACH;
            s_status.finish_braking = true;
        } else if (distance_mm >=
                   s_finish_config.a_search_enable_mm) {
            speed_limit = KEY1_SPEED_A_SEARCH_MM_S;
        }
    }
    line_controller_set_post_pass(
        post_pass_active, force_ab_phase);
    line_controller_set_finish_speed_limit(speed_limit);
}

static bool finish_stop_controller_update(uint32_t run_time_ms,
                                          bool marker_event)
{
    uint32_t distance_mm = s_status.lap_distance_mm;

    if (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) {
        s_status.a_marker_valid =
            s_status.key1_a_marker_confirmed;
        if ((s_status.lap_state == LAP_ARMED) &&
            s_status.key1_a_marker_confirmed &&
            s_status.marker_latched) {
            s_status.lap_armed = false;
            s_status.lap_count = 1U;
            latch_score_event();
            s_status.lap_time_ms = s_status.score_elapsed_ms;
            s_status.lap_time_latched = true;
            s_status.finish_marker_mm =
                s_status.key1_confirmed_marker_mm;
            s_status.marker_event_distance_mm =
                s_status.key1_confirmed_marker_mm;
            s_status.key1_actual_stop_target_mm =
                saturating_add_u32(
                    s_status.key1_confirmed_marker_mm,
                    KEY1_MARKER_TO_STOP_OFFSET_MM);
            s_status.finish_stop_target_mm =
                s_status.key1_actual_stop_target_mm;
            s_status.finish_distance_remaining_mm =
                (distance_mm <
                 s_status.key1_actual_stop_target_mm) ?
                (s_status.key1_actual_stop_target_mm -
                 distance_mm) : 0U;
            s_status.key1_stop_source =
                KEY1_STOP_SOURCE_CONFIRMED_MARKER;
            s_status.key1_finish_state =
                KEY1_FINISH_MARKER_CONFIRMED;
            s_status.finish_stop_state =
                FINISH_STOP_MARKER_CONFIRMED;
            s_status.lap_state = LAP_STOPPING;
            s_status.key1_stop_immediate_after_confirm = true;
            s_status.key1_final_align_active = false;
            s_status.key1_final_align_ms = 0U;
            s_status.key1_final_align_extra_mm = 0U;
            s_key1_final_parallel_align_delta_mm_s = 0;
            s_status.key1_final_parallel_align_active = false;
            s_status.key1_final_parallel_align_delta_mm_s = 0;
            s_status.key1_final_align_left_add_mm_s = 0;
            s_status.key1_final_align_right_sub_mm_s = 0;
            s_status.key1_final_align_block_reason =
                KEY1_FINAL_ALIGN_BLOCK_MARKER_CONFIRMED;
            /*
             * Offset is zero for this task: do not run a crawl tick or enter
             * the legacy bounded final-alignment travel after confirmation.
             */
            finish_stop_execute(s_status.task_mode);
            return false;
        }
        if (s_status.lap_state == LAP_STOPPING) {
            if (distance_mm <
                s_status.key1_actual_stop_target_mm) {
                s_status.finish_distance_remaining_mm =
                    s_status.key1_actual_stop_target_mm -
                    distance_mm;
                s_status.key1_finish_state =
                    KEY1_FINISH_STOP_OFFSET;
            } else if (s_status.key1_a_marker_confirmed &&
                       (s_status.key1_stop_source ==
                        KEY1_STOP_SOURCE_CONFIRMED_MARKER)) {
                bool align_limit_reached;

                s_status.finish_distance_remaining_mm = 0U;
                if (!s_status.key1_final_align_active) {
                    if (s_status.key1_heading_align_unavailable ||
                        !s_status.imu_fresh ||
                        !s_status.imu_bias_ready ||
                        !s_status.line_valid ||
                        s_status.key1_heading_align_ok) {
                        finish_stop_execute(s_status.task_mode);
                        return false;
                    }
                    s_status.key1_final_align_active = true;
                    s_key1_final_align_start_ms = monotonic_ms();
                    s_key1_final_align_start_mm = distance_mm;
                    s_key1_final_heading_ok_ticks = 0U;
                }

                s_status.key1_final_align_ms = elapsed_ms_safe(
                    s_key1_final_align_start_ms, monotonic_ms());
                s_status.key1_final_align_extra_mm =
                    (distance_mm >= s_key1_final_align_start_mm) ?
                    (distance_mm - s_key1_final_align_start_mm) : 0U;
                if (s_status.key1_heading_align_ok) {
                    if (s_key1_final_heading_ok_ticks < UINT16_MAX) {
                        s_key1_final_heading_ok_ticks++;
                    }
                } else {
                    s_key1_final_heading_ok_ticks = 0U;
                }
                align_limit_reached =
                    (s_status.key1_final_align_ms >=
                     KEY1_FINAL_ALIGN_MAX_TIME_MS) ||
                    (s_status.key1_final_align_extra_mm >=
                     KEY1_FINAL_ALIGN_MAX_EXTRA_MM) ||
                    !s_status.line_valid ||
                    !s_status.imu_fresh ||
                    !s_status.imu_bias_ready;
                if ((((uint32_t)s_key1_final_heading_ok_ticks *
                      (CONTROL_PERIOD_US / 1000U)) >=
                     KEY1_FINAL_HEADING_CONFIRM_MS) ||
                    align_limit_reached) {
                    finish_stop_execute(s_status.task_mode);
                    return false;
                }
            }
        }
        return true;
    }

    if (s_status.task_mode != H_TASK_KEY3_STABLE_FULL_LAP) {
        return true;
    }

    if (s_status.lap_state == LAP_ARMED) {
        s_status.a_marker_valid =
            marker_event &&
            s_status.marker_rearmed &&
            (distance_mm >= s_finish_config.a_marker_min_distance_mm) &&
            ((s_status.track_segment == TRACK_PHASE_DA_ARC) ||
             (s_status.track_segment == TRACK_PHASE_A_SEARCH)) &&
            (s_status.finish_stop_state ==
             FINISH_STOP_A_PREBRAKE);
        if (s_status.a_marker_valid) {
            s_status.lap_armed = false;
            s_status.lap_count = 1U;
            latch_score_event();
            s_status.lap_time_ms = s_status.score_elapsed_ms;
            s_status.lap_time_latched = true;
            s_status.finish_marker_mm = distance_mm;
            s_status.marker_event_distance_mm = distance_mm;
            s_status.finish_stop_state =
                FINISH_STOP_MARKER_CONFIRMED;

            s_status.finish_approach = true;
            s_status.key3_a_marker_detected = true;
            s_status.key3_marker_distance_mm = distance_mm;
            s_status.key3_a_cross_latched = true;
            s_status.key3_a_cross_distance_mm = distance_mm;
            s_status.key3_a_cross_ms =
                s_status.score_elapsed_ms;
            s_status.key3_post_a_pass_active = true;
            latch_key3_post_a_transition();
            s_status.key3_post_a_pass_travel_mm = 0U;
            s_status.key3_post_a_pass_remaining_mm =
                KEY3_POST_A_PASS_MM;
            s_status.key3_post_a_remaining_mm =
                KEY3_POST_A_PASS_MM;
            s_status.key3_ab_mid_target_mm =
                distance_mm + KEY3_POST_A_TO_AB_MID_MM;
            s_status.key3_ab_mid_remaining_mm =
                KEY3_POST_A_TO_AB_MID_MM;
            s_status.key3_ab_mid_decel_active = false;
            s_status.finish_stop_target_mm =
                s_status.key3_ab_mid_target_mm;
            s_status.key3_stop_target_mm =
                s_status.finish_stop_target_mm;
            s_status.key3_final_stop_distance_mm =
                s_status.finish_stop_target_mm;
            s_status.finish_distance_remaining_mm =
                KEY3_POST_A_PASS_MM;
            s_status.stop_position_compensation_mm =
                (int32_t)KEY3_POST_A_PASS_MM;
            s_status.post_pass_timeout_remaining_ms =
                KEY3_POST_A_PASS_TIMEOUT_MS;
            s_status.lap_state = LAP_STOPPING;
            return true;
        }
    }

    if ((s_status.lap_state == LAP_STOPPING) &&
        (s_status.task_mode == H_TASK_KEY3_STABLE_FULL_LAP)) {
        if (s_status.key3_post_a_pass_active) {
            uint32_t elapsed_ms = elapsed_ms_safe(
                s_key3_timing.score_event_ms, monotonic_ms());

            s_status.key3_post_a_pass_travel_mm =
                (distance_mm >=
                 s_status.key3_a_cross_distance_mm) ?
                (distance_mm -
                 s_status.key3_a_cross_distance_mm) : 0U;
            s_status.key3_post_a_pass_remaining_mm =
                (s_status.key3_post_a_pass_travel_mm <
                 KEY3_POST_A_PASS_MM) ?
                (KEY3_POST_A_PASS_MM -
                 s_status.key3_post_a_pass_travel_mm) : 0U;
            s_status.key3_post_a_remaining_mm =
                s_status.key3_post_a_pass_remaining_mm;
            s_status.key3_ab_mid_remaining_mm =
                s_status.key3_post_a_pass_remaining_mm;
            s_status.finish_distance_remaining_mm =
                s_status.key3_post_a_pass_remaining_mm;
            s_status.post_pass_timeout_remaining_ms =
                (elapsed_ms < KEY3_POST_A_PASS_TIMEOUT_MS) ?
                (KEY3_POST_A_PASS_TIMEOUT_MS - elapsed_ms) : 0U;
            if (s_status.key3_post_a_pass_travel_mm >=
                KEY3_POST_A_PASS_MM) {
                s_status.key3_post_a_pass_active = false;
                s_status.finish_distance_remaining_mm = 0U;
                s_status.key3_post_a_remaining_mm = 0U;
                s_status.key3_post_a_pass_remaining_mm = 0U;
                s_status.key3_ab_mid_remaining_mm = 0U;
                finish_stop_execute(s_status.task_mode);
                return false;
            }
            if (elapsed_ms >= KEY3_POST_A_PASS_TIMEOUT_MS) {
                s_status.key3_post_a_pass_active = false;
                s_status.post_pass_timeout = true;
                s_status.post_pass_encoder_stall = true;
                s_status.lap_state = LAP_TIMEOUT;
                stop_vehicle(true, LINE_MODE_STOP,
                             STOP_REASON_KEY3_TIMEOUT);
                return false;
            }
        } else if (distance_mm < s_status.finish_stop_target_mm) {
            s_status.finish_distance_remaining_mm =
                s_status.finish_stop_target_mm - distance_mm;
        } else {
            s_status.finish_distance_remaining_mm = 0U;
            finish_stop_execute(s_status.task_mode);
            return false;
        }
    }

    return true;
}

static bool service_task_completion(const yahboom_ir8_sample_t *line,
                                    uint32_t run_time_ms,
                                    bool marker_event)
{
    bool ordinary_line;
    uint32_t distance_mm = s_status.lap_distance_mm;

    ordinary_line =
        line->raw_line_valid &&
        (line->raw_active_count > 0U) &&
        (line->raw_active_count < A_MARKER_PEAK_MIN_COUNT) &&
        !s_status.finish_candidate;
    s_status.score_overtime =
        run_time_ms >= s_status.score_deadline_ms;
    s_status.a_marker_valid = false;
    if (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) {
        update_key1_marker_gate(line, distance_mm);
    }

    if (s_status.task_mode == H_TASK_KEY2_STABLE_AB) {
        uint32_t bc_span_mm =
            KEY2_BC_END_DISTANCE_MM -
            KEY2_B_CROSS_DISTANCE_MM;

        s_status.key2_distance_remaining_mm =
            (!s_status.key2_b_cross_latched &&
             (distance_mm < s_status.key2_distance_target_mm)) ?
            (s_status.key2_distance_target_mm - distance_mm) : 0U;
        if (!s_status.key2_b_cross_latched &&
            (distance_mm >= s_status.key2_distance_target_mm)) {
            s_status.key2_ab_state = KEY2_B_CROSSED;
            s_status.key2_b_cross_latched = true;
            s_status.key2_b_cross_distance_mm = distance_mm;
            latch_score_event();
            s_status.key2_b_cross_ms =
                s_status.score_elapsed_ms;
            s_status.ab_passed = true;
            s_status.ab_time_ms = s_status.score_elapsed_ms;
            s_status.key2_distance_remaining_mm = 0U;
            s_status.key2_post_b_pass_active = true;
            s_status.key2_post_b_pass_travel_mm = 0U;
            s_status.key2_post_b_pass_remaining_mm =
                KEY2_POST_B_PASS_MM;
            s_status.key2_final_stop_distance_mm =
                KEY2_BC_MID_TARGET_DISTANCE_MM;
            s_status.key2_bc_mid_target_distance_mm =
                KEY2_BC_MID_TARGET_DISTANCE_MM;
            s_status.key2_bc_mid_remaining_mm =
                (distance_mm < KEY2_BC_MID_TARGET_DISTANCE_MM) ?
                (KEY2_BC_MID_TARGET_DISTANCE_MM - distance_mm) :
                0U;
            s_status.key2_ab_state = KEY2_POST_B_PASS;
            s_status.post_pass_timeout_remaining_ms =
                KEY2_POST_B_PASS_TIMEOUT_MS;
        }
        if (s_status.key2_post_b_pass_active) {
            uint32_t elapsed_ms = elapsed_ms_safe(
                s_key2_timing.score_event_ms, monotonic_ms());

            s_status.key2_post_b_pass_travel_mm =
                (distance_mm >=
                 s_status.key2_b_cross_distance_mm) ?
                (distance_mm -
                 s_status.key2_b_cross_distance_mm) : 0U;
            s_status.key2_post_b_pass_remaining_mm =
                (distance_mm < KEY2_BC_MID_TARGET_DISTANCE_MM) ?
                (KEY2_BC_MID_TARGET_DISTANCE_MM - distance_mm) :
                0U;
            s_status.key2_bc_mid_remaining_mm =
                s_status.key2_post_b_pass_remaining_mm;
            if (distance_mm <= KEY2_B_CROSS_DISTANCE_MM) {
                s_status.key2_bc_progress_permille = 0U;
            } else if ((distance_mm >=
                        KEY2_BC_END_DISTANCE_MM) ||
                       (bc_span_mm == 0U)) {
                s_status.key2_bc_progress_permille = 1000U;
            } else {
                s_status.key2_bc_progress_permille = (uint16_t)(
                    ((uint64_t)(distance_mm -
                     KEY2_B_CROSS_DISTANCE_MM) * 1000ULL) /
                    bc_span_mm);
            }
            s_status.post_pass_timeout_remaining_ms =
                (elapsed_ms < KEY2_POST_B_PASS_TIMEOUT_MS) ?
                (KEY2_POST_B_PASS_TIMEOUT_MS - elapsed_ms) : 0U;
            if (distance_mm >= KEY2_BC_MID_TARGET_DISTANCE_MM) {
                s_status.key2_post_b_pass_active = false;
                s_status.key2_post_b_pass_remaining_mm = 0U;
                s_status.key2_bc_mid_remaining_mm = 0U;
                s_status.key2_stop_triggered = true;
                finish_stop_execute(s_status.task_mode);
                return false;
            }
            if (elapsed_ms >= KEY2_POST_B_PASS_TIMEOUT_MS) {
                s_status.key2_post_b_pass_active = false;
                s_status.key2_stop_triggered = true;
                s_status.post_pass_timeout = true;
                s_status.post_pass_encoder_stall = true;
                s_status.key2_ab_state = KEY2_AB_TIMEOUT;
                stop_vehicle(true, LINE_MODE_STOP,
                             STOP_REASON_KEY2_TIMEOUT);
                return false;
            }
        }
        if (run_time_ms >= KEY2_SAFETY_TIMEOUT_MS) {
            s_status.key2_ab_state = KEY2_AB_TIMEOUT;
            stop_vehicle(true, LINE_MODE_STOP,
                         STOP_REASON_KEY2_TIMEOUT);
            return false;
        }
        return true;
    }

    if ((s_status.task_mode != H_TASK_KEY1_FAST_LAP_STOP_A) &&
        (s_status.task_mode != H_TASK_KEY3_STABLE_FULL_LAP)) {
        return true;
    }

    switch (s_status.lap_state) {
    case LAP_WAIT_DEPART:
        if (ordinary_line) {
            if (s_lap_depart_ticks < UINT16_MAX) {
                s_lap_depart_ticks++;
            }
        } else {
            s_lap_depart_ticks = 0U;
        }
        if ((distance_mm >= LAP_DEPART_MIN_DISTANCE_MM) &&
            ((uint32_t)s_lap_depart_ticks *
             (CONTROL_PERIOD_US / 1000U) >= LAP_DEPART_NORMAL_MS)) {
            s_status.lap_state = LAP_ARMING;
            s_marker_state.marker_level = false;
            s_marker_state.marker_latched = false;
            s_marker_state.marker_rearmed = true;
            copy_marker_state_to_status();
        }
        break;

    case LAP_ARMING:
        if ((run_time_ms >= LAP_ARM_MIN_TIME_MS) &&
            (distance_mm >= LAP_ARM_MIN_DISTANCE_MM)) {
            s_status.lap_state = LAP_ARMED;
            s_status.lap_armed = true;
        }
        break;

    case LAP_ARMED:
    case LAP_MARKER_CONFIRMED:
    case LAP_STOPPING:
        break;

    default:
        break;
    }

    if (!finish_stop_controller_update(run_time_ms, marker_event)) {
        return false;
    }

    if ((distance_mm >= s_finish_config.a_search_enable_mm) &&
        !s_status.key3_post_a_pass_active) {
        s_status.finish_approach = true;
        s_status.a_search_active = true;
    } else if (s_status.key3_post_a_pass_active) {
        s_status.a_search_active = false;
    }

    if (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) {
        if (run_time_ms >= KEY1_SAFETY_TIMEOUT_MS) {
            s_status.key1_stop_source =
                KEY1_STOP_SOURCE_HARD_SAFETY;
            s_status.lap_state = LAP_TIMEOUT;
            s_status.lap_armed = false;
            stop_vehicle(true, LINE_MODE_STOP,
                         STOP_REASON_KEY1_TIMEOUT);
            return false;
        }
    } else {
        if (!s_status.key3_a_marker_detected &&
            (distance_mm >= s_finish_config.a_search_soft_end_mm)) {
            s_status.key3_odom_fallback_active = true;
        }
        if (!s_status.key3_a_marker_detected &&
            (distance_mm >= s_finish_config.a_search_hard_end_mm)) {
            s_status.lap_state = LAP_TIMEOUT;
            s_status.lap_armed = false;
            stop_vehicle(true, LINE_MODE_STOP,
                         STOP_REASON_KEY3_ODOM_FALLBACK);
            return false;
        }
        if (run_time_ms >= KEY3_SAFETY_TIMEOUT_MS) {
            s_status.lap_state = LAP_TIMEOUT;
            s_status.lap_armed = false;
            stop_vehicle(true, LINE_MODE_STOP,
                         STOP_REASON_KEY3_TIMEOUT);
            return false;
        }
    }

    if ((s_status.task_mode ==
         H_TASK_KEY1_FAST_LAP_STOP_A) &&
        !s_status.key1_a_marker_confirmed &&
        (distance_mm >= KEY1_MARKER_SEARCH_HARD_END_MM)) {
        s_status.key1_stop_source =
            KEY1_STOP_SOURCE_HARD_SAFETY;
        s_status.lap_state = LAP_TIMEOUT;
        s_status.lap_armed = false;
        stop_vehicle(true, LINE_MODE_STOP,
                     STOP_REASON_KEY1_A_MARKER_NOT_FOUND);
        return false;
    }
    return true;
}

static bool start_button_pressed_event(void)
{
    bool pressed =
        (DL_GPIO_readPins(START_KEY_PORT, START_KEY_BUTTON_PIN) == 0U);

    if (pressed) {
        if (s_button_ticks < START_BUTTON_DEBOUNCE_TICKS) {
            s_button_ticks++;
        }
        if ((s_button_ticks >= START_BUTTON_DEBOUNCE_TICKS) &&
            !s_button_latched) {
            s_button_latched = true;
            return true;
        }
    } else {
        s_button_ticks = 0U;
        s_button_latched = false;
    }
    return false;
}

static bool q2_key1_pressed_event(void)
{
    bool pressed =
        (DL_GPIO_readPins(AUX_KEYS_PORT, AUX_KEYS_KEY1_PIN) != 0U);

    if (pressed) {
        if (s_q2_key1_ticks < START_BUTTON_DEBOUNCE_TICKS) {
            s_q2_key1_ticks++;
        }
        if ((s_q2_key1_ticks >= START_BUTTON_DEBOUNCE_TICKS) &&
            !s_q2_key1_latched) {
            s_q2_key1_latched = true;
            return true;
        }
    } else {
        s_q2_key1_ticks = 0U;
        s_q2_key1_latched = false;
    }
    return false;
}

static bool q4_key2_pressed_event(void)
{
    bool pressed =
        (DL_GPIO_readPins(AUX_KEYS_PORT, AUX_KEYS_KEY2_PIN) != 0U);

    if (pressed) {
        if (s_q4_key2_ticks < START_BUTTON_DEBOUNCE_TICKS) {
            s_q4_key2_ticks++;
        }
        if ((s_q4_key2_ticks >= START_BUTTON_DEBOUNCE_TICKS) &&
            !s_q4_key2_latched) {
            s_q4_key2_latched = true;
            return true;
        }
    } else {
        s_q4_key2_ticks = 0U;
        s_q4_key2_latched = false;
    }
    return false;
}

static bool q56_key3_pressed_event(void)
{
    bool pressed =
        (DL_GPIO_readPins(AUX_KEYS_PORT, AUX_KEYS_KEY3_PIN) != 0U);

    if (pressed) {
        if (s_q56_key3_ticks < START_BUTTON_DEBOUNCE_TICKS) {
            s_q56_key3_ticks++;
        }
        if ((s_q56_key3_ticks >= START_BUTTON_DEBOUNCE_TICKS) &&
            !s_q56_key3_latched) {
            s_q56_key3_latched = true;
            return true;
        }
    } else {
        s_q56_key3_ticks = 0U;
        s_q56_key3_latched = false;
    }
    return false;
}

void control_loop_init(bool power_recovery_active)
{
    maix_accel_signal_set(false);
    s_status.running = false;
    s_status.completed = false;
    s_status.safety_stop = false;
    s_status.direction_check_active = false;
    s_status.left_direction_fault = false;
    s_status.right_direction_fault = false;
    s_status.left_stall_fault = false;
    s_status.right_stall_fault = false;
    s_status.imu_fresh = false;
    s_status.imu_bias_ready = false;
    s_status.imu_used = false;
    s_status.sensor_warmup_done = false;
    s_status.sensor_start_ready = false;
    s_status.sensor_link_ok = false;
    s_status.line_valid = false;
    s_status.sensor_high_mask = 0xFFU;
    s_status.sensor_raw_black_mask = 0U;
    s_status.sensor_raw_active_count = 0U;
    s_status.sensor_black_mask = 0U;
    s_status.sensor_active_count = 0U;
    s_status.sensor_raw_position = 0;
    s_status.sensor_frame_count = 0U;
    s_status.sensor_frame_error_count = 0U;
    s_status.line_mode = LINE_MODE_STOP;
    s_status.track_segment = TRACK_SEGMENT_AB_STRAIGHT;
    s_status.curve_blend_q10 = 0U;
    s_status.speed_scale_q10 = SPEED_SCALE_CRAWL_Q10;
    s_status.line_position = 0;
    s_status.line_error = 0;
    s_status.line_derivative = 0;
    s_status.command_linear_mm_s = 0;
    s_status.command_angular_mrad_s = 0;
    s_status.map_feedforward_mrad_s = 0;
    s_status.line_correction_mrad_s = 0;
    s_status.line_integral = 0;
    s_status.control_position = 0;
    s_status.center_target_mm_s = 0;
    s_status.center_actual_mm_s = 0;
    s_status.curve_feedforward_mm_s = 0;
    s_status.line_correction_speed_mm_s = 0;
    s_status.line_oscillation_active = false;
    s_status.line_error_sign_change_count = 0U;
    s_status.edge_mode_toggle_count = 0U;
    s_status.command_oscillation_active = false;
    s_status.command_oscillation_reason =
        COMMAND_OSC_REASON_NONE;
    s_status.center_target_delta_mm_s = 0;
    s_status.line_correction_delta_mm_s = 0;
    s_status.wheel_target_diff_delta_mm_s = 0;
    s_status.schedule_progress_permille = 0;
    s_status.schedule_speed_boost_mm_s = 0;
    s_status.behind_schedule = false;
    s_status.key1_effective_center_target_mm_s = 0;
    s_status.key1_progress_error_permille = 0;
    s_status.key1_progress_boost_allowed = false;
    s_status.key1_progress_boost_block_reason =
        KEY1_BOOST_BLOCK_NOT_KEY1;
    s_status.key1_center_speed_priority = false;
    s_status.key1_steering_clamp_active = false;
    s_status.key1_min_inner_speed_applied_mm_s = 0;
    reset_key1_bc_cd_diagnostics();
    s_status.score_deadline_ms = 0U;
    s_status.score_overtime = false;
    s_status.safety_timeout_ms = 0U;
    s_status.left_target_q8 = 0;
    s_status.right_target_q8 = 0;
    s_status.left_measured_q8 = 0;
    s_status.right_measured_q8 = 0;
    s_status.left_target_mm_s = 0;
    s_status.right_target_mm_s = 0;
    s_status.left_speed_mm_s = 0;
    s_status.right_speed_mm_s = 0;
    s_status.left_speed_error_mm_s = 0;
    s_status.right_speed_error_mm_s = 0;
    s_status.left_pwm_feedforward = 0;
    s_status.right_pwm_feedforward = 0;
    s_status.left_pwm_pi = 0;
    s_status.right_pwm_pi = 0;
    s_status.left_speed_saturated = false;
    s_status.right_speed_saturated = false;
    s_status.saturation_duration_ms = 0U;
    s_status.steering_limited_by_saturation = false;
    s_status.center_speed_preserved = false;
    s_status.left_pwm = 0;
    s_status.right_pwm = 0;
    s_status.control_mode = MOTION_CONTROL_STOP;
    s_status.target_base_pwm = 0;
    s_status.base_pwm = 0;
    s_status.correction_raw_pwm = 0;
    s_status.correction_limit_pwm = 0;
    s_status.correction_output_pwm = 0;
    s_status.left_trim_pwm = 0;
    s_status.right_trim_pwm = 0;
    s_status.left_pre_limit_pwm = 0;
    s_status.right_pre_limit_pwm = 0;
    s_status.output_limit_pwm = 0;
    s_status.desired_yaw_rate_mrad_s = 0;
    s_status.measured_yaw_rate_mrad_s = 0;
    s_status.encoder_yaw_rate_mrad_s = 0;
    s_status.heading_error_mrad = 0;
    s_status.yaw_correction_mm_s = 0;
    s_status.yaw_mrad = 0;
    s_status.lap_distance_mm = 0U;
    s_status.left_distance_mm = 0U;
    s_status.right_distance_mm = 0U;
    s_status.run_time_ms = 0U;
    s_status.line_lost_ticks = 0U;
    s_status.line_lost_ms = 0U;
    s_status.line_zone = LINE_ZONE_CENTER;
    s_status.edge_warning = false;
    s_status.last_valid_error = 0;
    s_status.lost_recovery_direction = 0;
    s_status.lost_recovery_distance_mm = 0U;
    s_status.lost_timeout_limit_ms = LINE_LOST_TIMEOUT_MS;
    s_status.key_mode = KEY_MODE_NONE;
    s_status.task_mode = H_TASK_NONE;
    s_status.run_profile = RUN_PROFILE_NORMAL;
    s_status.start_state = START_STATE_IDLE;
    s_status.start_accept = false;
    s_status.start_reason = START_REASON_NONE;
    s_status.started_on_finish_marker = false;
    s_status.lap_state = LAP_IDLE;
    s_status.key2_ab_state = KEY2_AB_IDLE;
    s_status.lap_armed = false;
    s_status.lap_count = 0U;
    s_status.lap_time_ms = 0U;
    s_status.finish_candidate = false;
    s_status.finish_confirm_ms = 0U;
    s_status.marker_union_mask = 0U;
    s_status.marker_peak_count = 0U;
    s_status.marker_left_seen = false;
    s_status.marker_center_seen = false;
    s_status.marker_right_seen = false;
    s_status.marker_level = false;
    s_status.marker_event_pulse = false;
    s_status.marker_latched = false;
    s_status.marker_rearmed = false;
    s_status.marker_event_count = 0U;
    s_status.marker_event_distance_mm = 0U;
    s_status.finish_approach = false;
    s_status.a_search_active = false;
    s_status.a_marker_valid = false;
    s_status.a_search_enable_mm = 0U;
    s_status.a_search_soft_end_mm = 0U;
    s_status.a_search_hard_end_mm = 0U;
    s_status.ab_target_mm = 0U;
    s_status.ab_time_ms = 0U;
    s_status.ab_passed = false;
    s_status.key2_distance_target_mm = 0U;
    s_status.key2_distance_remaining_mm = 0U;
    s_status.key2_stop_triggered = false;
    s_status.key2_b_cross_latched = false;
    s_status.key2_b_cross_distance_mm = 0U;
    s_status.key2_b_cross_ms = 0U;
    s_status.key2_post_b_pass_active = false;
    s_status.key2_post_b_pass_target_mm = 0U;
    s_status.key2_post_b_pass_travel_mm = 0U;
    s_status.key2_post_b_pass_remaining_mm = 0U;
    s_status.key2_final_stop_distance_mm = 0U;
    s_status.key2_final_stop_ms = 0U;
    s_status.key2_bc_mid_target_distance_mm = 0U;
    s_status.key2_bc_progress_permille = 0U;
    s_status.key2_bc_mid_remaining_mm = 0U;
    s_status.key2_bc_mid_decel_active = false;
    s_status.key3_a_marker_detected = false;
    s_status.key3_marker_distance_mm = 0U;
    s_status.key3_stop_target_mm = 0U;
    s_status.key3_post_a_remaining_mm = 0U;
    s_status.key3_a_cross_latched = false;
    s_status.key3_a_cross_distance_mm = 0U;
    s_status.key3_a_cross_ms = 0U;
    s_status.key3_post_a_pass_active = false;
    s_status.key3_post_a_pass_target_mm = 0U;
    s_status.key3_post_a_pass_travel_mm = 0U;
    s_status.key3_post_a_pass_remaining_mm = 0U;
    s_status.key3_final_stop_distance_mm = 0U;
    s_status.key3_final_stop_ms = 0U;
    s_status.key3_ab_mid_target_mm = 0U;
    s_status.key3_ab_mid_remaining_mm = 0U;
    s_status.key3_ab_mid_decel_active = false;
    s_status.post_pass_speed_target_mm_s = 0;
    s_status.post_pass_timeout_remaining_ms = 0U;
    s_status.post_pass_timeout = false;
    s_status.post_pass_encoder_stall = false;
    s_stable_start_line_confirm_ticks = 0U;
    s_stable_start_speed_stable_ticks = 0U;
    s_stable_start_filtered_position = 0;
    s_status.stable_start_state = STARTUP_NORMAL_TRACK;
    s_status.stable_start_line_confirm_ms = 0U;
    s_status.stable_start_steer_limit_mm_s = 0;
    s_status.stable_start_steer_scale_permille = 1000U;
    s_status.stable_start_sync_error_mm_s = 0;
    s_status.stable_start_sync_corr_mm_s = 0;
    s_status.stable_start_min_wheel_applied = false;
    s_status.stable_start_complete = true;
    s_status.key3_odom_fallback_active = false;
    s_status.key1_predicted_a_marker_mm = 0U;
    s_status.key1_brake_trigger_mm = 0U;
    s_status.finish_stop_state = FINISH_STOP_IDLE;
    s_status.finish_hold_ms = FINISH_HOLD_MS;
    s_status.finish_hold_remaining_ms = 0U;
    s_status.lap_time_latched = false;
    s_status.motor_zero_confirmed = true;
    s_status.finish_marker_mm = 0U;
    s_status.finish_stop_target_mm = 0U;
    s_status.finish_brake_trigger_mm = 0U;
    s_status.finish_distance_remaining_mm = 0U;
    s_status.finish_braking = false;
    s_status.stop_position_compensation_mm = 0;
    s_status.encoder_diff_mm = 0;
    s_status.encoder_diff_warn = false;
    s_status.ball_target_preserved = false;
    s_status.ball_feedback_available = false;
    s_status.ball_error_mm = 0;
    s_status.ball_speed_limit_active = false;
    s_status.stop_reason = STOP_REASON_NONE;
    s_status.steer_response_ok = true;
    s_status.steer_polarity_fault = false;
    s_status.steer_sign_applied = LINE_STEER_SIGN;
    s_status.steer_error_magnitude_before = 0;
    s_status.steer_error_magnitude_after = 0;
    s_status.key1_required_avg_speed_mm_s = 0U;
    s_status.key1_measured_max_left_speed_mm_s = 0;
    s_status.key1_measured_max_right_speed_mm_s = 0;
    s_status.key1_measured_max_center_speed_mm_s = 0;
    s_status.key1_speed_capability_valid = false;
    s_status.key1_speed_capability_ok = false;
    s_status.left_stall_ticks = 0U;
    s_status.right_stall_ticks = 0U;
    s_status.imu_read_errors = 0U;
    s_status.sensor_warmup_remaining_ms =
        LINE_SENSOR_STABILIZE_TICKS * (CONTROL_PERIOD_US / 1000U);
    s_status.control_ticks = 0U;
    s_telemetry_due = false;
    s_imu_sample_due = false;
    s_imu_gyro_z_mdps = 0;
    s_imu_sample_valid = false;
    s_imu_calibrated = false;
    s_imu_age_ticks = UINT16_MAX;
    s_yaw_fraction = 0;
    s_direction_check_ticks = 0U;
    s_left_mismatch_ticks = 0U;
    s_right_mismatch_ticks = 0U;
    s_left_stall_ticks = 0U;
    s_right_stall_ticks = 0U;
    reset_start_valid_history();
    s_start_acquire_ticks = 0U;
    s_start_acquire_good_samples = 0U;
    s_start_acquire_frame_count = 0U;
    s_lap_depart_ticks = 0U;
    reset_marker_detector(0U, false);
    reset_key1_marker_gate();
    reset_key3_post_a_transition();
    s_status.cruise_scale_permille = 1000U;
    s_status.key3_base_center_speed_mm_s = 0;
    s_status.key3_scaled_center_speed_mm_s = 0;
    s_status.effective_pwm_max_ticks = 0;
    s_status.key2_ab_normal_speed_mm_s = 0;
    s_status.key2_pwm_max_effective = 0;
    s_status.key2_pwm_limit_active = false;
    s_run_left_start_total = 0;
    s_run_right_start_total = 0;
    reset_speed_measurement(0, 0);
    s_saturation_ticks = 0U;
    s_steer_response_ticks = 0U;
    s_steer_response_sign = 0;
    s_steer_response_start_magnitude = 0;
    s_steer_response_previous_magnitude = 0;
    s_finish_hold_start_tick = 0U;
    s_key1_capability_speed_sum = 0;
    s_key1_capability_left_speed_sum = 0;
    s_key1_capability_right_speed_sum = 0;
    s_key1_capability_sample_ticks = 0U;
    s_key1_speed_capability.left_max_speed_mm_s = 0;
    s_key1_speed_capability.right_max_speed_mm_s = 0;
    s_key1_speed_capability.center_max_speed_mm_s = 0;
    s_key1_speed_capability.valid_sample_ms = 0U;
    s_key1_speed_capability.valid = false;
    s_button_ticks = 0U;
    s_button_latched = false;
    s_q2_key1_ticks = 0U;
    s_q2_key1_latched = false;
    s_q4_key2_ticks = 0U;
    s_q4_key2_latched = false;
    s_q56_key3_ticks = 0U;
    s_q56_key3_latched = false;
    s_remote_request = REMOTE_REQUEST_NONE;
    s_diagnostic_requested = false;
    s_diagnostic_active = false;
    s_power_recovery_active = power_recovery_active;
    s_speed_scale_q10 = SPEED_SCALE_CRAWL_Q10;
    motion_controller_set_gentle_start(true);
    line_controller_init();
    yaw_controller_init();

    NVIC_SetPriority(CONTROL_TIMER_INST_INT_IRQN, 2U);
    NVIC_ClearPendingIRQ(CONTROL_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

void control_loop_isr(void)
{
    yahboom_ir8_sample_t line = yahboom_ir8_sensor_read();
    yahboom_ir8_sample_t control_line;
    yaw_control_status_t yaw_status;
    line_command_t line_command;
    int32_t gyro_rate_mrad_s = 0;
    bool have_imu;
    int32_t encoder_rate_mrad_s;
    int32_t left_total = encoder_get_left_total();
    int32_t right_total = encoder_get_right_total();
    bool marker_event = false;

    (void)encoder_get_and_reset_delta();
    s_status.control_ticks++;
    if (!s_status.running &&
        s_marker_state.marker_event_pulse) {
        s_marker_state.marker_event_pulse = false;
        s_marker_state.marker_rearmed = false;
        copy_marker_state_to_status();
    }
    if (s_status.control_ticks >= LINE_SENSOR_STABILIZE_TICKS) {
        s_status.sensor_warmup_done = true;
        s_status.sensor_warmup_remaining_ms = 0U;
    } else {
        s_status.sensor_warmup_done = false;
        s_status.sensor_warmup_remaining_ms =
            (LINE_SENSOR_STABILIZE_TICKS - s_status.control_ticks) *
            (CONTROL_PERIOD_US / 1000U);
    }
    update_start_readiness(&line);
    if ((s_status.control_ticks % LINE_TELEMETRY_PERIOD_TICKS) == 0U) {
        s_telemetry_due = true;
    }
    if ((s_status.control_ticks % ICM42688_SAMPLE_PERIOD_TICKS) == 0U) {
        s_imu_sample_due = true;
    }
    if (s_imu_age_ticks < UINT16_MAX) {
        s_imu_age_ticks++;
    }
    have_imu = s_imu_sample_valid && s_imu_calibrated &&
        (s_imu_age_ticks <= ICM42688_STALE_TIMEOUT_TICKS);
    if (have_imu) {
        gyro_rate_mrad_s = gyro_mdps_to_mrad_s(s_imu_gyro_z_mdps);
    }
    s_status.imu_fresh = have_imu;
    s_status.imu_bias_ready = s_imu_calibrated;

    s_status.sensor_high_mask = line.high_mask;
    s_status.sensor_raw_black_mask = line.raw_black_mask;
    s_status.sensor_raw_active_count = line.raw_active_count;
    s_status.sensor_black_mask = line.black_mask;
    s_status.sensor_active_count = line.active_count;
    s_status.sensor_raw_position = line.raw_position;
    s_status.sensor_link_ok = line.communication_ok;
    s_status.line_valid = line.raw_line_valid;
    s_status.sensor_frame_count = line.frame_count;
    s_status.sensor_frame_error_count = line.frame_error_count;
    s_status.line_position = line.position;
    update_speed_measurement(left_total, right_total);
    encoder_rate_mrad_s = (int32_t)(
        ((int64_t)(s_status.right_speed_mm_s -
                   s_status.left_speed_mm_s) * 1000LL) /
        FOLLOWER_TRACK_WIDTH_MM);
    s_status.encoder_yaw_rate_mrad_s = encoder_rate_mrad_s;

    /*
     * 保持阶段先于按键和巡线更新，确保旧目标、PI积分和PWM都不能复活。
     */
    if (service_finish_hold()) {
        return;
    }

    {
        remote_request_t remote_request = s_remote_request;
        bool q2_start_pressed = q2_key1_pressed_event();
        bool q4_start_pressed = q4_key2_pressed_event();
        bool q56_start_pressed = q56_key3_pressed_event();
        bool start_button_pressed = start_button_pressed_event();
        s_remote_request = REMOTE_REQUEST_NONE;

        if (remote_request == REMOTE_REQUEST_STOP) {
            stop_vehicle(false, LINE_MODE_STOP, STOP_REASON_USER);
        } else if ((remote_request == REMOTE_REQUEST_START) &&
                   !s_diagnostic_requested && !s_diagnostic_active &&
                   !s_power_recovery_active) {
            if (!s_status.running && s_status.sensor_start_ready) {
                start_vehicle(
                    have_imu, H_TASK_KEY3_STABLE_FULL_LAP,
                    KEY_MODE_REMOTE,
                    RUN_PROFILE_KEY3_STABLE_FULL_LAP, &line);
            } else if (!s_status.running &&
                       s_status.sensor_warmup_done) {
                s_status.safety_stop = true;
                s_status.line_mode = LINE_MODE_LOST_STOP;
                set_start_rejected(line.communication_ok ?
                    START_REASON_NO_RECENT_LINE :
                    START_REASON_SENSOR_OFFLINE);
            }
        } else if (q2_start_pressed &&
                   !s_diagnostic_requested && !s_diagnostic_active &&
                   !s_power_recovery_active) {
            /* KEY1 selects question 2. It starts one timed clockwise lap;
             * pressing it again while running does not abort the attempt. */
            if (!s_status.running && s_status.sensor_start_ready) {
                s_speed_scale_q10 = SPEED_SCALE_FULL_Q10;
                start_vehicle(
                    have_imu, H_TASK_KEY1_FAST_LAP_STOP_A,
                    KEY_MODE_KEY1,
                    RUN_PROFILE_KEY1_FAST_LAP_STOP_A, &line);
            } else if (!s_status.running &&
                       s_status.sensor_warmup_done) {
                s_status.safety_stop = true;
                s_status.line_mode = LINE_MODE_LOST_STOP;
                s_status.key_mode = KEY_MODE_KEY1;
                set_start_rejected(line.communication_ok ?
                    START_REASON_NO_RECENT_LINE :
                    START_REASON_SENSOR_OFFLINE);
            }
        } else if (q4_start_pressed &&
                   !s_diagnostic_requested && !s_diagnostic_active &&
                   !s_power_recovery_active) {
            /* KEY2 selects question 4. Only the clockwise A-to-B section is
             * required here; ball/balance control is intentionally external. */
            if (!s_status.running && s_status.sensor_start_ready) {
                s_speed_scale_q10 = SPEED_SCALE_FULL_Q10;
                start_vehicle(
                    have_imu, H_TASK_KEY2_STABLE_AB, KEY_MODE_KEY2,
                    RUN_PROFILE_KEY2_STABLE_AB, &line);
            } else if (!s_status.running &&
                       s_status.sensor_warmup_done) {
                s_status.safety_stop = true;
                s_status.line_mode = LINE_MODE_LOST_STOP;
                s_status.key_mode = KEY_MODE_KEY2;
                set_start_rejected(line.communication_ok ?
                    START_REASON_NO_RECENT_LINE :
                    START_REASON_SENSOR_OFFLINE);
            }
        } else if (q56_start_pressed &&
                   !s_diagnostic_requested && !s_diagnostic_active &&
                   !s_power_recovery_active) {
            /* KEY3 selects the common stable motion profile for questions
             * 5 and 6. The external ball target is never overwritten here. */
            if (!s_status.running && s_status.sensor_start_ready) {
                s_speed_scale_q10 = SPEED_SCALE_FULL_Q10;
                start_vehicle(
                    have_imu, H_TASK_KEY3_STABLE_FULL_LAP,
                    KEY_MODE_KEY3,
                    RUN_PROFILE_KEY3_STABLE_FULL_LAP, &line);
            } else if (!s_status.running &&
                       s_status.sensor_warmup_done) {
                s_status.safety_stop = true;
                s_status.line_mode = LINE_MODE_LOST_STOP;
                s_status.key_mode = KEY_MODE_KEY3;
                set_start_rejected(line.communication_ok ?
                    START_REASON_NO_RECENT_LINE :
                    START_REASON_SENSOR_OFFLINE);
            }
        } else if (start_button_pressed &&
                   !s_diagnostic_requested && !s_diagnostic_active &&
                   !s_power_recovery_active) {
            if (s_status.running) {
                stop_vehicle(false, LINE_MODE_STOP, STOP_REASON_USER);
            } else if (s_status.sensor_start_ready) {
                start_vehicle(
                    have_imu, H_TASK_KEY3_STABLE_FULL_LAP,
                    KEY_MODE_PB21,
                    RUN_PROFILE_KEY3_STABLE_FULL_LAP, &line);
            } else if (s_status.sensor_warmup_done) {
                s_status.safety_stop = true;
                s_status.line_mode = LINE_MODE_LOST_STOP;
                s_status.key_mode = KEY_MODE_PB21;
                set_start_rejected(line.communication_ok ?
                    START_REASON_NO_RECENT_LINE :
                    START_REASON_SENSOR_OFFLINE);
            }
        }
    }
    if (!s_status.running) {
        return;
    }
    update_task_distances(left_total, right_total);
    service_motion_start();
    marker_event = update_marker_detector(
        &line, s_status.run_time_ms,
        s_status.lap_distance_mm);
    if (!service_startup_acquire(&line)) {
        return;
    }

    control_line = line;
    if (line.raw_line_valid) {
        /*
         * The control path always uses the fresh RAW frame. The long majority
         * filter remains available for diagnostics, but no longer adds tens
         * of frames of steering delay at speed.
         */
        control_line.black_mask = line.raw_black_mask;
        control_line.active_count = line.raw_active_count;
        control_line.position = line.raw_position;
        control_line.line_valid = true;
        control_line.junction =
            line.raw_active_count >= LINE_JUNCTION_MIN_CHANNELS;
    }
    prepare_finish_speed_limit();
    line_controller_set_key1_speed_headroom(
        (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) &&
        (s_status.left_pwm <
         (KEY1_PWM_MAX_TICKS - KEY1_PWM_BOOST_HEADROOM_TICKS)) &&
        (s_status.right_pwm <
         (KEY1_PWM_MAX_TICKS - KEY1_PWM_BOOST_HEADROOM_TICKS)));
    line_controller_set_key3_pwm_saturated(
        (s_status.task_mode == H_TASK_KEY3_STABLE_FULL_LAP) &&
        (s_status.left_speed_saturated ||
         s_status.right_speed_saturated ||
         (s_status.left_pwm >= KEY3_PWM_MAX_TICKS) ||
         (s_status.right_pwm >= KEY3_PWM_MAX_TICKS)));
    line_controller_set_measured_center_speed(
        (s_status.left_speed_mm_s +
         s_status.right_speed_mm_s) / 2);
    line_controller_update(&control_line,
                           left_total,
                           right_total,
                           &line_command);
    apply_key3_post_a_transition(&line_command);
    /* Keep finish crawl/search behavior unchanged; LOW only scales normal
     * tracking so final stopping and line-recovery remain deterministic. */
    if ((line_command.mode == LINE_MODE_TRACK) &&
        (s_speed_scale_q10 < SPEED_SCALE_FULL_Q10)) {
        line_command.linear_mm_s = scale_q10(
            line_command.linear_mm_s, s_speed_scale_q10);
        line_command.angular_mrad_s = scale_q10(
            line_command.angular_mrad_s, s_speed_scale_q10);
        line_command.map_feedforward_mrad_s = scale_q10(
            line_command.map_feedforward_mrad_s, s_speed_scale_q10);
        line_command.line_correction_mrad_s = scale_q10(
            line_command.line_correction_mrad_s, s_speed_scale_q10);
        line_command.center_target_mm_s = scale_q10(
            line_command.center_target_mm_s, s_speed_scale_q10);
        line_command.curve_feedforward_mm_s = scale_q10(
            line_command.curve_feedforward_mm_s, s_speed_scale_q10);
        line_command.line_correction_speed_mm_s = scale_q10(
            line_command.line_correction_speed_mm_s, s_speed_scale_q10);
    }
    if ((s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) &&
        s_status.key1_marker_crawl_active &&
        (line_command.mode == LINE_MODE_TRACK)) {
        int32_t old_correction =
            line_command.line_correction_speed_mm_s;
        int32_t limited_correction = clamp_i32(
            old_correction,
            -KEY1_MARKER_CRAWL_STEER_LIMIT_MM_S,
            KEY1_MARKER_CRAWL_STEER_LIMIT_MM_S);

        if ((old_correction != 0) &&
            (limited_correction != old_correction)) {
            line_command.line_correction_mrad_s = (int32_t)(
                ((int64_t)line_command.line_correction_mrad_s *
                 abs_i32(limited_correction)) /
                abs_i32(old_correction));
        }
        line_command.line_correction_speed_mm_s =
            limited_correction;
        line_command.angular_mrad_s =
            line_command.map_feedforward_mrad_s +
            line_command.line_correction_mrad_s;
        line_command.min_inner_speed_active = true;
        line_command.individual_inner_limit = true;
        line_command.min_inner_speed_mm_s =
            s_status.key1_final_align_active ?
            (KEY1_FINAL_ALIGN_SPEED_MM_S -
             KEY1_FINAL_ALIGN_CORR_MAX_MM_S) :
            KEY1_MARKER_CRAWL_MIN_SPEED_MM_S;
    }
    stable_task_startup_controller_update(
        &control_line, &line_command);
    s_status.line_mode = line_command.mode;
    s_status.track_segment = line_command.segment;
    s_status.curve_blend_q10 = line_command.curve_blend_q10;
    s_status.speed_scale_q10 = s_speed_scale_q10;
    s_status.line_error = line_command.filtered_error;
    s_status.line_derivative = line_command.derivative;
    s_status.command_linear_mm_s = line_command.linear_mm_s;
    s_status.command_angular_mrad_s = line_command.angular_mrad_s;
    s_status.map_feedforward_mrad_s =
        line_command.map_feedforward_mrad_s;
    s_status.line_correction_mrad_s =
        line_command.line_correction_mrad_s;
    s_status.line_integral = line_command.integral;
    s_status.control_position = line_command.control_position;
    s_status.line_position = line_command.control_position;
    s_status.center_target_mm_s = line_command.center_target_mm_s;
    s_status.center_actual_mm_s =
        (s_status.left_speed_mm_s + s_status.right_speed_mm_s) / 2;
    if ((s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) &&
        (s_status.lap_distance_mm >= A_SEARCH_ENABLE_MM)) {
        s_status.key1_finish_request_speed_mm_s =
            line_command.center_target_mm_s;
        s_status.key1_finish_actual_speed_mm_s =
            s_status.center_actual_mm_s;
    }
    s_status.curve_feedforward_mm_s =
        line_command.curve_feedforward_mm_s;
    s_status.line_correction_speed_mm_s =
        line_command.line_correction_speed_mm_s;
    s_status.key1_bc_control_active =
        line_command.key1_bc_control_active;
    s_status.key1_bc_curve_ff_raw_mm_s =
        line_command.key1_bc_curve_ff_raw_mm_s;
    s_status.key1_bc_line_corr_raw_mm_s =
        line_command.key1_bc_line_corr_raw_mm_s;
    s_status.key1_bc_line_corr_filtered_mm_s =
        line_command.key1_bc_line_corr_filtered_mm_s;
    s_status.key1_bc_total_steer_raw_mm_s =
        line_command.key1_bc_total_steer_raw_mm_s;
    s_status.key1_bc_total_steer_limited_mm_s =
        line_command.key1_bc_total_steer_limited_mm_s;
    s_status.key1_bc_steer_min_active =
        line_command.key1_bc_steer_min_active;
    s_status.key1_bc_steer_max_active =
        line_command.key1_bc_steer_max_active;
    s_status.key1_bc_oscillation_active =
        line_command.key1_bc_oscillation_active;
    s_status.key1_bc_osc_sign_cross_count =
        line_command.key1_bc_osc_sign_cross_count;
    s_status.key1_bc_osc_hold_remaining_ms =
        line_command.key1_bc_osc_hold_remaining_ms;
    s_status.key1_bc_cd_state =
        line_command.key1_bc_cd_state;
    s_status.key1_bc_exit_blend_remaining_mm =
        line_command.key1_bc_exit_blend_remaining_mm;
    s_status.key1_cd_reacquire_active =
        line_command.key1_cd_reacquire_active;
    s_status.key1_cd_reacquire_ms =
        line_command.key1_cd_reacquire_ms;
    s_status.key1_cd_center_confirm_ms =
        line_command.key1_cd_center_confirm_ms;
    s_status.key1_arc_section =
        line_command.key1_arc_section;
    s_status.key1_arc_progress_permille =
        line_command.key1_arc_progress_permille;
    s_status.key1_arc_q1_active =
        line_command.key1_arc_q1_active;
    s_status.key1_arc_curve_ff_raw_mm_s =
        line_command.key1_arc_curve_ff_raw_mm_s;
    s_status.key1_arc_line_corr_raw_mm_s =
        line_command.key1_arc_line_corr_raw_mm_s;
    s_status.key1_arc_line_corr_filtered_mm_s =
        line_command.key1_arc_line_corr_filtered_mm_s;
    s_status.key1_arc_total_steer_raw_mm_s =
        line_command.key1_arc_total_steer_raw_mm_s;
    s_status.key1_arc_total_steer_limited_mm_s =
        line_command.key1_arc_total_steer_limited_mm_s;
    s_status.key1_arc_steer_direction_preserved =
        line_command.key1_arc_steer_direction_preserved;
    s_status.key1_arc_steer_min_active =
        line_command.key1_arc_steer_min_active;
    s_status.key1_arc_steer_max_active =
        line_command.key1_arc_steer_max_active;
    s_status.key1_arc_edge_state =
        line_command.key1_arc_edge_state;
    s_status.key1_arc_edge_enter_ms =
        line_command.key1_arc_edge_enter_ms;
    s_status.key1_arc_edge_exit_ms =
        line_command.key1_arc_edge_exit_ms;
    s_status.key1_arc_line_union_mask =
        line_command.key1_arc_line_union_mask;
    s_status.key1_arc_last_valid_age_ms =
        line_command.key1_arc_last_valid_age_ms;
    s_status.key1_arc_line_grace_active =
        line_command.key1_arc_line_grace_active;
    s_status.key1_arc_line_grace_ms =
        line_command.key1_arc_line_grace_ms;
    s_status.key1_phase_base_speed_mm_s =
        line_command.key1_phase_base_speed_mm_s;
    s_status.key1_phase_request_speed_mm_s =
        line_command.key1_phase_request_speed_mm_s;
    s_status.key1_slewed_center_speed_mm_s =
        line_command.key1_slewed_center_speed_mm_s;
    s_status.key1_phase_speed_blend_active =
        line_command.key1_phase_speed_blend_active;
    s_status.key1_speed_limit_reason =
        line_command.key1_speed_limit_reason;
    s_status.key1_wheel_target_max_mm_s =
        line_command.key1_wheel_target_max_mm_s;
    s_status.key1_fast_a_search_active =
        line_command.key1_fast_a_search_active;
    s_status.key1_finish_decel_stage =
        line_command.key1_finish_decel_stage;
    s_status.key1_finish_entry_target_speed_mm_s =
        line_command.key1_finish_entry_target_speed_mm_s;
    s_status.key1_finish_entry_actual_speed_mm_s =
        line_command.key1_finish_entry_actual_speed_mm_s;
    s_status.key1_finish_entry_speed_ok =
        line_command.key1_finish_entry_speed_ok;
    s_status.key1_finish_speed_governor_active =
        line_command.key1_finish_speed_governor_active;
    s_status.key1_geometry_b_mm =
        line_command.key1_geometry_b_mm;
    s_status.key1_geometry_c_mm =
        line_command.key1_geometry_c_mm;
    s_status.key1_geometry_d_mm =
        line_command.key1_geometry_d_mm;
    s_status.key1_geometry_a_mm =
        line_command.key1_geometry_a_mm;
    s_status.key1_phase_gate_state =
        line_command.key1_phase_gate_state;
    s_status.key1_phase_armed =
        line_command.key1_phase_armed;
    s_status.key1_phase_confirming =
        line_command.key1_phase_confirming;
    s_status.key1_phase_confirm_ms =
        line_command.key1_phase_confirm_ms;
    s_status.key1_phase_force_active =
        line_command.key1_phase_force_active;
    s_status.key1_phase_entry_offset_mm =
        line_command.key1_phase_entry_offset_mm;
    s_status.key1_bc_progress_cal_permille =
        line_command.key1_bc_progress_cal_permille;
    s_status.key1_da_progress_cal_permille =
        line_command.key1_da_progress_cal_permille;
    s_status.key1_track_geometry_phase =
        line_command.key1_track_geometry_phase;
    s_status.key1_finish_detection_phase =
        line_command.key1_finish_detection_phase;
    s_status.key1_speed_reduction_source =
        line_command.key1_speed_reduction_source;
    s_status.key1_phase_entry_blend_remaining_mm =
        line_command.key1_phase_entry_blend_remaining_mm;
    s_status.line_oscillation_active =
        line_command.line_oscillation_active;
    s_status.line_error_sign_change_count =
        line_command.line_error_sign_change_count;
    s_status.edge_mode_toggle_count =
        line_command.edge_mode_toggle_count;
    s_status.command_oscillation_active =
        line_command.command_oscillation_active;
    s_status.command_oscillation_reason =
        line_command.command_oscillation_reason;
    s_status.center_target_delta_mm_s =
        line_command.center_target_delta_mm_s;
    s_status.line_correction_delta_mm_s =
        line_command.line_correction_delta_mm_s;
    s_status.wheel_target_diff_delta_mm_s =
        line_command.wheel_target_diff_delta_mm_s;
    s_status.schedule_progress_permille =
        line_command.schedule_progress_permille;
    s_status.schedule_speed_boost_mm_s =
        line_command.schedule_speed_boost_mm_s;
    s_status.behind_schedule = line_command.behind_schedule;
    s_status.key1_progress_error_permille =
        -line_command.schedule_progress_permille;
    s_status.key1_progress_boost_allowed =
        line_command.schedule_boost_allowed;
    s_status.key1_center_speed_priority =
        (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) &&
        (line_command.mode == LINE_MODE_TRACK) &&
        !line_command.edge_warning &&
        !line_command.key1_arc_line_grace_active &&
        !line_command.finish_speed_limited;
    if (s_status.task_mode != H_TASK_KEY1_FAST_LAP_STOP_A) {
        s_status.key1_progress_boost_block_reason =
            KEY1_BOOST_BLOCK_NOT_KEY1;
    } else if (!s_status.line_valid) {
        s_status.key1_progress_boost_block_reason =
            KEY1_BOOST_BLOCK_LINE_INVALID;
    } else if (line_command.edge_warning) {
        s_status.key1_progress_boost_block_reason =
            KEY1_BOOST_BLOCK_EDGE;
    } else if ((line_command.mode == LINE_MODE_SEARCH) ||
               (line_command.mode == LINE_MODE_FINISH_REACQUIRE)) {
        s_status.key1_progress_boost_block_reason =
            KEY1_BOOST_BLOCK_LOST;
    } else if (line_command.a_search_active ||
               line_command.finish_speed_limited) {
        s_status.key1_progress_boost_block_reason =
            KEY1_BOOST_BLOCK_FINISH;
    } else if ((line_command.key1_da_speed_state !=
                DA_SPEED_NORMAL) ||
               (abs_i32(line_command.control_position) >
                LOAD_COMP_STABLE_ERROR_MAX)) {
        s_status.key1_progress_boost_block_reason =
            KEY1_BOOST_BLOCK_UNSTABLE;
    } else if (!line_command.schedule_boost_allowed) {
        s_status.key1_progress_boost_block_reason =
            KEY1_BOOST_BLOCK_PWM_LIMIT;
    } else {
        s_status.key1_progress_boost_block_reason =
            KEY1_BOOST_BLOCK_NONE;
    }
    s_status.key1_progress_boost_allowed =
        s_status.key1_progress_boost_block_reason ==
        KEY1_BOOST_BLOCK_NONE;
    s_status.key1_da_speed_state =
        line_command.key1_da_speed_state;
    s_status.key1_da_pending_ms =
        line_command.key1_da_pending_ms;
    s_status.key1_da_active_ms =
        line_command.key1_da_active_ms;
    s_status.key1_da_speed_request_mm_s =
        line_command.key1_da_speed_request_mm_s;
    s_status.key1_da_speed_slewed_mm_s =
        line_command.key1_da_speed_slewed_mm_s;
    s_status.key1_da_min_speed_applied =
        line_command.key1_da_min_speed_applied;
    s_status.key1_da_stutter_detected =
        line_command.key1_da_stutter_detected;
    s_status.key1_da_target_drop_mm_s =
        line_command.key1_da_target_drop_mm_s;
    s_status.key1_a_search_detect_only =
        line_command.key1_a_search_detect_only;
    s_status.key1_final_decel_active =
        line_command.key1_final_decel_active;
    s_status.load_comp_active =
        line_command.load_comp_active;
    s_status.load_comp_deficit_permille =
        line_command.load_comp_deficit_permille;
    s_status.load_comp_boost_mm_s =
        line_command.load_comp_boost_mm_s;
    s_status.cruise_scale_permille =
        line_command.cruise_scale_permille;
    s_status.key3_base_center_speed_mm_s =
        line_command.key3_base_center_speed_mm_s;
    s_status.key3_scaled_center_speed_mm_s =
        line_command.key3_scaled_center_speed_mm_s;
    s_status.effective_pwm_max_ticks =
        line_command.effective_pwm_max_ticks;
    s_status.key2_ab_normal_speed_mm_s =
        (s_status.task_mode == H_TASK_KEY2_STABLE_AB) ?
        KEY2_AB_NORMAL_SPEED_MM_S : 0;
    s_status.key2_pwm_max_effective =
        (s_status.task_mode == H_TASK_KEY2_STABLE_AB) ?
        line_command.effective_pwm_max_ticks : 0;
    s_status.target_lap_ms = line_command.target_lap_ms;
    s_status.score_deadline_ms = line_command.score_deadline_ms;
    s_status.score_overtime = line_command.score_overtime;
    s_status.safety_timeout_ms = line_command.safety_timeout_ms;
    s_status.a_search_active = line_command.a_search_active;
    s_status.lap_distance_mm = line_command.lap_distance_mm;
    s_status.run_time_ms = line_command.run_time_ms;
    s_status.line_lost_ticks = line_command.lost_ticks;
    s_status.line_lost_ms =
        (uint32_t)line_command.lost_ticks *
        (CONTROL_PERIOD_US / 1000U);
    s_status.line_zone = line_command.zone;
    s_status.edge_warning = line_command.edge_warning;
    s_status.last_valid_error = line_command.last_valid_error;
    s_status.lost_recovery_direction =
        line_command.lost_recovery_direction;
    s_status.lost_recovery_distance_mm =
        line_command.lost_recovery_distance_mm;
    s_status.lost_timeout_limit_ms =
        line_command.lost_timeout_limit_ms;
    if (!service_task_completion(
        &line, s_status.run_time_ms, marker_event)) {
        return;
    }
    if (line_command.finished) {
        stop_vehicle(false, LINE_MODE_COMPLETE,
                     STOP_REASON_NORMAL_FINISH);
        return;
    }
    if (line_command.safety_stop) {
        stop_vehicle(true, LINE_MODE_LOST_STOP,
                     (s_status.task_mode ==
                      H_TASK_KEY1_FAST_LAP_STOP_A) ?
                     STOP_REASON_KEY1_LINE_LOST :
                     STOP_REASON_LINE_LOST);
        return;
    }

    /* Assert PA22 before motion_controller_update() applies the first startup
     * ramp command, and clear it when the task-specific ramp time expires. */
    update_maix_accel_signal();

    {
        bool allow_imu = have_imu && !s_status.direction_check_active &&
            (line_command.mode != LINE_MODE_SEARCH) &&
            (line_command.mode != LINE_MODE_FINISH_REACQUIRE);
        int32_t left_target_mm_s;
        int32_t right_target_mm_s;
        int32_t yaw_correction = yaw_controller_update(
            line_command.angular_mrad_s,
            allow_imu ? gyro_rate_mrad_s : 0,
            encoder_rate_mrad_s,
            allow_imu);

        yaw_correction += update_key1_heading_alignment(
            &line_command, have_imu);
        command_to_speed_targets(&line_command, yaw_correction,
                                 &left_target_mm_s,
                                 &right_target_mm_s);
        s_status.key1_effective_center_target_mm_s =
            (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) ?
            ((left_target_mm_s + right_target_mm_s) / 2) : 0;
        s_status.key1_steering_clamp_active =
            (s_status.task_mode == H_TASK_KEY1_FAST_LAP_STOP_A) &&
            s_status.inner_speed_limit_active;
        s_status.key1_min_inner_speed_applied_mm_s =
            s_status.key1_steering_clamp_active ?
            line_command.min_inner_speed_mm_s : 0;
        s_status.left_target_mm_s = left_target_mm_s;
        s_status.right_target_mm_s = right_target_mm_s;
        s_status.left_target_q8 =
            wheel_mm_s_to_q8(left_target_mm_s);
        s_status.right_target_q8 =
            wheel_mm_s_to_q8(right_target_mm_s);
        if (direction_feedback_failed()) {
            stop_vehicle(true, LINE_MODE_LOST_STOP,
                         STOP_REASON_DIRECTION_FAULT);
            return;
        }
        yaw_controller_get_status(&yaw_status);
        s_status.imu_used = yaw_status.imu_used;
        s_status.desired_yaw_rate_mrad_s =
            yaw_status.desired_rate_mrad_s;
        s_status.measured_yaw_rate_mrad_s =
            yaw_status.measured_rate_mrad_s;
        s_status.heading_error_mrad = yaw_status.heading_error_mrad;
        s_status.yaw_correction_mm_s = yaw_status.correction_mm_s;
        s_yaw_fraction += (int64_t)yaw_status.measured_rate_mrad_s *
                          CONTROL_PERIOD_US;
        {
            int32_t yaw_increment =
                (int32_t)(s_yaw_fraction / 1000000LL);
            s_yaw_fraction %= 1000000LL;
            s_status.yaw_mrad = wrap_yaw(
                s_status.yaw_mrad + yaw_increment);
        }
    }

    motion_controller_update(s_status.left_target_mm_s,
                             s_status.right_target_mm_s,
                             s_status.left_speed_mm_s,
                             s_status.right_speed_mm_s,
                             s_status.run_time_ms,
                             (s_status.line_mode == LINE_MODE_SEARCH) ||
                             (s_status.line_mode ==
                              LINE_MODE_FINISH_REACQUIRE),
                             s_status.line_mode ==
                                 LINE_MODE_FINISH_REACQUIRE,
                             s_status.run_profile,
                             s_status.start_state ==
                                 START_STATE_ACQUIRE,
                             s_status.key1_marker_crawl_active ||
                                 s_status.key1_final_align_active,
                             s_status.line_valid);
    {
        motion_control_status_t motion_status;
        motion_controller_get_status(&motion_status);
        s_status.control_mode = motion_status.mode;
        s_status.target_base_pwm =
            motion_status.target_base_pwm;
        s_status.base_pwm = motion_status.base_pwm;
        s_status.correction_raw_pwm =
            motion_status.correction_raw_pwm;
        s_status.correction_limit_pwm =
            motion_status.correction_limit_pwm;
        s_status.correction_output_pwm =
            motion_status.correction_output_pwm;
        s_status.left_trim_pwm = motion_status.left_trim_pwm;
        s_status.right_trim_pwm = motion_status.right_trim_pwm;
        s_status.left_pre_limit_pwm =
            motion_status.left_pre_limit_pwm;
        s_status.right_pre_limit_pwm =
            motion_status.right_pre_limit_pwm;
        s_status.output_limit_pwm =
            motion_status.output_limit_pwm;
        s_status.left_speed_error_mm_s =
            motion_status.left_speed_error_mm_s;
        s_status.right_speed_error_mm_s =
            motion_status.right_speed_error_mm_s;
        s_status.left_pwm_feedforward =
            motion_status.left_pwm_feedforward;
        s_status.right_pwm_feedforward =
            motion_status.right_pwm_feedforward;
        s_status.left_pwm_pi = motion_status.left_pwm_pi;
        s_status.right_pwm_pi = motion_status.right_pwm_pi;
        s_status.left_speed_saturated =
            motion_status.left_speed_saturated;
        s_status.right_speed_saturated =
            motion_status.right_speed_saturated;
        s_status.key1_crawl_pi_l =
            motion_status.left_pwm_pi;
        s_status.key1_crawl_pi_r =
            motion_status.right_pwm_pi;
        s_status.key1_crawl_pi_clamp_active =
            motion_status.key1_crawl_pi_clamp_active;
        s_status.key1_crawl_stall_active =
            motion_status.key1_crawl_stall_active;
        s_status.key1_crawl_stall_ms =
            motion_status.key1_crawl_stall_ms;
        s_status.key1_crawl_breakaway_active =
            motion_status.key1_crawl_breakaway_active;
        s_status.key1_crawl_pwm_ff_min =
            motion_status.key1_crawl_pwm_ff_min;
    }
    s_status.left_pwm = motor_driver_get_left_pwm();
    s_status.right_pwm = motor_driver_get_right_pwm();
    s_status.key2_pwm_limit_active =
        (s_status.task_mode == H_TASK_KEY2_STABLE_AB) &&
        (s_status.left_speed_saturated ||
         s_status.right_speed_saturated ||
         (s_status.left_pwm >= KEY2_PWM_MAX_TICKS) ||
         (s_status.right_pwm >= KEY2_PWM_MAX_TICKS));
    update_saturation_diagnostic();
    update_steer_response_diagnostic();
    update_key1_speed_capability();
    if (update_stall_counter(s_status.left_target_q8,
                             s_status.left_measured_q8,
                             s_status.left_pwm,
                             &s_left_stall_ticks)) {
        s_status.left_stall_fault = true;
    }
    if (update_stall_counter(s_status.right_target_q8,
                             s_status.right_measured_q8,
                             s_status.right_pwm,
                             &s_right_stall_ticks)) {
        s_status.right_stall_fault = true;
    }
    s_status.left_stall_ticks = s_left_stall_ticks;
    s_status.right_stall_ticks = s_right_stall_ticks;
    if (s_status.left_stall_fault || s_status.right_stall_fault) {
        stop_vehicle(true, LINE_MODE_LOST_STOP,
                     STOP_REASON_STALL);
    }
}

void control_loop_get_status(line_follower_status_t *status)
{
    if (status == 0) {
        return;
    }
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    *status = s_status;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

bool control_loop_take_telemetry_due(void)
{
    bool due;
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    due = s_telemetry_due;
    s_telemetry_due = false;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    return due;
}

bool control_loop_take_imu_sample_due(void)
{
    bool due;
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    due = s_imu_sample_due;
    s_imu_sample_due = false;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    return due;
}

void control_loop_set_imu_sample(int32_t gyro_z_mdps, bool calibrated)
{
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    s_imu_gyro_z_mdps = gyro_z_mdps;
    s_imu_sample_valid = true;
    s_imu_calibrated = calibrated;
    s_imu_age_ticks = 0U;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

void control_loop_invalidate_imu_sample(void)
{
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    s_imu_sample_valid = false;
    s_status.imu_read_errors++;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

bool control_loop_request_start(void)
{
    bool accepted;

    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    accepted = !s_diagnostic_requested && !s_diagnostic_active &&
        !s_power_recovery_active;
    if (accepted) {
        s_remote_request = REMOTE_REQUEST_START;
    }
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    return accepted;
}

void control_loop_request_stop(void)
{
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    s_remote_request = REMOTE_REQUEST_STOP;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

void control_loop_request_diagnostic_stop(void)
{
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    /* A STOP replaces any queued START before the ISR can observe it. */
    s_remote_request = REMOTE_REQUEST_STOP;
    s_diagnostic_requested = !s_power_recovery_active;
    if (s_power_recovery_active) {
        s_diagnostic_active = false;
    }
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

bool control_loop_try_enter_diagnostic(void)
{
    bool entered = false;

    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    if (s_diagnostic_requested && !s_status.running &&
        !s_power_recovery_active) {
        /* Clear every pre-diagnostic request before enabling test output. */
        s_remote_request = REMOTE_REQUEST_NONE;
        s_diagnostic_requested = false;
        s_diagnostic_active = true;
        entered = true;
    }
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    return entered;
}

void control_loop_exit_diagnostic(void)
{
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    /* Leave a STOP queued so unlocking can never revive an old START. */
    s_remote_request = REMOTE_REQUEST_STOP;
    s_diagnostic_requested = false;
    s_diagnostic_active = false;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

bool control_loop_diagnostic_interlocked(void)
{
    bool interlocked;

    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    interlocked = s_diagnostic_requested || s_diagnostic_active;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    return interlocked;
}

bool control_loop_set_speed_scale_q10(uint16_t scale_q10)
{
    bool accepted;
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    accepted = !s_status.running &&
        (scale_q10 > 0U) &&
        (scale_q10 <= SPEED_SCALE_FULL_Q10);
    if (accepted) {
        s_speed_scale_q10 = scale_q10;
        s_status.speed_scale_q10 = scale_q10;
        motion_controller_set_gentle_start(scale_q10 <= SPEED_SCALE_LOW_Q10);
    }
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    return accepted;
}

void control_loop_end_power_recovery(void)
{
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    /* Releasing the guard never releases a request captured before it. */
    s_remote_request = REMOTE_REQUEST_NONE;
    s_diagnostic_requested = false;
    s_diagnostic_active = false;
    s_power_recovery_active = false;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

bool control_loop_power_recovery_active(void)
{
    bool active;

    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    active = s_power_recovery_active;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    return active;
}
