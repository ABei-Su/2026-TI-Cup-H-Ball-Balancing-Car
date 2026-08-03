#include <control/line_controller.h>

#include <common/math_utils.h>
#include <config/robot_config.h>

#include <limits.h>

#define PI_SCALED_100000 314159L
#define Q10_ONE              1024L

const stable_line_control_config_t g_stable_line_control = {
    LINE_SPEED_KP_NUM,
    LINE_SPEED_KP_DEN,
    LINE_SPEED_KD_NUM,
    LINE_SPEED_KD_DEN,
    STABLE_LINE_CENTER_DEADBAND,
    STABLE_LINE_CORR_LIMIT_MM_S,
    STABLE_EDGE_CORR_LIMIT_MM_S,
    STABLE_EDGE_ENTER_POS,
    STABLE_EDGE_EXIT_POS,
    STABLE_EDGE_ENTER_BLACK_COUNT,
    STABLE_EDGE_CONFIRM_TICKS,
    STABLE_EDGE_CONFIRM_TICKS,
    STABLE_LINE_CORR_SLEW_MM_S_PER_TICK,
    STABLE_LOST_RECOVERY_SPEED_MM_S,
    STABLE_LOST_RECOVERY_CORR_MM_S,
    STABLE_LOST_TIMEOUT_MS,
    STABLE_LOST_DISTANCE_LIMIT_MM
};

const task_speed_profile_t g_key1_fast_speed_profile = {
    KEY1_SPEED_STRAIGHT_MM_S,
    KEY1_SPEED_ARC_MM_S,
    KEY1_SPEED_NORMAL_TURN_MM_S,
    KEY1_SPEED_EDGE_MM_S,
    KEY1_SPEED_A_SEARCH_MM_S,
    KEY1_FINAL_CRAWL_SPEED_MM_S,
    KEY1_SPEED_RAMP_UP_MM_S_PER_TICK,
    KEY1_SPEED_RAMP_DOWN_MM_S_PER_TICK,
    KEY1_MIN_TRACK_INNER_SPEED_MM_S,
    KEY1_TARGET_LAP_MS
};

const task_speed_profile_t g_key3_stable_speed_profile = {
    KEY3_SPEED_STRAIGHT_MM_S,
    KEY3_SPEED_ARC_MM_S,
    KEY3_SPEED_STRAIGHT_MM_S,
    KEY3_SPEED_EDGE_MM_S,
    KEY3_SPEED_A_SEARCH_MM_S,
    KEY3_FINAL_SPEED_MM_S,
    KEY3_SPEED_RAMP_UP_MM_S_PER_TICK,
    KEY3_SPEED_RAMP_DOWN_MM_S_PER_TICK,
    0,
    KEY3_TARGET_LAP_MS
};

static line_mode_t s_mode;
static track_phase_t s_phase;
static run_profile_t s_run_profile;
static const stable_line_control_config_t *s_control_config;
static const task_speed_profile_t *s_speed_profile;
static bool s_running;
static bool s_finish_crawl_enabled;
static int32_t s_run_left_start;
static int32_t s_run_right_start;
static int32_t s_finish_left_start;
static int32_t s_finish_right_start;
static uint32_t s_run_ticks;
static uint16_t s_curve_blend_q10;
static int32_t s_control_position;
static int32_t s_previous_raw_position;
static int32_t s_previous_error;
static int32_t s_error_rate;
static int32_t s_line_correction_speed;
static int32_t s_curve_feedforward_speed;
static int32_t s_center_ramped_speed;
static int32_t s_last_valid_error;
static int8_t s_last_line_sign;
static uint32_t s_last_control_frame_count;
static bool s_pd_frame_pending;
static uint16_t s_lost_ticks;
static uint32_t s_lost_start_distance_mm;
static uint32_t s_lost_recovery_distance_mm;
static uint8_t s_reacquire_frames;
static uint32_t s_reacquire_frame_count;
static uint8_t s_finish_confirm_ticks;
static uint32_t s_oscillation_window_start_tick;
static uint8_t s_line_error_sign_change_count;
static int8_t s_oscillation_last_sign;
static bool s_line_oscillation_active;
static line_zone_t s_line_zone;
static bool s_stable_edge_active;
static uint16_t s_stable_edge_enter_ticks;
static uint16_t s_stable_edge_exit_ticks;
static uint32_t s_command_window_start_tick;
static uint8_t s_edge_mode_toggle_count;
static uint8_t s_center_delta_event_count;
static uint8_t s_line_corr_delta_event_count;
static uint8_t s_wheel_diff_delta_event_count;
static uint16_t s_command_oscillation_hold_ticks;
static bool s_command_oscillation_active;
static bool s_command_event_latched;
static command_oscillation_reason_t s_command_oscillation_reason;
static line_zone_t s_previous_command_zone;
static bool s_command_history_valid;
static int32_t s_previous_command_center;
static int32_t s_previous_command_correction;
static int32_t s_previous_command_wheel_diff;
static int32_t s_center_target_delta;
static int32_t s_line_correction_delta;
static int32_t s_wheel_target_diff_delta;
static int32_t s_finish_speed_limit_mm_s;
static bool s_post_pass_active;
static bool s_post_pass_force_ab_phase;
static int32_t s_startup_previous_abs_error;
static uint8_t s_startup_error_improving_frames;
static bool s_key1_speed_headroom;
static bool s_key3_pwm_saturated;
static uint32_t s_current_distance_mm;
static int32_t s_measured_center_speed_mm_s;
static key1_da_speed_state_t s_key1_da_speed_state;
static uint16_t s_key1_da_enter_ticks;
static uint16_t s_key1_da_severe_ticks;
static uint16_t s_key1_da_exit_ticks;
static uint32_t s_key1_da_active_ticks;
static int32_t s_key1_da_speed_request_mm_s;
static bool s_key1_da_min_speed_applied;
static uint16_t s_key1_da_stutter_window_ticks;
static int32_t s_key1_da_stutter_window_max_mm_s;
static bool s_key1_da_stutter_detected;
static int32_t s_key1_da_target_drop_mm_s;
static uint16_t s_load_confirm_ticks;
static bool s_load_comp_active;
static int32_t s_load_comp_deficit_permille;
static int32_t s_load_comp_boost_mm_s;
static uint16_t s_cruise_scale_permille;
static int32_t s_key3_base_center_speed_mm_s;
static int32_t s_key3_scaled_center_speed_mm_s;
typedef struct {
    int8_t last_large_error_sign;
    uint8_t large_sign_cross_count;
    uint32_t window_start_tick;
    uint16_t hold_ticks;
    uint16_t stable_ticks;
    bool active;
} key1_bc_oscillation_state_t;

static key1_bc_oscillation_state_t s_key1_bc_oscillation;
static key1_bc_cd_transition_state_t s_key1_bc_cd_state;
static track_phase_t s_previous_phase;
static uint32_t s_key1_bc_exit_start_mm;
static int32_t s_key1_bc_exit_curve_ff_start_mm_s;
static uint32_t s_key1_cd_reacquire_start_tick;
static uint16_t s_key1_cd_center_confirm_ticks;
static bool s_key1_cd_reacquire_timed_out;
static int32_t s_key1_bc_curve_ff_raw_mm_s;
static int32_t s_key1_bc_line_corr_raw_mm_s;
static int32_t s_key1_bc_line_corr_filtered_mm_s;
static int32_t s_key1_bc_total_steer_raw_mm_s;
static int32_t s_key1_bc_total_steer_limited_mm_s;
static bool s_key1_bc_steer_min_active;
static bool s_key1_bc_steer_max_active;
static key1_arc_section_t s_key1_arc_section;
static uint16_t s_key1_arc_progress_permille;
static key1_arc_edge_state_t s_key1_arc_edge_state;
static uint16_t s_key1_arc_edge_enter_ticks;
static uint16_t s_key1_arc_edge_severe_ticks;
static uint16_t s_key1_arc_edge_exit_ticks;
static uint8_t
    s_key1_arc_line_masks[KEY1_ARC_LINE_UNION_SAMPLE_COUNT];
static uint32_t
    s_key1_arc_line_mask_ticks[KEY1_ARC_LINE_UNION_SAMPLE_COUNT];
static uint8_t s_key1_arc_line_mask_head;
static uint8_t s_key1_arc_line_mask_count;
static uint32_t s_key1_arc_last_frame_count;
static uint8_t s_key1_arc_line_union_mask;
static uint32_t s_key1_arc_last_valid_tick;
static bool s_key1_arc_have_valid_line;
static bool s_key1_arc_line_grace_active;
static uint32_t s_key1_arc_line_grace_start_tick;
static uint16_t s_key1_arc_reacquire_ticks;
static int32_t s_key1_arc_grace_start_error;
static int32_t s_key1_arc_curve_ff_raw_mm_s;
static int32_t s_key1_arc_line_corr_raw_mm_s;
static int32_t s_key1_arc_line_corr_filtered_mm_s;
static int32_t s_key1_arc_total_steer_raw_mm_s;
static int32_t s_key1_arc_total_steer_limited_mm_s;
static bool s_key1_arc_steer_direction_preserved;
static bool s_key1_arc_steer_min_active;
static bool s_key1_arc_steer_max_active;
static int32_t s_key1_phase_base_speed_mm_s;
static int32_t s_key1_phase_request_speed_mm_s;
static int32_t s_key1_slewed_center_speed_mm_s;
static bool s_key1_phase_speed_blend_active;
static key1_speed_limit_reason_t s_key1_speed_limit_reason;
static bool s_key1_fast_a_search_active;
static key1_finish_decel_stage_t s_key1_finish_decel_stage;
static int32_t s_key1_finish_entry_target_speed_mm_s;
static int32_t s_key1_finish_entry_actual_speed_mm_s;
static bool s_key1_finish_entry_speed_ok;
static bool s_key1_finish_speed_governor_active;
typedef struct {
    uint32_t b_mm;
    uint32_t c_mm;
    uint32_t d_mm;
    uint32_t a_finish_mm;
} key1_track_geometry_t;

static const key1_track_geometry_t s_key1_geometry = {
    KEY1_GEOMETRY_B_MM,
    KEY1_GEOMETRY_C_MM,
    KEY1_GEOMETRY_D_MM,
    KEY1_GEOMETRY_A_MM
};
static key1_phase_gate_state_t s_key1_phase_gate_state;
static uint16_t s_key1_phase_confirm_ticks;
static uint16_t s_key1_phase_exit_confirm_ticks;
static bool s_key1_phase_force_active;
static int32_t s_key1_phase_entry_offset_mm;
static uint32_t s_key1_phase_entry_start_mm;
static uint32_t s_key1_phase_entry_blend_remaining_mm;
static uint16_t s_key1_bc_progress_cal_permille;
static uint16_t s_key1_da_progress_cal_permille;
static key1_speed_reduction_source_t
    s_key1_speed_reduction_source;

static int32_t interpolate_speed_by_distance(
    uint32_t distance_mm, uint32_t start_mm, uint32_t end_mm,
    int32_t start_speed, int32_t end_speed);
static track_phase_t phase_for_distance(uint32_t distance_mm);

static bool key1_da_stable_range(uint32_t distance_mm)
{
    return (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
           (distance_mm >= KEY1_DA_STABLE_START_MM) &&
           (distance_mm < KEY1_DA_STABLE_END_MM);
}

static uint16_t key1_geometry_progress_permille(
    uint32_t distance_mm, uint32_t start_mm, uint32_t end_mm)
{
    uint32_t progress;

    if ((end_mm <= start_mm) || (distance_mm <= start_mm)) {
        return 0U;
    }
    if (distance_mm >= end_mm) {
        return 1000U;
    }
    progress = (uint32_t)(
        ((uint64_t)(distance_mm - start_mm) * 1000ULL) /
        (uint64_t)(end_mm - start_mm));
    return (uint16_t)((progress > 1000U) ? 1000U : progress);
}

static bool key1_entry_sensor_confirmed(
    const yahboom_ir8_sample_t *sample)
{
    return sample->communication_ok &&
           sample->raw_line_valid &&
           !sample->junction &&
           (abs_i32(sample->raw_position) >=
            KEY1_PHASE_ENTRY_SENSOR_POS);
}

static bool key1_exit_sensor_confirmed(
    const yahboom_ir8_sample_t *sample)
{
    return sample->communication_ok &&
           sample->raw_line_valid &&
           (abs_i32(sample->raw_position) <=
            KEY1_CD_CENTER_EXIT_POS) &&
           (sample->raw_active_count >=
            KEY1_CD_CENTER_EXIT_BLACK_MIN);
}

static void activate_key1_arc(track_phase_t phase,
                              uint32_t distance_mm,
                              uint32_t geometry_start_mm,
                              bool forced)
{
    s_phase = phase;
    s_key1_phase_gate_state = KEY1_PHASE_ACTIVE;
    s_key1_phase_force_active = forced;
    s_key1_phase_entry_offset_mm =
        (distance_mm >= geometry_start_mm) ?
        (int32_t)(distance_mm - geometry_start_mm) :
        -(int32_t)(geometry_start_mm - distance_mm);
    s_key1_phase_entry_start_mm = distance_mm;
    s_key1_phase_entry_blend_remaining_mm =
        KEY1_PHASE_ENTRY_BLEND_MM;
    s_key1_phase_confirm_ticks = 0U;
    s_key1_phase_exit_confirm_ticks = 0U;
}

static void service_key1_geometry_phase(
    const yahboom_ir8_sample_t *sample, uint32_t distance_mm)
{
    uint32_t entry_start;
    uint32_t early_limit;
    uint32_t force_after;
    uint16_t confirm_ticks;

    if (s_run_profile != RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        s_phase = phase_for_distance(distance_mm);
        return;
    }

    if (s_phase == TRACK_PHASE_AB_STRAIGHT) {
        entry_start =
            s_key1_geometry.b_mm - KEY1_BC_ENTRY_ARM_BEFORE_MM;
        early_limit =
            s_key1_geometry.b_mm - KEY1_BC_ENTRY_EARLY_LIMIT_MM;
        force_after =
            s_key1_geometry.b_mm + KEY1_BC_ENTRY_FORCE_AFTER_MM;
        confirm_ticks = KEY1_BC_ENTRY_CONFIRM_TICKS;
        if (distance_mm < entry_start) {
            s_key1_phase_gate_state = KEY1_PHASE_APPROACH;
            s_key1_phase_confirm_ticks = 0U;
            return;
        }
        if (s_key1_phase_gate_state == KEY1_PHASE_APPROACH) {
            s_key1_phase_gate_state = KEY1_PHASE_ARMED;
        }
        if ((distance_mm >= early_limit) &&
            key1_entry_sensor_confirmed(sample)) {
            s_key1_phase_gate_state = KEY1_PHASE_CONFIRMING;
            if (s_key1_phase_confirm_ticks < UINT16_MAX) {
                s_key1_phase_confirm_ticks++;
            }
        } else if (s_key1_phase_gate_state ==
                   KEY1_PHASE_CONFIRMING) {
            s_key1_phase_gate_state = KEY1_PHASE_ARMED;
            s_key1_phase_confirm_ticks = 0U;
        }
        if (s_key1_phase_confirm_ticks >= confirm_ticks) {
            activate_key1_arc(
                TRACK_PHASE_BC_ARC, distance_mm,
                s_key1_geometry.b_mm, false);
        } else if (distance_mm >= force_after) {
            activate_key1_arc(
                TRACK_PHASE_BC_ARC, distance_mm,
                s_key1_geometry.b_mm, true);
        }
        return;
    }

    if (s_phase == TRACK_PHASE_BC_ARC) {
        s_key1_phase_gate_state = KEY1_PHASE_ACTIVE;
        if (distance_mm >=
            (s_key1_geometry.c_mm - KEY1_ARC_EXIT_HYST_MM)) {
            if (key1_exit_sensor_confirmed(sample)) {
                s_key1_phase_gate_state =
                    KEY1_PHASE_EXIT_CONFIRMING;
                if (s_key1_phase_exit_confirm_ticks < UINT16_MAX) {
                    s_key1_phase_exit_confirm_ticks++;
                }
            } else {
                s_key1_phase_exit_confirm_ticks = 0U;
            }
            if ((s_key1_phase_exit_confirm_ticks >=
                 KEY1_ARC_EXIT_CONFIRM_TICKS) ||
                (distance_mm >=
                 (s_key1_geometry.c_mm +
                  KEY1_ARC_EXIT_HYST_MM))) {
                s_phase = TRACK_PHASE_CD_STRAIGHT;
                s_key1_phase_gate_state = KEY1_PHASE_APPROACH;
                s_key1_phase_force_active = false;
                s_key1_phase_confirm_ticks = 0U;
                s_key1_phase_exit_confirm_ticks = 0U;
            }
        }
        return;
    }

    if (s_phase == TRACK_PHASE_CD_STRAIGHT) {
        entry_start =
            s_key1_geometry.d_mm - KEY1_DA_ENTRY_ARM_BEFORE_MM;
        early_limit =
            s_key1_geometry.d_mm - KEY1_DA_ENTRY_EARLY_LIMIT_MM;
        force_after =
            s_key1_geometry.d_mm + KEY1_DA_ENTRY_FORCE_AFTER_MM;
        confirm_ticks = KEY1_DA_ENTRY_CONFIRM_TICKS;
        if (distance_mm < entry_start) {
            s_key1_phase_gate_state = KEY1_PHASE_APPROACH;
            s_key1_phase_confirm_ticks = 0U;
            return;
        }
        if (s_key1_phase_gate_state == KEY1_PHASE_APPROACH) {
            s_key1_phase_gate_state = KEY1_PHASE_ARMED;
        }
        if ((distance_mm >= early_limit) &&
            key1_entry_sensor_confirmed(sample)) {
            s_key1_phase_gate_state = KEY1_PHASE_CONFIRMING;
            if (s_key1_phase_confirm_ticks < UINT16_MAX) {
                s_key1_phase_confirm_ticks++;
            }
        } else if (s_key1_phase_gate_state ==
                   KEY1_PHASE_CONFIRMING) {
            s_key1_phase_gate_state = KEY1_PHASE_ARMED;
            s_key1_phase_confirm_ticks = 0U;
        }
        if (s_key1_phase_confirm_ticks >= confirm_ticks) {
            activate_key1_arc(
                TRACK_PHASE_DA_ARC, distance_mm,
                s_key1_geometry.d_mm, false);
        } else if (distance_mm >= force_after) {
            activate_key1_arc(
                TRACK_PHASE_DA_ARC, distance_mm,
                s_key1_geometry.d_mm, true);
        }
        return;
    }

    if (s_phase == TRACK_PHASE_DA_ARC) {
        s_key1_phase_gate_state = KEY1_PHASE_ACTIVE;
    }
}

static key1_arc_section_t key1_arc_section_for_distance(
    uint32_t distance_mm, uint16_t *progress_permille)
{
    *progress_permille = 0U;
    s_key1_bc_progress_cal_permille = 0U;
    s_key1_da_progress_cal_permille = 0U;
    if (s_run_profile != RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        return KEY1_ARC_SECTION_NONE;
    }
    if (s_phase == TRACK_PHASE_BC_ARC) {
        s_key1_bc_progress_cal_permille =
            key1_geometry_progress_permille(
                distance_mm, s_key1_geometry.b_mm,
                s_key1_geometry.c_mm);
        *progress_permille = s_key1_bc_progress_cal_permille;
        return (*progress_permille < 500U) ?
            KEY1_ARC_SECTION_BC_Q1 :
            KEY1_ARC_SECTION_BC_Q2;
    }
    if (s_phase == TRACK_PHASE_DA_ARC) {
        s_key1_da_progress_cal_permille =
            key1_geometry_progress_permille(
                distance_mm, s_key1_geometry.d_mm,
                s_key1_geometry.a_finish_mm);
        *progress_permille = s_key1_da_progress_cal_permille;
        return (*progress_permille < 500U) ?
            KEY1_ARC_SECTION_DA_Q1 :
            KEY1_ARC_SECTION_DA_Q2;
    }
    return KEY1_ARC_SECTION_NONE;
}

static bool key1_arc_q1_active(void)
{
    return (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
           ((s_key1_arc_section == KEY1_ARC_SECTION_BC_Q1) ||
            (s_key1_arc_section == KEY1_ARC_SECTION_DA_Q1));
}

static bool key1_da_q1_active(void)
{
    return s_key1_arc_section == KEY1_ARC_SECTION_DA_Q1;
}

static bool key1_a_search_detect_only_range(uint32_t distance_mm)
{
    return (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
           (distance_mm >= A_SEARCH_ENABLE_MM) &&
           (distance_mm < KEY1_A_SEARCH_DETECT_ONLY_END_MM);
}

static bool key1_bc_control_active(void)
{
    return (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
           (s_phase == TRACK_PHASE_BC_ARC);
}

static bool key1_cd_transition_active(void)
{
    return (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
           (s_phase == TRACK_PHASE_CD_STRAIGHT) &&
           ((s_key1_bc_cd_state == KEY1_BC_EXIT_BLEND) ||
            (s_key1_bc_cd_state == KEY1_CD_REACQUIRE));
}

static uint32_t encoder_delta_abs(int32_t current, int32_t start)
{
    int64_t delta = (int64_t)current - (int64_t)start;

    if (delta < 0) {
        delta = -delta;
    }
    return (delta > UINT32_MAX) ? UINT32_MAX : (uint32_t)delta;
}

static uint32_t average_distance_counts(int32_t left_current,
                                        int32_t right_current,
                                        int32_t left_start,
                                        int32_t right_start)
{
    uint64_t left = encoder_delta_abs(left_current, left_start);
    uint64_t right = encoder_delta_abs(right_current, right_start);
    uint64_t average = (left + right) / 2ULL;

    return (average > UINT32_MAX) ? UINT32_MAX : (uint32_t)average;
}

static uint32_t counts_to_mm(uint32_t counts)
{
    uint64_t numerator = (uint64_t)counts *
        (uint64_t)PI_SCALED_100000 * WHEEL_DIAMETER_MM *
        ENCODER_DISTANCE_SCALE_NUM;
    uint64_t denominator =
        (uint64_t)ENCODER_COUNTS_PER_WHEEL_REV * 100000ULL *
        ENCODER_DISTANCE_SCALE_DEN;

    return (uint32_t)(numerator / denominator);
}

static uint32_t run_distance_mm(int32_t left_total, int32_t right_total)
{
    return counts_to_mm(average_distance_counts(
        left_total, right_total, s_run_left_start, s_run_right_start));
}

static uint32_t finish_distance_mm(int32_t left_total, int32_t right_total)
{
    return counts_to_mm(average_distance_counts(
        left_total, right_total, s_finish_left_start, s_finish_right_start));
}

static track_phase_t phase_for_distance(uint32_t distance_mm)
{
    uint32_t b_mm = MAP_AB_END_MM;
    uint32_t c_mm = MAP_BC_END_MM;
    uint32_t d_mm = MAP_CD_END_MM;

    if (s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) {
        b_mm = KEY3_GEOMETRY_B_MM;
        c_mm = KEY3_GEOMETRY_C_MM;
        d_mm = KEY3_GEOMETRY_D_MM;
    }
    if (distance_mm >= A_SEARCH_ENABLE_MM) {
        return TRACK_PHASE_A_SEARCH;
    }
    if (distance_mm < b_mm) {
        return TRACK_PHASE_AB_STRAIGHT;
    }
    if (distance_mm < c_mm) {
        return TRACK_PHASE_BC_ARC;
    }
    if (distance_mm < d_mm) {
        return TRACK_PHASE_CD_STRAIGHT;
    }
    return TRACK_PHASE_DA_ARC;
}

static uint16_t transition_up_q10(uint32_t distance_mm,
                                  uint32_t boundary_mm,
                                  uint32_t half_width_mm)
{
    const uint32_t start = boundary_mm - half_width_mm;
    const uint32_t end = boundary_mm + half_width_mm;

    if (distance_mm <= start) {
        return 0U;
    }
    if (distance_mm >= end) {
        return (uint16_t)Q10_ONE;
    }
    return (uint16_t)(((distance_mm - start) * (uint32_t)Q10_ONE) /
                      (2U * half_width_mm));
}

static uint16_t smoothstep_q10(uint16_t linear_q10)
{
    int64_t x = linear_q10;
    int64_t smooth = x * x * ((3LL * Q10_ONE) - (2LL * x));

    smooth /= (int64_t)Q10_ONE * Q10_ONE;
    return (uint16_t)clamp_i32((int32_t)smooth, 0, Q10_ONE);
}

static uint16_t curve_blend_for_distance(uint32_t distance_mm)
{
    uint32_t b_mm = MAP_AB_END_MM;
    uint32_t c_mm = MAP_BC_END_MM;
    uint32_t d_mm = MAP_CD_END_MM;
    uint32_t half = MAP_TRANSITION_HALF_WIDTH_MM;
    bool use_smoothstep = false;
    uint16_t transition;

    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        if ((s_phase == TRACK_PHASE_BC_ARC) ||
            (s_phase == TRACK_PHASE_DA_ARC)) {
            uint32_t travelled =
                (distance_mm >= s_key1_phase_entry_start_mm) ?
                (distance_mm - s_key1_phase_entry_start_mm) : 0U;

            if (travelled < KEY1_PHASE_ENTRY_BLEND_MM) {
                s_key1_phase_entry_blend_remaining_mm =
                    KEY1_PHASE_ENTRY_BLEND_MM - travelled;
                return (uint16_t)(
                    ((uint64_t)travelled * Q10_ONE) /
                    KEY1_PHASE_ENTRY_BLEND_MM);
            }
            s_key1_phase_entry_blend_remaining_mm = 0U;
            return (uint16_t)Q10_ONE;
        }
        s_key1_phase_entry_blend_remaining_mm = 0U;
        return 0U;
    }
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return 0U;
    }
    if (s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) {
        b_mm = KEY3_GEOMETRY_B_MM;
        c_mm = KEY3_GEOMETRY_C_MM;
        d_mm = KEY3_GEOMETRY_D_MM;
        half = KEY3_TRANSITION_HALF_WIDTH_MM;
        use_smoothstep = true;
    }
    if (distance_mm < (b_mm - half)) {
        return 0U;
    }
    if (distance_mm < (b_mm + half)) {
        transition = transition_up_q10(distance_mm, b_mm, half);
        return use_smoothstep ? smoothstep_q10(transition) : transition;
    }
    if (distance_mm < (c_mm - half)) {
        return (uint16_t)Q10_ONE;
    }
    if (distance_mm < (c_mm + half)) {
        transition = transition_up_q10(distance_mm, c_mm, half);
        if (use_smoothstep) {
            transition = smoothstep_q10(transition);
        }
        return (uint16_t)(Q10_ONE - transition);
    }
    if (distance_mm < (d_mm - half)) {
        return 0U;
    }
    if (distance_mm < (d_mm + half)) {
        transition = transition_up_q10(distance_mm, d_mm, half);
        return use_smoothstep ? smoothstep_q10(transition) : transition;
    }
    /*
     * DA is a clockwise arc. Keep its curvature through A search and
     * FINISH_REACQUIRE instead of dropping the feedforward near the marker.
     */
    return (uint16_t)Q10_ONE;
}

static int32_t center_deadband_for_profile(void)
{
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_ERR_CENTER;
    }
    return (s_control_config != 0) ?
        s_control_config->center_deadband : KEY3_ERR_CENTER;
}

static int32_t normal_correction_limit(void)
{
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_LINE_CORR_MAX_MM_S;
    }
    if (s_key1_arc_line_grace_active && key1_arc_q1_active()) {
        return KEY1_ARC_GRACE_CORR_LIMIT_MM_S;
    }
    if (key1_da_stable_range(s_current_distance_mm)) {
        return KEY1_DA_NORMAL_CORR_MAX_MM_S;
    }
    if (key1_cd_transition_active()) {
        return KEY1_CD_REACQUIRE_CORR_MAX_MM_S;
    }
    return s_control_config->normal_corr_limit_mm_s;
}

static int32_t edge_speed(void)
{
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_SPEED_EDGE_MM_S;
    }
    return s_speed_profile->edge_speed_mm_s;
}

static int32_t edge_correction(void)
{
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_EDGE_CORR_SPEED_MM_S;
    }
    if (key1_arc_q1_active()) {
        return s_control_config->edge_corr_limit_mm_s;
    }
    if (key1_da_stable_range(s_current_distance_mm)) {
        return KEY1_DA_EDGE_CORR_MAX_MM_S;
    }
    return s_control_config->edge_corr_limit_mm_s;
}

static int32_t lost_speed(bool finish_reacquire)
{
    if (finish_reacquire) {
        return KEY3_FINISH_REACQUIRE_SPEED_MM_S;
    }
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_SPEED_LOST_RECOVERY_MM_S;
    }
    return s_control_config->lost_recovery_speed_mm_s;
}

static int32_t lost_correction(bool finish_reacquire)
{
    if (finish_reacquire) {
        return KEY3_FINISH_REACQUIRE_CORR_MM_S;
    }
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_LOST_CORR_SPEED_MM_S;
    }
    return s_control_config->lost_recovery_corr_mm_s;
}

static uint32_t target_time_ms(void)
{
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_AB_TARGET_TIME_MS;
    }
    return s_speed_profile->target_lap_ms;
}

static uint32_t score_deadline_ms(void)
{
    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        return KEY1_SCORE_DEADLINE_MS;
    }
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_SCORE_DEADLINE_MS;
    }
    return KEY3_SCORE_DEADLINE_MS;
}

static uint32_t safety_timeout_ms(void)
{
    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        return KEY1_SAFETY_TIMEOUT_MS;
    }
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_SAFETY_TIMEOUT_MS;
    }
    return KEY3_SAFETY_TIMEOUT_MS;
}

static int32_t straight_speed(void)
{
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return s_post_pass_active ?
            KEY2_SPEED_STRAIGHT_MM_S :
            KEY2_AB_NORMAL_SPEED_MM_S;
    }
    return s_speed_profile->straight_speed_mm_s;
}

static int32_t arc_speed(void)
{
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_SPEED_STRAIGHT_MM_S;
    }
    return s_speed_profile->arc_speed_mm_s;
}

static int32_t a_search_speed(uint32_t distance_mm)
{
    int32_t speed = s_speed_profile->a_search_speed_mm_s;

    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        int32_t planned;

        s_key1_finish_entry_target_speed_mm_s =
            KEY1_VALIDATED_BRAKE_ENTRY_SPEED_MM_S;
        s_key1_finish_entry_actual_speed_mm_s =
            s_measured_center_speed_mm_s;
        s_key1_finish_entry_speed_ok =
            s_measured_center_speed_mm_s <=
            (KEY1_VALIDATED_BRAKE_ENTRY_SPEED_MM_S +
             KEY1_FINISH_ENTRY_SPEED_TOL_MM_S);
        if (distance_mm < KEY1_FAST_A_SEARCH_END_MM) {
            s_key1_fast_a_search_active = true;
            s_key1_finish_decel_stage =
                KEY1_FINISH_DECEL_FAST_SEARCH;
            planned = KEY1_FAST_A_SEARCH_SPEED_MM_S;
        } else if (distance_mm < KEY1_FINISH_DECEL_STAGE1_END_MM) {
            s_key1_finish_decel_stage =
                KEY1_FINISH_DECEL_STAGE1;
            planned = interpolate_speed_by_distance(
                distance_mm, KEY1_FAST_A_SEARCH_END_MM,
                KEY1_FINISH_DECEL_STAGE1_END_MM,
                KEY1_FAST_A_SEARCH_SPEED_MM_S,
                KEY1_FINISH_DECEL_STAGE1_END_SPEED_MM_S);
        } else if (distance_mm <
                   KEY1_FINISH_FAST_APPROACH_END_MM) {
            s_key1_finish_decel_stage =
                KEY1_FINISH_DECEL_STAGE2;
            planned = interpolate_speed_by_distance(
                distance_mm, KEY1_FINISH_DECEL_STAGE1_END_MM,
                KEY1_FINISH_FAST_APPROACH_END_MM,
                KEY1_FINISH_DECEL_STAGE1_END_SPEED_MM_S,
                KEY1_FINISH_FAST_APPROACH_SPEED_MM_S);
        } else if (distance_mm < KEY1_FINISH_SEARCH_ENTRY_MM) {
            s_key1_finish_decel_stage =
                KEY1_FINISH_DECEL_FINAL_ENTRY;
            planned = interpolate_speed_by_distance(
                distance_mm, KEY1_FINISH_FAST_APPROACH_END_MM,
                KEY1_FINISH_SEARCH_ENTRY_MM,
                KEY1_FINISH_FAST_APPROACH_SPEED_MM_S,
                KEY1_FINISH_SEARCH_SPEED_MM_S);
        } else {
            s_key1_finish_decel_stage =
                KEY1_FINISH_DECEL_FINAL_ENTRY;
            planned =
                (distance_mm >= KEY1_MARKER_SEARCH_SOFT_END_MM) ?
                KEY1_MARKER_CRAWL_MIN_SPEED_MM_S :
                KEY1_MARKER_CRAWL_SPEED_MM_S;
        }

        s_key1_finish_speed_governor_active =
            (distance_mm >= KEY1_FINISH_DECEL_STAGE1_END_MM) &&
            !s_key1_finish_entry_speed_ok &&
            (s_measured_center_speed_mm_s >
             (planned + KEY1_FINISH_ENTRY_SPEED_TOL_MM_S));
        s_key1_phase_base_speed_mm_s = planned;
        if (s_key1_finish_speed_governor_active) {
            int32_t governor_minimum =
                (distance_mm >= KEY1_MARKER_SEARCH_SOFT_END_MM) ?
                KEY1_MARKER_CRAWL_MIN_SPEED_MM_S :
                KEY1_MARKER_CRAWL_SPEED_MM_S;

            planned -= KEY1_FINISH_GOVERNOR_EXTRA_DECEL_MM_S;
            if (planned < governor_minimum) {
                planned = governor_minimum;
            }
        }
        s_key1_phase_request_speed_mm_s = planned;
        return planned;
    }
    if (distance_mm >= A_SEARCH_SOFT_END_MM) {
        speed = (s_run_profile ==
            RUN_PROFILE_KEY1_FAST_LAP_STOP_A) ?
            s_control_config->lost_recovery_speed_mm_s :
            KEY3_FINISH_REACQUIRE_SPEED_MM_S;
    }
    return speed;
}

static int32_t ramp_up_step(void)
{
    uint32_t run_time_ms =
        s_run_ticks * (CONTROL_PERIOD_US / 1000U);

    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        if (run_time_ms < STABLE_START_SYNC_DISABLE_MS) {
            return KEY2_STABLE_START_RAMP_UP_MM_S_PER_TICK;
        }
        if (!s_post_pass_active &&
            (s_mode == LINE_MODE_TRACK) &&
            (s_line_zone == LINE_ZONE_CENTER)) {
            return KEY2_AB_SLEW_UP_MM_S_PER_TICK;
        }
        return KEY2_SPEED_RAMP_UP_MM_S_PER_TICK;
    }
    if ((s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) &&
        (run_time_ms < STABLE_START_SYNC_DISABLE_MS)) {
        return KEY3_STABLE_START_RAMP_UP_MM_S_PER_TICK;
    }
    if ((s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
        ((s_run_ticks * (CONTROL_PERIOD_US / 1000U)) <
         KEY1_STARTUP_RAMP_COMPLETE_MS)) {
        return KEY3_SPEED_RAMP_UP_MM_S_PER_TICK;
    }
    return s_speed_profile->ramp_up_mm_s_per_tick;
}

static int32_t ramp_down_step(void)
{
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        if (!s_post_pass_active &&
            (s_mode == LINE_MODE_TRACK) &&
            (s_line_zone == LINE_ZONE_CENTER)) {
            return KEY2_AB_SLEW_DOWN_MM_S_PER_TICK;
        }
        return KEY2_SPEED_RAMP_DOWN_MM_S_PER_TICK;
    }
    if ((s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
        ((s_run_ticks * (CONTROL_PERIOD_US / 1000U)) <
         KEY1_STARTUP_RAMP_COMPLETE_MS)) {
        return KEY3_SPEED_RAMP_DOWN_MM_S_PER_TICK;
    }
    return s_speed_profile->ramp_down_mm_s_per_tick;
}

static int32_t slew_center_speed(int32_t target)
{
    int32_t delta = target - s_center_ramped_speed;
    int32_t up = s_post_pass_active ?
        POST_PASS_SLEW_UP_MM_S_PER_TICK : ramp_up_step();
    int32_t down = s_post_pass_active ?
        POST_PASS_SLEW_DOWN_MM_S_PER_TICK : ramp_down_step();

    if ((s_finish_speed_limit_mm_s > 0) &&
        (target > s_finish_speed_limit_mm_s)) {
        target = s_finish_speed_limit_mm_s;
        delta = target - s_center_ramped_speed;
    }
    if (delta > up) {
        delta = up;
    } else if (delta < -down) {
        delta = -down;
    }
    s_center_ramped_speed += delta;
    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        s_key1_slewed_center_speed_mm_s =
            s_center_ramped_speed;
    }
    return s_center_ramped_speed;
}

static int32_t slew_key1_bc_cd_speed(int32_t target)
{
    int32_t delta = target - s_center_ramped_speed;

    if (delta > KEY1_BC_SPEED_SLEW_UP_MM_S_PER_TICK) {
        delta = KEY1_BC_SPEED_SLEW_UP_MM_S_PER_TICK;
    } else if (delta < -KEY1_BC_SPEED_SLEW_DOWN_MM_S_PER_TICK) {
        delta = -KEY1_BC_SPEED_SLEW_DOWN_MM_S_PER_TICK;
    }
    s_center_ramped_speed += delta;
    s_key1_slewed_center_speed_mm_s =
        s_center_ramped_speed;
    return s_center_ramped_speed;
}

static int32_t slew_key1_cruise_speed(int32_t target)
{
    int32_t delta;
    int32_t down_step = KEY1_CRUISE_SLEW_DOWN_MM_S_PER_TICK;
    uint32_t run_time_ms =
        s_run_ticks * (CONTROL_PERIOD_US / 1000U);

    if (run_time_ms < KEY1_STARTUP_RAMP_COMPLETE_MS) {
        s_key1_slewed_center_speed_mm_s =
            slew_center_speed(target);
        return s_key1_slewed_center_speed_mm_s;
    }
    if ((s_finish_speed_limit_mm_s > 0) &&
        (target > s_finish_speed_limit_mm_s)) {
        target = s_finish_speed_limit_mm_s;
    }
    if ((s_finish_speed_limit_mm_s > 0) &&
        (s_finish_speed_limit_mm_s <=
         KEY1_MARKER_CRAWL_SPEED_MM_S)) {
        down_step =
            KEY1_MARKER_CRAWL_SLEW_DOWN_MM_S_PER_TICK;
    }
    delta = target - s_center_ramped_speed;
    delta = clamp_i32(
        delta, -down_step,
        KEY1_CRUISE_SLEW_UP_MM_S_PER_TICK);
    s_center_ramped_speed += delta;
    s_key1_slewed_center_speed_mm_s =
        s_center_ramped_speed;
    return s_center_ramped_speed;
}

static int32_t slew_key1_lost_speed(int32_t target)
{
    int32_t delta = target - s_center_ramped_speed;

    if (delta < -KEY1_SAFETY_SLEW_DOWN_MM_S_PER_TICK) {
        delta = -KEY1_SAFETY_SLEW_DOWN_MM_S_PER_TICK;
    } else if (delta > KEY1_CRUISE_SLEW_UP_MM_S_PER_TICK) {
        delta = KEY1_CRUISE_SLEW_UP_MM_S_PER_TICK;
    }
    s_center_ramped_speed += delta;
    s_key1_slewed_center_speed_mm_s =
        s_center_ramped_speed;
    return s_center_ramped_speed;
}

static int32_t key1_da_speed_request(int32_t normal_target)
{
    s_key1_da_min_speed_applied = false;
    if (s_key1_da_speed_state == DA_SPEED_EDGE_ACTIVE) {
        return KEY1_DA_SPEED_EDGE_MM_S;
    }
    if (s_key1_da_speed_state == DA_SPEED_EDGE_PENDING) {
        s_key1_da_min_speed_applied = true;
        return KEY1_DA_SPEED_MIN_MM_S;
    }
    if ((s_key1_da_speed_state == DA_SPEED_NORMAL) &&
        (abs_i32(s_control_position) >
         KEY1_DA_EDGE_FILTERED_EXIT_POS)) {
        s_key1_da_min_speed_applied = true;
        return KEY1_DA_SPEED_MIN_MM_S;
    }
    return normal_target;
}

static int32_t slew_key1_da_speed(int32_t request)
{
    int32_t delta = request - s_center_ramped_speed;

    if (delta > KEY1_CRUISE_SLEW_UP_MM_S_PER_TICK) {
        delta = KEY1_CRUISE_SLEW_UP_MM_S_PER_TICK;
    } else if (delta < -KEY1_CRUISE_SLEW_DOWN_MM_S_PER_TICK) {
        delta = -KEY1_CRUISE_SLEW_DOWN_MM_S_PER_TICK;
    }
    s_center_ramped_speed += delta;
    s_key1_da_speed_request_mm_s = request;

    if (s_key1_da_stutter_window_ticks == 0U) {
        s_key1_da_stutter_window_max_mm_s = s_center_ramped_speed;
        s_key1_da_stutter_detected = false;
    }
    if (s_center_ramped_speed > s_key1_da_stutter_window_max_mm_s) {
        s_key1_da_stutter_window_max_mm_s = s_center_ramped_speed;
    }
    s_key1_da_target_drop_mm_s =
        s_key1_da_stutter_window_max_mm_s - s_center_ramped_speed;
    if (s_key1_da_target_drop_mm_s >
        KEY1_DA_STUTTER_DROP_MM_S) {
        s_key1_da_stutter_detected = true;
    }
    if (s_key1_da_stutter_window_ticks < UINT16_MAX) {
        s_key1_da_stutter_window_ticks++;
    }
    if (s_key1_da_stutter_window_ticks >=
        KEY1_DA_STUTTER_WINDOW_TICKS) {
        s_key1_da_stutter_window_ticks = 0U;
    }
    if ((s_key1_da_speed_state == DA_SPEED_RECOVERING) &&
        (s_center_ramped_speed >=
         (request - KEY1_CRUISE_SLEW_UP_MM_S_PER_TICK))) {
        s_key1_da_speed_state = DA_SPEED_NORMAL;
    }
    s_key1_slewed_center_speed_mm_s =
        s_center_ramped_speed;
    return s_center_ramped_speed;
}

static int32_t slew_line_correction(int32_t target)
{
    int32_t delta = target - s_line_correction_speed;
    int32_t limit;

    if ((s_run_profile != RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
        (s_run_profile != RUN_PROFILE_KEY3_STABLE_FULL_LAP)) {
        s_line_correction_speed = target;
        return target;
    }
    if (key1_bc_control_active() || key1_da_q1_active()) {
        limit = KEY1_BC_CORR_SLEW_MM_S_PER_TICK;
    } else if (key1_da_stable_range(s_current_distance_mm)) {
        limit = KEY1_DA_CORR_SLEW_MM_S_PER_TICK;
    } else {
        limit = s_control_config->line_corr_slew_mm_s_per_tick;
    }
    delta = clamp_i32(delta, -limit, limit);
    s_line_correction_speed += delta;
    return s_line_correction_speed;
}

static int32_t move_toward_zero(int32_t value, int32_t step)
{
    if (value > step) {
        return value - step;
    }
    if (value < -step) {
        return value + step;
    }
    return 0;
}

static void reset_line_pd(int32_t raw_position, uint32_t frame_count)
{
    s_control_position = raw_position;
    s_previous_raw_position = raw_position;
    s_previous_error = raw_position;
    s_error_rate = 0;
    s_line_correction_speed = 0;
    s_last_control_frame_count = frame_count;
    s_pd_frame_pending = false;
}

static void update_oscillation_state(int32_t error)
{
    int8_t sign = 0;

    if ((uint32_t)(s_run_ticks - s_oscillation_window_start_tick) >=
        LINE_OSC_WINDOW_TICKS) {
        s_oscillation_window_start_tick = s_run_ticks;
        s_line_error_sign_change_count = 0U;
        s_line_oscillation_active = false;
        s_oscillation_last_sign = 0;
    }
    if (error > LINE_OSC_SIGN_DEADBAND) {
        sign = 1;
    } else if (error < -LINE_OSC_SIGN_DEADBAND) {
        sign = -1;
    }
    if ((sign != 0) && (s_oscillation_last_sign != 0) &&
        (sign != s_oscillation_last_sign)) {
        if (s_line_error_sign_change_count < UINT8_MAX) {
            s_line_error_sign_change_count++;
        }
    }
    if (sign != 0) {
        s_oscillation_last_sign = sign;
    }
    s_line_oscillation_active =
        s_line_error_sign_change_count >= LINE_OSC_SIGN_CHANGE_LIMIT;
}

static void update_key1_bc_oscillation(int32_t error)
{
    int8_t sign;

    if (!key1_bc_control_active() ||
        (abs_i32(error) < KEY1_BC_OSC_ERROR_MIN)) {
        return;
    }
    if ((uint32_t)(s_run_ticks -
        s_key1_bc_oscillation.window_start_tick) >=
        KEY1_BC_OSC_WINDOW_TICKS) {
        s_key1_bc_oscillation.window_start_tick = s_run_ticks;
        s_key1_bc_oscillation.large_sign_cross_count = 0U;
        s_key1_bc_oscillation.last_large_error_sign = 0;
    }
    sign = (error > 0) ? 1 : -1;
    if ((s_key1_bc_oscillation.last_large_error_sign != 0) &&
        (sign !=
         s_key1_bc_oscillation.last_large_error_sign)) {
        if (s_key1_bc_oscillation.large_sign_cross_count <
            UINT8_MAX) {
            s_key1_bc_oscillation.large_sign_cross_count++;
        }
    }
    s_key1_bc_oscillation.last_large_error_sign = sign;
    if (s_key1_bc_oscillation.large_sign_cross_count >=
        KEY1_BC_OSC_CROSS_LIMIT) {
        s_key1_bc_oscillation.active = true;
        s_key1_bc_oscillation.hold_ticks =
            KEY1_BC_OSC_HOLD_TICKS;
        s_key1_bc_oscillation.stable_ticks = 0U;
    }
}

static void service_key1_bc_oscillation(void)
{
    if (!key1_bc_control_active()) {
        s_key1_bc_oscillation.last_large_error_sign = 0;
        s_key1_bc_oscillation.large_sign_cross_count = 0U;
        s_key1_bc_oscillation.window_start_tick = s_run_ticks;
        s_key1_bc_oscillation.hold_ticks = 0U;
        s_key1_bc_oscillation.stable_ticks = 0U;
        s_key1_bc_oscillation.active = false;
        return;
    }
    if (s_key1_bc_oscillation.hold_ticks > 0U) {
        s_key1_bc_oscillation.hold_ticks--;
    }
    if ((s_line_zone != LINE_ZONE_LOST) &&
        (abs_i32(s_control_position) <
         KEY1_BC_OSC_ERROR_MIN)) {
        if (s_key1_bc_oscillation.stable_ticks < UINT16_MAX) {
            s_key1_bc_oscillation.stable_ticks++;
        }
    } else {
        s_key1_bc_oscillation.stable_ticks = 0U;
    }
    if (s_key1_bc_oscillation.active &&
        (s_key1_bc_oscillation.hold_ticks == 0U) &&
        (s_key1_bc_oscillation.stable_ticks >=
         KEY1_BC_OSC_STABLE_CONFIRM_TICKS)) {
        s_key1_bc_oscillation.active = false;
        s_key1_bc_oscillation.large_sign_cross_count = 0U;
        s_key1_bc_oscillation.last_large_error_sign = 0;
    }
}

static void refresh_line_input(const yahboom_ir8_sample_t *sample)
{
    if (!sample->new_frame ||
        (sample->frame_count == s_last_control_frame_count) ||
        !sample->raw_line_valid) {
        return;
    }
    s_last_control_frame_count = sample->frame_count;
    s_control_position = (int32_t)(
        ((int64_t)LINE_RAW_POSITION_NEW_WEIGHT * sample->raw_position +
         s_previous_raw_position) / LINE_RAW_POSITION_WEIGHT_DEN);
    s_previous_raw_position = sample->raw_position;
    s_error_rate = s_control_position - s_previous_error;
    s_previous_error = s_control_position;
    if (abs_i32(s_control_position) <= s_startup_previous_abs_error) {
        if (s_startup_error_improving_frames < UINT8_MAX) {
            s_startup_error_improving_frames++;
        }
    } else {
        s_startup_error_improving_frames = 0U;
    }
    s_startup_previous_abs_error = abs_i32(s_control_position);
    update_oscillation_state(s_control_position);
    update_key1_bc_oscillation(s_control_position);
    s_pd_frame_pending = true;
}

static void reset_key1_arc_q1_runtime(void)
{
    uint8_t index;

    s_key1_arc_edge_state = KEY1_ARC_EDGE_CLEAR;
    s_key1_arc_edge_enter_ticks = 0U;
    s_key1_arc_edge_severe_ticks = 0U;
    s_key1_arc_edge_exit_ticks = 0U;
    for (index = 0U;
         index < KEY1_ARC_LINE_UNION_SAMPLE_COUNT;
         ++index) {
        s_key1_arc_line_masks[index] = 0U;
        s_key1_arc_line_mask_ticks[index] = 0U;
    }
    s_key1_arc_line_mask_head = 0U;
    s_key1_arc_line_mask_count = 0U;
    s_key1_arc_last_frame_count = UINT32_MAX;
    s_key1_arc_line_union_mask = 0U;
    s_key1_arc_last_valid_tick = 0U;
    s_key1_arc_have_valid_line = false;
    s_key1_arc_line_grace_active = false;
    s_key1_arc_line_grace_start_tick = 0U;
    s_key1_arc_reacquire_ticks = 0U;
    s_key1_arc_grace_start_error = 0;
}

static void update_key1_arc_line_union(
    const yahboom_ir8_sample_t *sample)
{
    uint8_t index;
    uint8_t union_mask = 0U;

    if (sample->new_frame &&
        (sample->frame_count != s_key1_arc_last_frame_count)) {
        s_key1_arc_last_frame_count = sample->frame_count;
        s_key1_arc_line_masks[s_key1_arc_line_mask_head] =
            sample->raw_black_mask;
        s_key1_arc_line_mask_ticks[s_key1_arc_line_mask_head] =
            s_run_ticks;
        s_key1_arc_line_mask_head = (uint8_t)(
            (s_key1_arc_line_mask_head + 1U) %
            KEY1_ARC_LINE_UNION_SAMPLE_COUNT);
        if (s_key1_arc_line_mask_count <
            KEY1_ARC_LINE_UNION_SAMPLE_COUNT) {
            s_key1_arc_line_mask_count++;
        }
    }
    for (index = 0U; index < s_key1_arc_line_mask_count;
         ++index) {
        if ((uint32_t)(s_run_ticks -
            s_key1_arc_line_mask_ticks[index]) <=
            KEY1_ARC_LINE_UNION_WINDOW_TICKS) {
            union_mask |= s_key1_arc_line_masks[index];
        }
    }
    s_key1_arc_line_union_mask = union_mask;
}

static void update_key1_arc_edge_state(
    const yahboom_ir8_sample_t *sample)
{
    bool enter_candidate =
        (abs_i32(sample->raw_position) >=
         KEY1_ARC_EDGE_ENTER_POS) &&
        (sample->raw_active_count <=
         KEY1_ARC_EDGE_ENTER_BLACK_MAX);
    bool severe_candidate =
        sample->raw_active_count <=
        KEY1_ARC_EDGE_SEVERE_BLACK_MAX;
    bool exit_candidate =
        (abs_i32(s_control_position) <=
         KEY1_ARC_EDGE_EXIT_POS) &&
        (sample->raw_active_count >=
         KEY1_ARC_EDGE_EXIT_BLACK_MIN);

    if (!sample->communication_ok || !sample->raw_line_valid) {
        return;
    }
    if ((s_key1_arc_edge_state == KEY1_ARC_EDGE_CLEAR) ||
        (s_key1_arc_edge_state ==
         KEY1_ARC_EDGE_PENDING)) {
        s_key1_arc_edge_exit_ticks = 0U;
        if (enter_candidate) {
            if (s_key1_arc_edge_enter_ticks < UINT16_MAX) {
                s_key1_arc_edge_enter_ticks++;
            }
        } else {
            s_key1_arc_edge_enter_ticks = 0U;
        }
        if (severe_candidate) {
            if (s_key1_arc_edge_severe_ticks < UINT16_MAX) {
                s_key1_arc_edge_severe_ticks++;
            }
        } else {
            s_key1_arc_edge_severe_ticks = 0U;
        }
        if ((s_key1_arc_edge_enter_ticks >=
             KEY1_ARC_EDGE_ENTER_CONFIRM_TICKS) ||
            (s_key1_arc_edge_severe_ticks >=
             KEY1_ARC_EDGE_SEVERE_CONFIRM_TICKS)) {
            s_key1_arc_edge_state = KEY1_ARC_EDGE_ACTIVE;
            s_key1_arc_edge_exit_ticks = 0U;
        } else if (enter_candidate || severe_candidate) {
            s_key1_arc_edge_state = KEY1_ARC_EDGE_PENDING;
        } else {
            s_key1_arc_edge_state = KEY1_ARC_EDGE_CLEAR;
        }
        return;
    }
    if (exit_candidate) {
        if (s_key1_arc_edge_exit_ticks < UINT16_MAX) {
            s_key1_arc_edge_exit_ticks++;
        }
        s_key1_arc_edge_state =
            KEY1_ARC_EDGE_EXIT_PENDING;
        if (s_key1_arc_edge_exit_ticks >=
            KEY1_ARC_EDGE_EXIT_CONFIRM_TICKS) {
            s_key1_arc_edge_state = KEY1_ARC_EDGE_CLEAR;
            s_key1_arc_edge_enter_ticks = 0U;
            s_key1_arc_edge_severe_ticks = 0U;
            s_key1_arc_edge_exit_ticks = 0U;
        }
    } else {
        s_key1_arc_edge_exit_ticks = 0U;
        s_key1_arc_edge_state = KEY1_ARC_EDGE_ACTIVE;
    }
}

static void service_key1_arc_line_continuity(
    const yahboom_ir8_sample_t *sample)
{
    bool valid_line =
        sample->communication_ok &&
        sample->raw_line_valid &&
        (sample->raw_active_count >= 1U);

    if (!key1_arc_q1_active()) {
        reset_key1_arc_q1_runtime();
        return;
    }
    update_key1_arc_line_union(sample);
    if (!s_key1_arc_have_valid_line && valid_line) {
        s_key1_arc_have_valid_line = true;
        s_key1_arc_last_valid_tick = s_run_ticks;
    }
    if (sample->new_frame && valid_line) {
        s_key1_arc_last_valid_tick = s_run_ticks;
        s_key1_arc_have_valid_line = true;
    }
    if (valid_line) {
        if (s_key1_arc_line_grace_active) {
            if (s_key1_arc_reacquire_ticks < UINT16_MAX) {
                s_key1_arc_reacquire_ticks++;
            }
            if (s_key1_arc_reacquire_ticks >=
                KEY1_ARC_REACQUIRE_CONFIRM_TICKS) {
                s_key1_arc_line_grace_active = false;
                s_key1_arc_reacquire_ticks = 0U;
                reset_line_pd(sample->raw_position,
                              sample->frame_count);
            }
        }
        update_key1_arc_edge_state(sample);
        return;
    }
    s_key1_arc_reacquire_ticks = 0U;
    if (sample->communication_ok &&
        s_key1_arc_have_valid_line &&
        ((uint32_t)(s_run_ticks -
          s_key1_arc_last_valid_tick) <=
         KEY1_ARC_LINE_GRACE_TICKS)) {
        if (!s_key1_arc_line_grace_active) {
            s_key1_arc_line_grace_active = true;
            s_key1_arc_line_grace_start_tick = s_run_ticks;
            s_key1_arc_grace_start_error =
                s_last_valid_error;
        }
    } else {
        s_key1_arc_line_grace_active = false;
    }
}

static int32_t update_line_pd(const yahboom_ir8_sample_t *sample)
{
    int32_t proportional;
    int32_t derivative;
    int32_t correction;

    (void)sample;
    if (!s_pd_frame_pending) {
        return s_line_correction_speed;
    }
    s_pd_frame_pending = false;

    proportional =
        (s_control_position * s_control_config->line_kp_num) /
        s_control_config->line_kp_den;
    derivative =
        (s_error_rate * s_control_config->line_kd_num) /
        s_control_config->line_kd_den;
    if (key1_bc_control_active() || key1_da_q1_active()) {
        proportional =
            (proportional * KEY1_BC_LINE_KP_SCALE_PERCENT) /
            100L;
        derivative =
            (derivative * KEY1_BC_LINE_KD_SCALE_PERCENT) /
            100L;
        if (key1_bc_control_active() &&
            s_key1_bc_oscillation.active) {
            proportional =
                (proportional *
                 KEY1_BC_OSC_DAMP_P_PERCENT) / 100L;
        }
    } else if (s_line_oscillation_active) {
        proportional = (proportional * LINE_OSC_P_SCALE_NUM) /
                       LINE_OSC_P_SCALE_DEN;
        derivative = (derivative * LINE_OSC_D_SCALE_NUM) /
                     LINE_OSC_D_SCALE_DEN;
    }
    if (!key1_bc_control_active() &&
        !key1_da_q1_active() &&
        s_command_oscillation_active) {
        proportional = (proportional * COMMAND_OSC_P_SCALE_NUM) /
                       COMMAND_OSC_P_SCALE_DEN;
        derivative = (derivative * COMMAND_OSC_D_SCALE_NUM) /
                     COMMAND_OSC_D_SCALE_DEN;
    }
    correction = proportional + derivative;
    if (abs_i32(s_control_position) < center_deadband_for_profile()) {
        correction = move_toward_zero(
            s_line_correction_speed, LINE_CORR_CENTER_DECAY_MM_S);
    }
    if (key1_arc_q1_active()) {
        s_key1_arc_line_corr_raw_mm_s =
            correction * LINE_STEER_SIGN;
    }
    if (key1_bc_control_active()) {
        s_key1_bc_line_corr_raw_mm_s =
            correction * LINE_STEER_SIGN;
    }
    correction = clamp_i32(
        correction, -normal_correction_limit(), normal_correction_limit());
    (void)slew_line_correction(correction * LINE_STEER_SIGN);
    if (key1_arc_q1_active()) {
        s_key1_arc_line_corr_filtered_mm_s =
            s_line_correction_speed;
    }
    if (key1_bc_control_active()) {
        s_key1_bc_line_corr_filtered_mm_s =
            s_line_correction_speed;
    }
    if (s_control_position < 0) {
        s_last_line_sign = -1;
    } else if (s_control_position > 0) {
        s_last_line_sign = 1;
    }
    s_last_valid_error = s_control_position;
    return s_line_correction_speed;
}

static line_zone_t detect_key1_da_zone(
    const yahboom_ir8_sample_t *sample)
{
    bool raw_edge =
        (abs_i32(sample->raw_position) >= KEY1_DA_EDGE_RAW_POS) &&
        (sample->raw_active_count <=
         KEY1_DA_EDGE_ENTER_BLACK_MAX);
    bool severe_edge =
        sample->raw_active_count <=
        KEY1_DA_EDGE_SEVERE_BLACK_MAX;
    bool exit_candidate =
        (abs_i32(s_control_position) <=
         KEY1_DA_EDGE_FILTERED_EXIT_POS) &&
        (sample->raw_active_count >=
         KEY1_DA_EDGE_EXIT_BLACK_MIN);

    s_stable_edge_active = false;
    s_stable_edge_enter_ticks = 0U;
    s_stable_edge_exit_ticks = 0U;

    if ((s_key1_da_speed_state == DA_SPEED_NORMAL) ||
        (s_key1_da_speed_state == DA_SPEED_RECOVERING)) {
        s_key1_da_exit_ticks = 0U;
        if (raw_edge || severe_edge) {
            s_key1_da_speed_state = DA_SPEED_EDGE_PENDING;
            s_key1_da_enter_ticks = raw_edge ? 1U : 0U;
            s_key1_da_severe_ticks = severe_edge ? 1U : 0U;
        }
    } else if (s_key1_da_speed_state ==
               DA_SPEED_EDGE_PENDING) {
        if (raw_edge) {
            if (s_key1_da_enter_ticks < UINT16_MAX) {
                s_key1_da_enter_ticks++;
            }
        } else {
            s_key1_da_enter_ticks = 0U;
        }
        if (severe_edge) {
            if (s_key1_da_severe_ticks < UINT16_MAX) {
                s_key1_da_severe_ticks++;
            }
        } else {
            s_key1_da_severe_ticks = 0U;
        }
        if ((s_key1_da_enter_ticks >=
             KEY1_DA_EDGE_ENTER_CONFIRM_TICKS) ||
            (s_key1_da_severe_ticks >=
             KEY1_DA_EDGE_SEVERE_CONFIRM_TICKS)) {
            s_key1_da_speed_state = DA_SPEED_EDGE_ACTIVE;
            s_key1_da_active_ticks = 0U;
            s_key1_da_exit_ticks = 0U;
        } else if (!raw_edge && !severe_edge) {
            s_key1_da_speed_state = DA_SPEED_NORMAL;
        }
    } else {
        if (s_key1_da_active_ticks < UINT32_MAX) {
            s_key1_da_active_ticks++;
        }
        if (exit_candidate) {
            if (s_key1_da_exit_ticks < UINT16_MAX) {
                s_key1_da_exit_ticks++;
            }
        } else {
            s_key1_da_exit_ticks = 0U;
        }
        if (s_key1_da_exit_ticks >=
            KEY1_DA_EDGE_EXIT_CONFIRM_TICKS) {
            s_key1_da_speed_state = DA_SPEED_RECOVERING;
            s_key1_da_enter_ticks = 0U;
            s_key1_da_severe_ticks = 0U;
            s_key1_da_exit_ticks = 0U;
        }
    }

    if (s_key1_da_speed_state == DA_SPEED_EDGE_ACTIVE) {
        return LINE_ZONE_EDGE_WARNING;
    }
    return (abs_i32(s_control_position) <
            center_deadband_for_profile()) ?
        LINE_ZONE_CENTER : LINE_ZONE_NORMAL;
}

static line_zone_t detect_key1_arc_q1_zone(
    const yahboom_ir8_sample_t *sample)
{
    s_stable_edge_active = false;
    s_stable_edge_enter_ticks = 0U;
    s_stable_edge_exit_ticks = 0U;
    if (key1_da_q1_active()) {
        if (s_key1_arc_edge_state == KEY1_ARC_EDGE_PENDING) {
            s_key1_da_speed_state = DA_SPEED_EDGE_PENDING;
        } else if ((s_key1_arc_edge_state ==
                    KEY1_ARC_EDGE_ACTIVE) ||
                   (s_key1_arc_edge_state ==
                    KEY1_ARC_EDGE_EXIT_PENDING)) {
            s_key1_da_speed_state = DA_SPEED_EDGE_ACTIVE;
        } else {
            s_key1_da_speed_state = DA_SPEED_NORMAL;
        }
    }
    if (!sample->raw_line_valid) {
        return s_key1_arc_line_grace_active ?
            LINE_ZONE_NORMAL : LINE_ZONE_LOST;
    }
    if ((s_key1_arc_edge_state == KEY1_ARC_EDGE_ACTIVE) ||
        (s_key1_arc_edge_state ==
         KEY1_ARC_EDGE_EXIT_PENDING)) {
        return LINE_ZONE_EDGE_WARNING;
    }
    return (abs_i32(s_control_position) <
            center_deadband_for_profile()) ?
        LINE_ZONE_CENTER : LINE_ZONE_NORMAL;
}

static line_zone_t detect_line_zone(const yahboom_ir8_sample_t *sample,
                                    uint32_t distance_mm)
{
    int32_t position;
    bool enter_candidate;
    bool exit_candidate;

    if (!sample->communication_ok) {
        return LINE_ZONE_LOST;
    }
    if (key1_arc_q1_active()) {
        return detect_key1_arc_q1_zone(sample);
    }
    if (!sample->raw_line_valid) {
        return LINE_ZONE_LOST;
    }
    position = sample->raw_position;
    if (key1_da_stable_range(distance_mm)) {
        return detect_key1_da_zone(sample);
    }
    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        s_key1_da_speed_state = DA_SPEED_NORMAL;
        s_key1_da_enter_ticks = 0U;
        s_key1_da_severe_ticks = 0U;
        s_key1_da_exit_ticks = 0U;
        s_key1_da_active_ticks = 0U;
        s_key1_da_speed_request_mm_s = 0;
        s_key1_da_min_speed_applied = false;
        s_key1_da_stutter_window_ticks = 0U;
        s_key1_da_stutter_window_max_mm_s = 0;
        s_key1_da_stutter_detected = false;
        s_key1_da_target_drop_mm_s = 0;
    }
    if (s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) {
        if ((abs_i32(position) >= OTHER_PROFILE_EDGE_ENTER_POS) ||
            ((sample->raw_active_count <=
              OTHER_PROFILE_EDGE_ENTER_BLACK_COUNT) &&
             (abs_i32(position) >=
              OTHER_PROFILE_EDGE_BLACK_MIN_POS))) {
            return LINE_ZONE_EDGE_WARNING;
        }
        return (abs_i32(position) < center_deadband_for_profile()) ?
            LINE_ZONE_CENTER : LINE_ZONE_NORMAL;
    }

    /*
     * KEY1/KEY3 共用同一 EDGE 状态机；高速任务不再拥有专用阈值。
     * During command-oscillation damping, hold the current EDGE state.
     * Communication loss still bypasses the hold and enters LOST above.
     */
    if (s_command_oscillation_active) {
        return s_stable_edge_active ? LINE_ZONE_EDGE_WARNING :
            ((abs_i32(s_control_position) <
              center_deadband_for_profile()) ?
             LINE_ZONE_CENTER : LINE_ZONE_NORMAL);
    }
    enter_candidate =
        (abs_i32(position) >= s_control_config->edge_enter_pos) ||
        ((sample->raw_active_count <=
          s_control_config->edge_enter_black_count) &&
         (abs_i32(position) >= OTHER_PROFILE_EDGE_BLACK_MIN_POS));
    exit_candidate =
        (abs_i32(s_control_position) <=
         s_control_config->edge_exit_pos) &&
        (sample->raw_active_count >= 3U);

    if (!s_stable_edge_active) {
        s_stable_edge_exit_ticks = 0U;
        if (enter_candidate) {
            if (s_stable_edge_enter_ticks <
                s_control_config->edge_enter_confirm_ticks) {
                s_stable_edge_enter_ticks++;
            }
        } else {
            s_stable_edge_enter_ticks = 0U;
        }
        if (s_stable_edge_enter_ticks >=
            s_control_config->edge_enter_confirm_ticks) {
            s_stable_edge_active = true;
            s_stable_edge_enter_ticks = 0U;
        }
    } else {
        s_stable_edge_enter_ticks = 0U;
        if (exit_candidate) {
            if (s_stable_edge_exit_ticks <
                s_control_config->edge_exit_confirm_ticks) {
                s_stable_edge_exit_ticks++;
            }
        } else {
            s_stable_edge_exit_ticks = 0U;
        }
        if (s_stable_edge_exit_ticks >=
            s_control_config->edge_exit_confirm_ticks) {
            s_stable_edge_active = false;
            s_stable_edge_exit_ticks = 0U;
        }
    }
    if (s_stable_edge_active) {
        return LINE_ZONE_EDGE_WARNING;
    }
    return (abs_i32(s_control_position) <
            center_deadband_for_profile()) ?
        LINE_ZONE_CENTER : LINE_ZONE_NORMAL;
}

static int32_t schedule_boost(uint32_t distance_mm,
                              int32_t *progress_margin_permille,
                              bool *behind_schedule)
{
    uint32_t run_time_ms = s_run_ticks * (CONTROL_PERIOD_US / 1000U);
    int32_t expected;
    int32_t actual;
    int32_t error;
    int32_t boost = 0;

    *progress_margin_permille = 0;
    *behind_schedule = false;
    /* Do not chase the lap schedule while the ball-carrying launch ramp is
     * deliberately limiting acceleration. */
    if ((s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) &&
        (run_time_ms < STABLE_START_SYNC_DISABLE_MS)) {
        return 0;
    }
    if ((s_run_profile != RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
        (s_run_profile != RUN_PROFILE_KEY3_STABLE_FULL_LAP)) {
        return 0;
    }
    expected = (int32_t)(((uint64_t)run_time_ms * 1000ULL) /
                         target_time_ms());
    actual = (int32_t)(((uint64_t)distance_mm * 1000ULL) /
                       A_SEARCH_EXPECTED_MM);
    error = expected - actual;
    *progress_margin_permille = actual - expected;
    *behind_schedule = error > SCHEDULE_BEHIND_SMALL_PERMILLE;
    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        if (!s_key1_speed_headroom ||
            (s_mode != LINE_MODE_TRACK) ||
            (s_line_zone == LINE_ZONE_EDGE_WARNING) ||
            (s_key1_da_speed_state != DA_SPEED_NORMAL) ||
            (abs_i32(s_control_position) >
             LOAD_COMP_STABLE_ERROR_MAX) ||
            (distance_mm >= A_SEARCH_ENABLE_MM)) {
            return 0;
        }
        if (error > KEY1_PROGRESS_STAGE3_PERMILLE) {
            boost = KEY1_PROGRESS_BOOST_STAGE3_MM_S;
        } else if (error > KEY1_PROGRESS_STAGE2_PERMILLE) {
            boost = KEY1_PROGRESS_BOOST_STAGE2_MM_S;
        } else if (error > KEY1_PROGRESS_STAGE1_PERMILLE) {
            boost = KEY1_PROGRESS_BOOST_STAGE1_MM_S;
        }
    } else {
        if (error > SCHEDULE_BEHIND_LARGE_PERMILLE) {
            boost = SCHEDULE_BOOST_LARGE_MM_S;
        } else if (error > SCHEDULE_BEHIND_SMALL_PERMILLE) {
            boost = SCHEDULE_BOOST_SMALL_MM_S;
        }
        if (s_curve_blend_q10 != 0U) {
            boost /= 2;
        }
    }
    return boost;
}

static int32_t key1_startup_center_limit(int32_t fast_target,
                                         int32_t key3_target)
{
    uint32_t run_time_ms =
        s_run_ticks * (CONTROL_PERIOD_US / 1000U);

    if ((run_time_ms < KEY1_STARTUP_STABLE_MS) ||
        (abs_i32(s_control_position) >= 2500L)) {
        return (fast_target < key3_target) ?
            fast_target : key3_target;
    }
    if (run_time_ms < KEY1_STARTUP_RAMP_COMPLETE_MS) {
        uint32_t elapsed;

        if (s_startup_error_improving_frames < 3U) {
            return (fast_target < key3_target) ?
                fast_target : key3_target;
        }
        elapsed = run_time_ms - KEY1_STARTUP_STABLE_MS;
        return key3_target + (int32_t)(
            ((int64_t)(fast_target - key3_target) * elapsed) /
            (KEY1_STARTUP_RAMP_COMPLETE_MS -
             KEY1_STARTUP_STABLE_MS));
    }
    return fast_target;
}

static int32_t interpolate_speed_by_distance(
    uint32_t distance_mm, uint32_t start_mm, uint32_t end_mm,
    int32_t start_speed, int32_t end_speed)
{
    if (distance_mm <= start_mm) {
        return start_speed;
    }
    if (distance_mm >= end_mm) {
        return end_speed;
    }
    return start_speed + (int32_t)(
        ((int64_t)(end_speed - start_speed) *
         (distance_mm - start_mm)) /
        (int64_t)(end_mm - start_mm));
}

static int32_t key1_phase_center_speed(uint32_t distance_mm)
{
    (void)distance_mm;
    s_key1_phase_speed_blend_active = false;
    if ((s_phase == TRACK_PHASE_BC_ARC) &&
        (s_curve_blend_q10 < Q10_ONE)) {
        s_key1_phase_speed_blend_active = true;
        s_key1_speed_reduction_source =
            KEY1_SPEED_REDUCTION_PHASE_BLEND;
        return KEY1_SPEED_AB_MM_S +
            (int32_t)(((int64_t)(
                KEY1_BC_Q1_NORMAL_SPEED_MM_S -
                KEY1_SPEED_AB_MM_S) *
                s_curve_blend_q10) / Q10_ONE);
    }
    if ((s_phase == TRACK_PHASE_DA_ARC) &&
        (s_curve_blend_q10 < Q10_ONE)) {
        s_key1_phase_speed_blend_active = true;
        s_key1_speed_reduction_source =
            KEY1_SPEED_REDUCTION_PHASE_BLEND;
        return KEY1_SPEED_CD_MM_S +
            (int32_t)(((int64_t)(
                KEY1_DA_Q1_NORMAL_SPEED_MM_S -
                KEY1_SPEED_CD_MM_S) *
                s_curve_blend_q10) / Q10_ONE);
    }
    switch (s_phase) {
    case TRACK_PHASE_AB_STRAIGHT:
        return KEY1_SPEED_AB_MM_S;
    case TRACK_PHASE_BC_ARC:
        return (s_key1_arc_section ==
                KEY1_ARC_SECTION_BC_Q1) ?
            KEY1_BC_Q1_NORMAL_SPEED_MM_S :
            KEY1_SPEED_BC_MM_S;
    case TRACK_PHASE_CD_STRAIGHT:
        return KEY1_SPEED_CD_MM_S;
    case TRACK_PHASE_DA_ARC:
        return (s_key1_arc_section ==
                KEY1_ARC_SECTION_DA_Q1) ?
            KEY1_DA_Q1_NORMAL_SPEED_MM_S :
            KEY1_SPEED_DA_MM_S;
    case TRACK_PHASE_A_SEARCH:
    default:
        return KEY1_SPEED_A_SEARCH_MM_S;
    }
}

static void disable_load_compensation(void)
{
    s_load_confirm_ticks = 0U;
    s_load_comp_active = false;
    s_load_comp_deficit_permille = 0;
    s_load_comp_boost_mm_s = 0;
}

static int32_t update_load_compensation(int32_t target,
                                        uint32_t distance_mm)
{
    int32_t enter_threshold;
    int32_t exit_threshold;
    uint16_t confirm_ticks;
    int32_t maximum_boost;
    bool eligible;
    bool increase_blocked = false;
    int32_t measured = (s_measured_center_speed_mm_s > 0) ?
        s_measured_center_speed_mm_s : 0;

    eligible =
        ((s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) ||
         (s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP)) &&
        (distance_mm < A_SEARCH_ENABLE_MM) &&
        (s_mode == LINE_MODE_TRACK) &&
        ((s_line_zone == LINE_ZONE_CENTER) ||
         (s_line_zone == LINE_ZONE_NORMAL)) &&
        (abs_i32(s_control_position) <=
         LOAD_COMP_STABLE_ERROR_MAX) &&
        (s_finish_speed_limit_mm_s == 0);
    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        eligible = eligible &&
            (s_key1_da_speed_state == DA_SPEED_NORMAL) &&
            ((s_run_ticks * (CONTROL_PERIOD_US / 1000U)) >=
             KEY1_STARTUP_RAMP_COMPLETE_MS);
        enter_threshold = KEY1_LOAD_ENTER_DEFICIT_PERMILLE;
        exit_threshold = KEY1_LOAD_EXIT_DEFICIT_PERMILLE;
        confirm_ticks = KEY1_LOAD_CONFIRM_TICKS;
        maximum_boost = KEY1_LOAD_MAX_BOOST_MM_S;
    } else {
        eligible = eligible &&
            ((s_run_ticks * (CONTROL_PERIOD_US / 1000U)) >=
             STABLE_START_SYNC_DISABLE_MS);
        increase_blocked = s_key3_pwm_saturated;
        enter_threshold = KEY3_LOAD_ENTER_DEFICIT_PERMILLE;
        exit_threshold = KEY3_LOAD_EXIT_DEFICIT_PERMILLE;
        confirm_ticks = KEY3_LOAD_CONFIRM_TICKS;
        maximum_boost = KEY3_LOAD_MAX_BOOST_MM_S;
    }
    if (!eligible || (target <= 0)) {
        disable_load_compensation();
        return 0;
    }

    s_load_comp_deficit_permille = (int32_t)(
        ((int64_t)(target - measured) * 1000LL) / target);
    if (increase_blocked) {
        /*
         * A saturated drive cannot turn more speed demand into acceleration.
         * Stop integrating the KEY3 boost and let the normal one-unit decay
         * release it without introducing another command step.
         */
        s_load_confirm_ticks = 0U;
        s_load_comp_active = false;
    } else if (!s_load_comp_active) {
        if (s_load_comp_deficit_permille > enter_threshold) {
            if (s_load_confirm_ticks < UINT16_MAX) {
                s_load_confirm_ticks++;
            }
        } else {
            s_load_confirm_ticks = 0U;
        }
        if (s_load_confirm_ticks >= confirm_ticks) {
            s_load_comp_active = true;
            s_load_confirm_ticks = 0U;
        }
    } else if (s_load_comp_deficit_permille < exit_threshold) {
        s_load_comp_active = false;
        s_load_confirm_ticks = 0U;
    }

    if (s_load_comp_active) {
        if (s_load_comp_boost_mm_s < maximum_boost) {
            s_load_comp_boost_mm_s++;
        }
    } else if (s_load_comp_boost_mm_s > 0) {
        s_load_comp_boost_mm_s--;
    }
    return s_load_comp_boost_mm_s;
}

static int32_t normal_center_target(uint32_t distance_mm,
                                    int32_t *progress_margin_permille,
                                    int32_t *boost,
                                    bool *behind_schedule)
{
    int32_t target;
    int32_t load_boost;

    if ((distance_mm >= A_SEARCH_ENABLE_MM) &&
        !s_post_pass_active &&
        s_run_profile != RUN_PROFILE_KEY2_STABLE_AB) {
        disable_load_compensation();
        s_cruise_scale_permille = 1000U;
        *progress_margin_permille = 0;
        *boost = 0;
        *behind_schedule = false;
        target = a_search_speed(distance_mm);
        if (s_run_profile ==
            RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
            s_key1_speed_limit_reason =
                KEY1_SPEED_LIMIT_FINISH;
            s_key1_speed_reduction_source =
                KEY1_SPEED_REDUCTION_FINISH;
        }
        return target;
    }
    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        target = key1_phase_center_speed(distance_mm);
        s_key1_phase_base_speed_mm_s = target;
        if (key1_bc_control_active() &&
            ((abs_i32(s_control_position) >=
              KEY1_BC_OSC_ERROR_MIN) ||
             s_key1_bc_oscillation.active)) {
            target = (s_key1_arc_section ==
                      KEY1_ARC_SECTION_BC_Q1) ?
                KEY1_BC_Q1_LARGE_ERROR_SPEED_MM_S :
                KEY1_BC_LARGE_ERROR_SPEED_MM_S;
            s_key1_speed_limit_reason =
                KEY1_SPEED_LIMIT_LARGE_ERROR;
            s_key1_speed_reduction_source =
                KEY1_SPEED_REDUCTION_LARGE_ERROR;
        } else if (key1_da_q1_active() &&
                   (abs_i32(s_control_position) >=
                    KEY1_ARC_Q1_LARGE_ERROR_POS)) {
            target = KEY1_DA_Q1_LARGE_ERROR_SPEED_MM_S;
            s_key1_speed_limit_reason =
                KEY1_SPEED_LIMIT_LARGE_ERROR;
            s_key1_speed_reduction_source =
                KEY1_SPEED_REDUCTION_LARGE_ERROR;
        } else {
            s_key1_speed_limit_reason =
                KEY1_SPEED_LIMIT_NONE;
            if (!s_key1_phase_speed_blend_active) {
                s_key1_speed_reduction_source =
                    KEY1_SPEED_REDUCTION_NONE;
            }
        }
        s_cruise_scale_permille = 1000U;
    } else {
        target = straight_speed() - (int32_t)(
            ((int64_t)(straight_speed() - arc_speed()) *
             s_curve_blend_q10) / Q10_ONE);
        if (s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) {
            s_key3_base_center_speed_mm_s = target;
        }
        if ((s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) &&
            !s_post_pass_active) {
            target = (int32_t)(((int64_t)target *
                               KEY3_CRUISE_SCALE_PERMILLE) /
                              1000LL);
            s_cruise_scale_permille =
                KEY3_CRUISE_SCALE_PERMILLE;
        } else {
            s_cruise_scale_permille = 1000U;
        }
        if (s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) {
            s_key3_scaled_center_speed_mm_s = target;
        }
    }
    *boost = schedule_boost(
        distance_mm, progress_margin_permille, behind_schedule);
    target += *boost;
    if ((s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) &&
        !s_post_pass_active &&
        ((s_run_ticks * (CONTROL_PERIOD_US / 1000U)) >=
         STABLE_START_SYNC_DISABLE_MS) &&
        (abs_i32(s_control_position) > 500L)) {
        int32_t scaled_turn_limit = (int32_t)(
            ((int64_t)s_speed_profile->normal_turn_speed_mm_s *
             KEY3_CRUISE_SCALE_NUM) / KEY3_CRUISE_SCALE_DEN);

        if (target > scaled_turn_limit) {
            target = scaled_turn_limit;
        }
    }
    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        int32_t key3_target = KEY3_SPEED_STRAIGHT_MM_S -
            (int32_t)(((int64_t)(KEY3_SPEED_STRAIGHT_MM_S -
                                 KEY3_SPEED_ARC_MM_S) *
                       s_curve_blend_q10) / Q10_ONE);

        target = key1_startup_center_limit(target, key3_target);
    }
    load_boost = update_load_compensation(target, distance_mm);
    target += load_boost;
    if (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        int32_t limited =
            clamp_i32(target, 0, KEY1_WHEEL_TARGET_MAX_MM_S);

        if (limited != target) {
            s_key1_speed_limit_reason =
                KEY1_SPEED_LIMIT_TARGET;
        }
        s_key1_phase_request_speed_mm_s = limited;
        return limited;
    }
    return clamp_i32(target, 0, WHEEL_TARGET_MAX_MM_S);
}

static int32_t curve_feedforward(int32_t center_speed)
{
    int32_t full_curve_difference = (int32_t)(
        ((int64_t)center_speed * FOLLOWER_TRACK_WIDTH_MM) /
        (2LL * MAP_CURVE_RADIUS_MM));

    return (int32_t)(((int64_t)full_curve_difference *
                      s_curve_blend_q10) / Q10_ONE);
}

static int32_t active_curve_feedforward(int32_t center_speed,
                                        uint32_t distance_mm)
{
    int32_t feedforward = curve_feedforward(center_speed);

    if (key1_arc_q1_active()) {
        s_key1_arc_curve_ff_raw_mm_s = feedforward;
    }
    if (key1_bc_control_active()) {
        s_key1_bc_curve_ff_raw_mm_s = feedforward;
        return feedforward;
    }
    if ((s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
        (s_phase == TRACK_PHASE_CD_STRAIGHT)) {
        uint32_t travelled =
            (distance_mm >= s_key1_bc_exit_start_mm) ?
            (distance_mm - s_key1_bc_exit_start_mm) : 0U;

        if ((s_key1_bc_exit_curve_ff_start_mm_s != 0) &&
            (travelled < KEY1_BC_EXIT_BLEND_DISTANCE_MM)) {
            uint32_t remaining =
                KEY1_BC_EXIT_BLEND_DISTANCE_MM - travelled;

            return (int32_t)(
                ((int64_t)s_key1_bc_exit_curve_ff_start_mm_s *
                 remaining) /
                KEY1_BC_EXIT_BLEND_DISTANCE_MM);
        }
        return 0;
    }
    return feedforward;
}

static void apply_key1_arc_q1_total_steering(bool edge_warning)
{
    int32_t curve_sign;
    int32_t raw_total;
    int32_t signed_total;
    int32_t limited_signed;
    int32_t minimum;
    int32_t maximum;

    if (!key1_arc_q1_active() ||
        (s_curve_feedforward_speed == 0)) {
        return;
    }
    if (s_key1_arc_section == KEY1_ARC_SECTION_BC_Q1) {
        minimum = KEY1_BC_STEER_MIN_MM_S;
        maximum = edge_warning ?
            KEY1_BC_EDGE_STEER_MAX_MM_S :
            KEY1_BC_STEER_MAX_MM_S;
    } else {
        minimum = KEY1_ARC_Q1_STEER_MIN_MM_S;
        maximum = edge_warning ?
            KEY1_ARC_Q1_EDGE_STEER_MAX_MM_S :
            KEY1_ARC_Q1_STEER_MAX_MM_S;
    }
    curve_sign = (s_curve_feedforward_speed > 0) ? 1 : -1;
    raw_total =
        s_curve_feedforward_speed + s_line_correction_speed;
    signed_total = curve_sign * raw_total;
    limited_signed =
        clamp_i32(signed_total, minimum, maximum);
    s_key1_arc_total_steer_raw_mm_s = raw_total;
    s_key1_arc_total_steer_limited_mm_s =
        curve_sign * limited_signed;
    s_key1_arc_steer_direction_preserved =
        (curve_sign *
         s_key1_arc_total_steer_limited_mm_s) > 0;
    s_key1_arc_steer_min_active =
        signed_total < minimum;
    s_key1_arc_steer_max_active =
        signed_total > maximum;
    s_line_correction_speed =
        s_key1_arc_total_steer_limited_mm_s -
        s_curve_feedforward_speed;
    if (s_key1_arc_section == KEY1_ARC_SECTION_BC_Q1) {
        s_key1_bc_line_corr_raw_mm_s =
            s_key1_arc_line_corr_raw_mm_s;
        s_key1_bc_line_corr_filtered_mm_s =
            s_key1_arc_line_corr_filtered_mm_s;
        s_key1_bc_total_steer_raw_mm_s =
            s_key1_arc_total_steer_raw_mm_s;
        s_key1_bc_total_steer_limited_mm_s =
            s_key1_arc_total_steer_limited_mm_s;
        s_key1_bc_steer_min_active =
            s_key1_arc_steer_min_active;
        s_key1_bc_steer_max_active =
            s_key1_arc_steer_max_active;
    }
}

static void update_key1_arc_grace_correction(void)
{
    uint32_t age_ticks =
        s_run_ticks - s_key1_arc_last_valid_tick;
    uint32_t remaining_ticks =
        (age_ticks < KEY1_ARC_LINE_GRACE_TICKS) ?
        (KEY1_ARC_LINE_GRACE_TICKS - age_ticks) : 0U;
    int32_t decayed_error = (int32_t)(
        ((int64_t)s_key1_arc_grace_start_error *
         remaining_ticks) /
        KEY1_ARC_LINE_GRACE_TICKS);
    int32_t correction = (int32_t)(
        ((int64_t)decayed_error *
         s_control_config->line_kp_num) /
        s_control_config->line_kp_den);

    correction = clamp_i32(
        correction * LINE_STEER_SIGN,
        -KEY1_ARC_GRACE_CORR_LIMIT_MM_S,
        KEY1_ARC_GRACE_CORR_LIMIT_MM_S);
    s_key1_arc_line_corr_raw_mm_s = correction;
    (void)slew_line_correction(correction);
    s_key1_arc_line_corr_filtered_mm_s =
        s_line_correction_speed;
}

static void apply_key1_bc_total_steering(bool edge_warning)
{
    int32_t curve_sign;
    int32_t raw_total;
    int32_t signed_total;
    int32_t limited_signed;
    int32_t maximum = edge_warning ?
        KEY1_BC_EDGE_STEER_MAX_MM_S :
        KEY1_BC_STEER_MAX_MM_S;

    if (!key1_bc_control_active() ||
        (s_curve_feedforward_speed == 0)) {
        return;
    }
    curve_sign = (s_curve_feedforward_speed > 0) ? 1 : -1;
    raw_total =
        s_curve_feedforward_speed + s_line_correction_speed;
    signed_total = curve_sign * raw_total;
    limited_signed = clamp_i32(
        signed_total, KEY1_BC_STEER_MIN_MM_S, maximum);
    s_key1_bc_total_steer_raw_mm_s = raw_total;
    s_key1_bc_total_steer_limited_mm_s =
        curve_sign * limited_signed;
    s_key1_bc_steer_min_active =
        signed_total < KEY1_BC_STEER_MIN_MM_S;
    s_key1_bc_steer_max_active =
        signed_total > maximum;
    s_line_correction_speed =
        s_key1_bc_total_steer_limited_mm_s -
        s_curve_feedforward_speed;
}

static bool key1_cd_reacquire_needed(
    const yahboom_ir8_sample_t *sample)
{
    return !sample->communication_ok ||
           !sample->raw_line_valid ||
           (abs_i32(s_control_position) >=
            KEY1_CD_REACQUIRE_ENTER_POS) ||
           (sample->raw_active_count <=
            KEY1_CD_REACQUIRE_ENTER_BLACK_MAX);
}

static void service_key1_bc_cd_transition(
    const yahboom_ir8_sample_t *sample,
    uint32_t distance_mm)
{
    if (s_run_profile != RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        return;
    }
    if (s_phase == TRACK_PHASE_BC_ARC) {
        s_key1_bc_cd_state = KEY1_BC_TRACK;
        s_key1_cd_reacquire_timed_out = false;
        return;
    }
    if (s_phase != TRACK_PHASE_CD_STRAIGHT) {
        if (s_phase != TRACK_PHASE_AB_STRAIGHT) {
            s_key1_bc_cd_state = KEY1_CD_CENTERED;
        }
        return;
    }

    if (((s_key1_bc_cd_state == KEY1_BC_EXIT_BLEND) ||
         (s_key1_bc_cd_state == KEY1_CD_CENTERED)) &&
        !s_key1_cd_reacquire_timed_out &&
        key1_cd_reacquire_needed(sample)) {
        s_key1_bc_cd_state = KEY1_CD_REACQUIRE;
        s_key1_cd_reacquire_start_tick = s_run_ticks;
        s_key1_cd_center_confirm_ticks = 0U;
    }
    if (s_key1_bc_cd_state == KEY1_CD_REACQUIRE) {
        bool centered =
            sample->communication_ok &&
            sample->raw_line_valid &&
            (abs_i32(s_control_position) <=
             KEY1_CD_CENTER_EXIT_POS) &&
            (sample->raw_active_count >=
             KEY1_CD_CENTER_EXIT_BLACK_MIN);
        uint32_t elapsed_ticks =
            s_run_ticks - s_key1_cd_reacquire_start_tick;

        if (centered) {
            if (s_key1_cd_center_confirm_ticks < UINT16_MAX) {
                s_key1_cd_center_confirm_ticks++;
            }
        } else {
            s_key1_cd_center_confirm_ticks = 0U;
        }
        if (s_key1_cd_center_confirm_ticks >=
            KEY1_CD_CENTER_CONFIRM_TICKS) {
            s_key1_bc_cd_state = KEY1_CD_CENTERED;
            s_key1_cd_center_confirm_ticks = 0U;
        } else if (elapsed_ticks >=
                   KEY1_CD_REACQUIRE_TIMEOUT_TICKS) {
            s_key1_bc_cd_state = KEY1_CD_CENTERED;
            s_key1_cd_center_confirm_ticks = 0U;
            s_key1_cd_reacquire_timed_out = true;
        }
    } else if ((distance_mm >= s_key1_bc_exit_start_mm) &&
               ((distance_mm - s_key1_bc_exit_start_mm) >=
                KEY1_BC_EXIT_BLEND_DISTANCE_MM)) {
        s_key1_bc_cd_state = KEY1_CD_CENTERED;
    }
}

static uint32_t active_lost_timeout_ms(bool finish_reacquire)
{
    if (finish_reacquire) {
        return KEY3_FINISH_LOST_TIMEOUT_MS;
    }
    if ((s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) ||
        (s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP)) {
        return s_control_config->lost_timeout_ms;
    }
    return LINE_LOST_TIMEOUT_MS;
}

static uint32_t active_lost_distance_limit(bool finish_reacquire)
{
    if (finish_reacquire) {
        return KEY3_FINISH_LOST_MAX_MM;
    }
    if ((s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) ||
        (s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP)) {
        return s_control_config->lost_distance_limit_mm;
    }
    return UINT32_MAX;
}

static void increment_event_counter(uint8_t *counter)
{
    if (*counter < UINT8_MAX) {
        (*counter)++;
    }
}

static void age_command_oscillation(void)
{
    if ((uint32_t)(s_run_ticks - s_command_window_start_tick) >=
        COMMAND_OSC_WINDOW_TICKS) {
        s_command_window_start_tick = s_run_ticks;
        s_edge_mode_toggle_count = 0U;
        s_center_delta_event_count = 0U;
        s_line_corr_delta_event_count = 0U;
        s_wheel_diff_delta_event_count = 0U;
        s_command_event_latched = false;
    }
    if (s_command_oscillation_hold_ticks > 0U) {
        s_command_oscillation_hold_ticks--;
    }
    s_command_oscillation_active =
        s_command_oscillation_hold_ticks > 0U;
    if (!s_command_oscillation_active) {
        s_command_oscillation_reason = COMMAND_OSC_REASON_NONE;
    }
}

static void update_command_oscillation(int32_t center_target)
{
    int32_t wheel_difference =
        2L * (s_curve_feedforward_speed + s_line_correction_speed);
    bool previous_edge;
    bool current_edge;
    command_oscillation_reason_t detected_reason =
        COMMAND_OSC_REASON_NONE;

    if (((s_run_profile != RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
         (s_run_profile != RUN_PROFILE_KEY3_STABLE_FULL_LAP)) ||
        !s_running) {
        s_center_target_delta = 0;
        s_line_correction_delta = 0;
        s_wheel_target_diff_delta = 0;
        return;
    }
    if (!s_command_history_valid) {
        s_previous_command_zone = s_line_zone;
        s_previous_command_center = center_target;
        s_previous_command_correction = s_line_correction_speed;
        s_previous_command_wheel_diff = wheel_difference;
        s_command_history_valid = true;
        return;
    }

    previous_edge =
        s_previous_command_zone == LINE_ZONE_EDGE_WARNING;
    current_edge = s_line_zone == LINE_ZONE_EDGE_WARNING;
    s_center_target_delta =
        center_target - s_previous_command_center;
    s_line_correction_delta =
        s_line_correction_speed - s_previous_command_correction;
    s_wheel_target_diff_delta =
        wheel_difference - s_previous_command_wheel_diff;

    if ((s_previous_command_zone != LINE_ZONE_LOST) &&
        (s_line_zone != LINE_ZONE_LOST) &&
        (previous_edge != current_edge)) {
        increment_event_counter(&s_edge_mode_toggle_count);
    }
    if (abs_i32(s_center_target_delta) >
        COMMAND_OSC_CENTER_DELTA_MM_S) {
        increment_event_counter(&s_center_delta_event_count);
    }
    if (abs_i32(s_line_correction_delta) >
        COMMAND_OSC_LINE_CORR_DELTA_MM_S) {
        increment_event_counter(&s_line_corr_delta_event_count);
    }
    if (abs_i32(s_wheel_target_diff_delta) >
        COMMAND_OSC_WHEEL_DIFF_DELTA_MM_S) {
        increment_event_counter(&s_wheel_diff_delta_event_count);
    }

    if (s_edge_mode_toggle_count >= COMMAND_OSC_EVENT_LIMIT) {
        detected_reason = COMMAND_OSC_REASON_EDGE_TOGGLE;
    } else if (s_center_delta_event_count >=
               COMMAND_OSC_EVENT_LIMIT) {
        detected_reason = COMMAND_OSC_REASON_CENTER_TARGET;
    } else if (s_line_corr_delta_event_count >=
               COMMAND_OSC_EVENT_LIMIT) {
        detected_reason = COMMAND_OSC_REASON_LINE_CORRECTION;
    } else if (s_wheel_diff_delta_event_count >=
               COMMAND_OSC_EVENT_LIMIT) {
        detected_reason = COMMAND_OSC_REASON_WHEEL_TARGET_DIFF;
    }
    if ((detected_reason != COMMAND_OSC_REASON_NONE) &&
        !s_command_event_latched) {
        s_command_oscillation_reason = detected_reason;
        s_command_oscillation_hold_ticks =
            COMMAND_OSC_HOLD_TICKS;
        s_command_oscillation_active = true;
        s_command_event_latched = true;
    }

    s_previous_command_zone = s_line_zone;
    s_previous_command_center = center_target;
    s_previous_command_correction = s_line_correction_speed;
    s_previous_command_wheel_diff = wheel_difference;
}

static void fill_command(line_command_t *command,
                         int32_t center_target,
                         int32_t progress_margin_permille,
                         int32_t schedule_boost_mm_s,
                         bool behind_schedule,
                         uint32_t distance_mm,
                         bool finished,
                         bool safety_stop)
{
    int32_t combined_turn = s_curve_feedforward_speed +
                            s_line_correction_speed;

    update_command_oscillation(center_target);
    command->mode = s_mode;
    command->segment = s_phase;
    command->phase = s_phase;
    command->linear_mm_s = center_target;
    command->angular_mrad_s = (int32_t)(
        -((int64_t)combined_turn * 2000LL) / FOLLOWER_TRACK_WIDTH_MM);
    command->map_feedforward_mrad_s = (int32_t)(
        -((int64_t)s_curve_feedforward_speed * 2000LL) /
        FOLLOWER_TRACK_WIDTH_MM);
    command->line_correction_mrad_s = (int32_t)(
        -((int64_t)s_line_correction_speed * 2000LL) /
        FOLLOWER_TRACK_WIDTH_MM);
    command->center_target_mm_s = center_target;
    command->curve_feedforward_mm_s = s_curve_feedforward_speed;
    command->line_correction_speed_mm_s = s_line_correction_speed;
    command->control_position = s_control_position;
    command->filtered_error = s_control_position;
    command->derivative = s_error_rate;
    command->integral = 0;
    command->lap_distance_mm = distance_mm;
    command->run_time_ms = s_run_ticks * (CONTROL_PERIOD_US / 1000U);
    command->curve_blend_q10 = s_curve_blend_q10;
    command->lost_ticks = s_lost_ticks;
    command->zone = s_line_zone;
    command->edge_warning = s_line_zone == LINE_ZONE_EDGE_WARNING;
    command->last_valid_error = s_last_valid_error;
    command->lost_recovery_direction = s_last_line_sign;
    command->lost_recovery_distance_mm = s_lost_recovery_distance_mm;
    command->lost_timeout_limit_ms = active_lost_timeout_ms(
        ((s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) ||
         (s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP)) &&
        (distance_mm >= A_SEARCH_ENABLE_MM));
    command->line_oscillation_active = s_line_oscillation_active;
    command->line_error_sign_change_count =
        s_line_error_sign_change_count;
    command->edge_mode_toggle_count =
        s_edge_mode_toggle_count;
    command->command_oscillation_active =
        s_command_oscillation_active;
    command->command_oscillation_reason =
        s_command_oscillation_reason;
    command->center_target_delta_mm_s =
        s_center_target_delta;
    command->line_correction_delta_mm_s =
        s_line_correction_delta;
    command->wheel_target_diff_delta_mm_s =
        s_wheel_target_diff_delta;
    command->min_inner_speed_active =
        (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
        (s_mode == LINE_MODE_TRACK) &&
        (distance_mm < KEY1_FINAL_APPROACH_START_MM);
    command->individual_inner_limit =
        command->min_inner_speed_active &&
        ((s_phase == TRACK_PHASE_AB_STRAIGHT) ||
         (s_phase == TRACK_PHASE_BC_ARC) ||
         (s_phase == TRACK_PHASE_CD_STRAIGHT) ||
         ((s_phase == TRACK_PHASE_DA_ARC) &&
          key1_arc_q1_active()));
    if (!command->min_inner_speed_active) {
        command->min_inner_speed_mm_s = 0;
    } else if (s_key1_arc_line_grace_active &&
               key1_arc_q1_active()) {
        command->min_inner_speed_mm_s =
            KEY1_ARC_GRACE_MIN_INNER_MM_S;
    } else if (key1_arc_q1_active() &&
               (s_line_zone == LINE_ZONE_EDGE_WARNING)) {
        command->min_inner_speed_mm_s =
            KEY1_EDGE_MIN_INNER_SPEED_MM_S;
    } else if (key1_da_q1_active()) {
        command->min_inner_speed_mm_s =
            KEY1_BC_MIN_INNER_SPEED_MM_S;
    } else if ((s_phase == TRACK_PHASE_CD_STRAIGHT) &&
               key1_cd_transition_active()) {
        command->min_inner_speed_mm_s =
            KEY1_CD_REACQUIRE_MIN_INNER_MM_S;
    } else if (((s_phase == TRACK_PHASE_BC_ARC) &&
                (s_line_zone == LINE_ZONE_EDGE_WARNING)) ||
               ((s_phase == TRACK_PHASE_CD_STRAIGHT) &&
                (s_line_zone == LINE_ZONE_EDGE_WARNING))) {
        command->min_inner_speed_mm_s =
            KEY1_EDGE_MIN_INNER_SPEED_MM_S;
    } else if (s_phase == TRACK_PHASE_BC_ARC) {
        command->min_inner_speed_mm_s =
            KEY1_BC_MIN_INNER_SPEED_MM_S;
    } else if ((s_phase == TRACK_PHASE_AB_STRAIGHT) ||
               (s_phase == TRACK_PHASE_CD_STRAIGHT)) {
        command->min_inner_speed_mm_s =
            KEY1_NORMAL_MIN_INNER_SPEED_MM_S;
    } else {
        /* DA and A-search remain on their previously validated limiter. */
        command->min_inner_speed_mm_s =
            s_speed_profile->min_track_inner_speed_mm_s;
    }
    command->key1_bc_control_active =
        key1_bc_control_active();
    command->key1_bc_curve_ff_raw_mm_s =
        s_key1_bc_curve_ff_raw_mm_s;
    command->key1_bc_line_corr_raw_mm_s =
        s_key1_bc_line_corr_raw_mm_s;
    command->key1_bc_line_corr_filtered_mm_s =
        s_key1_bc_line_corr_filtered_mm_s;
    command->key1_bc_total_steer_raw_mm_s =
        s_key1_bc_total_steer_raw_mm_s;
    command->key1_bc_total_steer_limited_mm_s =
        s_key1_bc_total_steer_limited_mm_s;
    command->key1_bc_steer_min_active =
        s_key1_bc_steer_min_active;
    command->key1_bc_steer_max_active =
        s_key1_bc_steer_max_active;
    command->key1_bc_oscillation_active =
        s_key1_bc_oscillation.active;
    command->key1_bc_osc_sign_cross_count =
        s_key1_bc_oscillation.large_sign_cross_count;
    command->key1_bc_osc_hold_remaining_ms =
        (uint32_t)s_key1_bc_oscillation.hold_ticks *
        (CONTROL_PERIOD_US / 1000U);
    command->key1_bc_cd_state = s_key1_bc_cd_state;
    if ((s_phase == TRACK_PHASE_CD_STRAIGHT) &&
        (distance_mm >= s_key1_bc_exit_start_mm) &&
        ((distance_mm - s_key1_bc_exit_start_mm) <
         KEY1_BC_EXIT_BLEND_DISTANCE_MM)) {
        command->key1_bc_exit_blend_remaining_mm =
            KEY1_BC_EXIT_BLEND_DISTANCE_MM -
            (distance_mm - s_key1_bc_exit_start_mm);
    } else {
        command->key1_bc_exit_blend_remaining_mm = 0U;
    }
    command->key1_cd_reacquire_active =
        s_key1_bc_cd_state == KEY1_CD_REACQUIRE;
    command->key1_cd_reacquire_ms =
        command->key1_cd_reacquire_active ?
        ((s_run_ticks - s_key1_cd_reacquire_start_tick) *
         (CONTROL_PERIOD_US / 1000U)) : 0U;
    command->key1_cd_center_confirm_ms =
        (uint32_t)s_key1_cd_center_confirm_ticks *
        (CONTROL_PERIOD_US / 1000U);
    command->key1_arc_section = s_key1_arc_section;
    command->key1_arc_progress_permille =
        s_key1_arc_progress_permille;
    command->key1_arc_q1_active = key1_arc_q1_active();
    command->key1_arc_curve_ff_raw_mm_s =
        s_key1_arc_curve_ff_raw_mm_s;
    command->key1_arc_line_corr_raw_mm_s =
        s_key1_arc_line_corr_raw_mm_s;
    command->key1_arc_line_corr_filtered_mm_s =
        s_key1_arc_line_corr_filtered_mm_s;
    command->key1_arc_total_steer_raw_mm_s =
        s_key1_arc_total_steer_raw_mm_s;
    command->key1_arc_total_steer_limited_mm_s =
        s_key1_arc_total_steer_limited_mm_s;
    command->key1_arc_steer_direction_preserved =
        s_key1_arc_steer_direction_preserved;
    command->key1_arc_steer_min_active =
        s_key1_arc_steer_min_active;
    command->key1_arc_steer_max_active =
        s_key1_arc_steer_max_active;
    command->key1_arc_edge_state =
        s_key1_arc_edge_state;
    command->key1_arc_edge_enter_ms = (uint32_t)(
        (s_key1_arc_edge_enter_ticks >
         s_key1_arc_edge_severe_ticks) ?
        s_key1_arc_edge_enter_ticks :
        s_key1_arc_edge_severe_ticks) *
        (CONTROL_PERIOD_US / 1000U);
    command->key1_arc_edge_exit_ms =
        (uint32_t)s_key1_arc_edge_exit_ticks *
        (CONTROL_PERIOD_US / 1000U);
    command->key1_arc_line_union_mask =
        s_key1_arc_line_union_mask;
    command->key1_arc_last_valid_age_ms =
        s_key1_arc_have_valid_line ?
        ((s_run_ticks - s_key1_arc_last_valid_tick) *
         (CONTROL_PERIOD_US / 1000U)) : 0U;
    command->key1_arc_line_grace_active =
        s_key1_arc_line_grace_active;
    command->key1_arc_line_grace_ms =
        s_key1_arc_line_grace_active ?
        ((s_run_ticks - s_key1_arc_line_grace_start_tick) *
         (CONTROL_PERIOD_US / 1000U)) : 0U;
    command->key1_phase_base_speed_mm_s =
        s_key1_phase_base_speed_mm_s;
    command->key1_phase_request_speed_mm_s =
        s_key1_phase_request_speed_mm_s;
    command->key1_slewed_center_speed_mm_s =
        s_key1_slewed_center_speed_mm_s;
    command->key1_phase_speed_blend_active =
        s_key1_phase_speed_blend_active;
    command->key1_speed_limit_reason =
        s_key1_speed_limit_reason;
    command->key1_wheel_target_max_mm_s =
        ((s_run_profile ==
          RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
         (s_mode == LINE_MODE_TRACK) &&
         !s_key1_arc_line_grace_active &&
         (s_line_zone != LINE_ZONE_EDGE_WARNING) &&
         (distance_mm < KEY1_FAST_A_SEARCH_END_MM) &&
         (s_finish_speed_limit_mm_s == 0)) ?
        KEY1_WHEEL_TARGET_MAX_MM_S :
        WHEEL_TARGET_MAX_MM_S;
    command->key1_fast_a_search_active =
        s_key1_fast_a_search_active;
    command->key1_finish_decel_stage =
        s_key1_finish_decel_stage;
    command->key1_finish_entry_target_speed_mm_s =
        s_key1_finish_entry_target_speed_mm_s;
    command->key1_finish_entry_actual_speed_mm_s =
        s_key1_finish_entry_actual_speed_mm_s;
    command->key1_finish_entry_speed_ok =
        s_key1_finish_entry_speed_ok;
    command->key1_finish_speed_governor_active =
        s_key1_finish_speed_governor_active;
    command->key1_geometry_b_mm = s_key1_geometry.b_mm;
    command->key1_geometry_c_mm = s_key1_geometry.c_mm;
    command->key1_geometry_d_mm = s_key1_geometry.d_mm;
    command->key1_geometry_a_mm =
        s_key1_geometry.a_finish_mm;
    command->key1_phase_gate_state =
        s_key1_phase_gate_state;
    command->key1_phase_armed =
        (s_key1_phase_gate_state == KEY1_PHASE_ARMED) ||
        (s_key1_phase_gate_state == KEY1_PHASE_CONFIRMING);
    command->key1_phase_confirming =
        (s_key1_phase_gate_state == KEY1_PHASE_CONFIRMING) ||
        (s_key1_phase_gate_state ==
         KEY1_PHASE_EXIT_CONFIRMING);
    command->key1_phase_confirm_ms =
        (uint32_t)((s_key1_phase_gate_state ==
                    KEY1_PHASE_EXIT_CONFIRMING) ?
                   s_key1_phase_exit_confirm_ticks :
                   s_key1_phase_confirm_ticks) *
        (CONTROL_PERIOD_US / 1000U);
    command->key1_phase_force_active =
        s_key1_phase_force_active;
    command->key1_phase_entry_offset_mm =
        s_key1_phase_entry_offset_mm;
    command->key1_bc_progress_cal_permille =
        s_key1_bc_progress_cal_permille;
    command->key1_da_progress_cal_permille =
        s_key1_da_progress_cal_permille;
    command->key1_track_geometry_phase = s_phase;
    command->key1_finish_detection_phase =
        distance_mm >= A_SEARCH_ENABLE_MM;
    command->key1_speed_reduction_source =
        s_key1_speed_reduction_source;
    command->key1_phase_entry_blend_remaining_mm =
        s_key1_phase_entry_blend_remaining_mm;
    command->finish_speed_limited =
        s_finish_speed_limit_mm_s > 0;
    command->a_search_active =
        (distance_mm >= A_SEARCH_ENABLE_MM) &&
        !s_post_pass_active;
    command->schedule_progress_permille = progress_margin_permille;
    command->schedule_speed_boost_mm_s = schedule_boost_mm_s;
    command->schedule_boost_allowed =
        (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) ?
        (s_key1_speed_headroom &&
         (s_key1_da_speed_state == DA_SPEED_NORMAL) &&
         (abs_i32(s_control_position) <=
          LOAD_COMP_STABLE_ERROR_MAX) &&
         (distance_mm < A_SEARCH_ENABLE_MM)) : true;
    command->behind_schedule = behind_schedule;
    command->key1_da_speed_state = s_key1_da_speed_state;
    command->key1_da_pending_ms = (uint32_t)(
        (s_key1_da_enter_ticks > s_key1_da_severe_ticks) ?
        s_key1_da_enter_ticks : s_key1_da_severe_ticks) *
        (CONTROL_PERIOD_US / 1000U);
    command->key1_da_active_ms =
        s_key1_da_active_ticks * (CONTROL_PERIOD_US / 1000U);
    command->key1_da_speed_request_mm_s =
        s_key1_da_speed_request_mm_s;
    command->key1_da_speed_slewed_mm_s =
        key1_da_stable_range(distance_mm) ?
        s_center_ramped_speed : 0;
    command->key1_da_min_speed_applied =
        s_key1_da_min_speed_applied;
    command->key1_da_stutter_detected =
        s_key1_da_stutter_detected;
    command->key1_da_target_drop_mm_s =
        s_key1_da_target_drop_mm_s;
    command->key1_a_search_detect_only =
        (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
        (distance_mm >= A_SEARCH_ENABLE_MM) &&
        (distance_mm < KEY1_A_SEARCH_DETECT_ONLY_END_MM);
    command->key1_final_decel_active =
        (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
        (distance_mm >= KEY1_A_SEARCH_DETECT_ONLY_END_MM);
    command->load_comp_active = s_load_comp_active;
    command->load_comp_deficit_permille =
        s_load_comp_deficit_permille;
    command->load_comp_boost_mm_s =
        s_load_comp_boost_mm_s;
    command->cruise_scale_permille =
        s_cruise_scale_permille;
    command->key3_base_center_speed_mm_s =
        s_key3_base_center_speed_mm_s;
    command->key3_scaled_center_speed_mm_s =
        s_key3_scaled_center_speed_mm_s;
    command->effective_pwm_max_ticks =
        (s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) ?
        KEY1_PWM_MAX_TICKS :
        ((s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) ?
         KEY3_PWM_MAX_TICKS :
         ((s_run_profile == RUN_PROFILE_KEY2_STABLE_AB) ?
          KEY2_PWM_MAX_TICKS : MOTOR_RUN_PWM_LIMIT_TICKS));
    command->target_lap_ms = target_time_ms();
    command->score_deadline_ms = score_deadline_ms();
    command->safety_timeout_ms = safety_timeout_ms();
    command->score_overtime =
        command->run_time_ms >= command->score_deadline_ms;
    command->finished = finished;
    command->safety_stop = safety_stop;
}

static void reset_all_state(void)
{
    s_mode = LINE_MODE_STOP;
    s_phase = TRACK_PHASE_AB_STRAIGHT;
    s_control_position = 0;
    s_previous_raw_position = 0;
    s_previous_error = 0;
    s_error_rate = 0;
    s_line_correction_speed = 0;
    s_curve_feedforward_speed = 0;
    s_center_ramped_speed = 0;
    s_last_valid_error = 0;
    s_last_line_sign = 1;
    s_last_control_frame_count = UINT32_MAX;
    s_pd_frame_pending = false;
    s_run_ticks = 0U;
    s_curve_blend_q10 = 0U;
    s_lost_ticks = 0U;
    s_lost_start_distance_mm = 0U;
    s_lost_recovery_distance_mm = 0U;
    s_reacquire_frames = 0U;
    s_reacquire_frame_count = 0U;
    s_finish_confirm_ticks = 0U;
    s_oscillation_window_start_tick = 0U;
    s_line_error_sign_change_count = 0U;
    s_oscillation_last_sign = 0;
    s_line_oscillation_active = false;
    s_line_zone = LINE_ZONE_CENTER;
    s_stable_edge_active = false;
    s_stable_edge_enter_ticks = 0U;
    s_stable_edge_exit_ticks = 0U;
    s_command_window_start_tick = 0U;
    s_edge_mode_toggle_count = 0U;
    s_center_delta_event_count = 0U;
    s_line_corr_delta_event_count = 0U;
    s_wheel_diff_delta_event_count = 0U;
    s_command_oscillation_hold_ticks = 0U;
    s_command_oscillation_active = false;
    s_command_event_latched = false;
    s_command_oscillation_reason = COMMAND_OSC_REASON_NONE;
    s_previous_command_zone = LINE_ZONE_CENTER;
    s_command_history_valid = false;
    s_previous_command_center = 0;
    s_previous_command_correction = 0;
    s_previous_command_wheel_diff = 0;
    s_center_target_delta = 0;
    s_line_correction_delta = 0;
    s_wheel_target_diff_delta = 0;
    s_finish_speed_limit_mm_s = 0;
    s_post_pass_active = false;
    s_post_pass_force_ab_phase = false;
    s_startup_previous_abs_error = INT32_MAX;
    s_startup_error_improving_frames = 0U;
    s_key1_speed_headroom = false;
    s_key3_pwm_saturated = false;
    s_current_distance_mm = 0U;
    s_measured_center_speed_mm_s = 0;
    s_key1_da_speed_state = DA_SPEED_NORMAL;
    s_key1_da_enter_ticks = 0U;
    s_key1_da_severe_ticks = 0U;
    s_key1_da_exit_ticks = 0U;
    s_key1_da_active_ticks = 0U;
    s_key1_da_speed_request_mm_s = 0;
    s_key1_da_min_speed_applied = false;
    s_key1_da_stutter_window_ticks = 0U;
    s_key1_da_stutter_window_max_mm_s = 0;
    s_key1_da_stutter_detected = false;
    s_key1_da_target_drop_mm_s = 0;
    s_load_confirm_ticks = 0U;
    s_load_comp_active = false;
    s_load_comp_deficit_permille = 0;
    s_load_comp_boost_mm_s = 0;
    s_cruise_scale_permille = 1000U;
    s_key3_base_center_speed_mm_s = 0;
    s_key3_scaled_center_speed_mm_s = 0;
    s_key1_bc_oscillation.last_large_error_sign = 0;
    s_key1_bc_oscillation.large_sign_cross_count = 0U;
    s_key1_bc_oscillation.window_start_tick = 0U;
    s_key1_bc_oscillation.hold_ticks = 0U;
    s_key1_bc_oscillation.stable_ticks = 0U;
    s_key1_bc_oscillation.active = false;
    s_key1_bc_cd_state = KEY1_BC_TRACK;
    s_previous_phase = TRACK_PHASE_AB_STRAIGHT;
    s_key1_bc_exit_start_mm = 0U;
    s_key1_bc_exit_curve_ff_start_mm_s = 0;
    s_key1_cd_reacquire_start_tick = 0U;
    s_key1_cd_center_confirm_ticks = 0U;
    s_key1_cd_reacquire_timed_out = false;
    s_key1_bc_curve_ff_raw_mm_s = 0;
    s_key1_bc_line_corr_raw_mm_s = 0;
    s_key1_bc_line_corr_filtered_mm_s = 0;
    s_key1_bc_total_steer_raw_mm_s = 0;
    s_key1_bc_total_steer_limited_mm_s = 0;
    s_key1_bc_steer_min_active = false;
    s_key1_bc_steer_max_active = false;
    s_key1_arc_section = KEY1_ARC_SECTION_NONE;
    s_key1_arc_progress_permille = 0U;
    reset_key1_arc_q1_runtime();
    s_key1_arc_curve_ff_raw_mm_s = 0;
    s_key1_arc_line_corr_raw_mm_s = 0;
    s_key1_arc_line_corr_filtered_mm_s = 0;
    s_key1_arc_total_steer_raw_mm_s = 0;
    s_key1_arc_total_steer_limited_mm_s = 0;
    s_key1_arc_steer_direction_preserved = true;
    s_key1_arc_steer_min_active = false;
    s_key1_arc_steer_max_active = false;
    s_key1_phase_base_speed_mm_s = 0;
    s_key1_phase_request_speed_mm_s = 0;
    s_key1_slewed_center_speed_mm_s = 0;
    s_key1_phase_speed_blend_active = false;
    s_key1_speed_limit_reason = KEY1_SPEED_LIMIT_NONE;
    s_key1_fast_a_search_active = false;
    s_key1_finish_decel_stage = KEY1_FINISH_DECEL_NONE;
    s_key1_finish_entry_target_speed_mm_s =
        KEY1_VALIDATED_BRAKE_ENTRY_SPEED_MM_S;
    s_key1_finish_entry_actual_speed_mm_s = 0;
    s_key1_finish_entry_speed_ok = true;
    s_key1_finish_speed_governor_active = false;
    s_key1_phase_gate_state = KEY1_PHASE_APPROACH;
    s_key1_phase_confirm_ticks = 0U;
    s_key1_phase_exit_confirm_ticks = 0U;
    s_key1_phase_force_active = false;
    s_key1_phase_entry_offset_mm = 0;
    s_key1_phase_entry_start_mm = 0U;
    s_key1_phase_entry_blend_remaining_mm = 0U;
    s_key1_bc_progress_cal_permille = 0U;
    s_key1_da_progress_cal_permille = 0U;
    s_key1_speed_reduction_source =
        KEY1_SPEED_REDUCTION_NONE;
}

void line_controller_init(void)
{
    s_running = false;
    s_finish_crawl_enabled = false;
    s_run_profile = RUN_PROFILE_NORMAL;
    s_control_config = &g_stable_line_control;
    s_speed_profile = &g_key3_stable_speed_profile;
    s_run_left_start = 0;
    s_run_right_start = 0;
    s_finish_left_start = 0;
    s_finish_right_start = 0;
    reset_all_state();
}

void line_controller_start(int32_t left_encoder_total,
                           int32_t right_encoder_total,
                           run_profile_t profile,
                           bool finish_crawl_enabled)
{
    reset_all_state();
    s_running = true;
    s_mode = LINE_MODE_TRACK;
    s_run_profile = profile;
    if (profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        s_control_config = &g_stable_line_control;
        s_speed_profile = &g_key1_fast_speed_profile;
    } else {
        s_control_config = &g_stable_line_control;
        s_speed_profile = &g_key3_stable_speed_profile;
    }
    s_finish_crawl_enabled = finish_crawl_enabled;
    s_run_left_start = left_encoder_total;
    s_run_right_start = right_encoder_total;
    s_finish_left_start = left_encoder_total;
    s_finish_right_start = right_encoder_total;
}

void line_controller_stop(void)
{
    s_running = false;
    s_run_profile = RUN_PROFILE_NORMAL;
    s_finish_crawl_enabled = false;
    reset_all_state();
}

void line_controller_set_finish_speed_limit(int32_t maximum_mm_s)
{
    s_finish_speed_limit_mm_s =
        (maximum_mm_s > 0) ? maximum_mm_s : 0;
}

void line_controller_set_post_pass(bool active, bool force_ab_phase)
{
    s_post_pass_active = active;
    s_post_pass_force_ab_phase = active && force_ab_phase;
}

void line_controller_set_key1_speed_headroom(bool available)
{
    s_key1_speed_headroom = available;
}

void line_controller_set_key3_pwm_saturated(bool saturated)
{
    s_key3_pwm_saturated = saturated;
}

void line_controller_set_measured_center_speed(int32_t measured_mm_s)
{
    s_measured_center_speed_mm_s = measured_mm_s;
}

void line_controller_update(const yahboom_ir8_sample_t *sample,
                            int32_t left_encoder_total,
                            int32_t right_encoder_total,
                            line_command_t *command)
{
    uint32_t distance_mm;
    int32_t center_target = 0;
    int32_t progress_margin_permille = 0;
    int32_t boost = 0;
    bool behind_schedule = false;
    bool finish_reacquire;

    if ((sample == 0) || (command == 0)) {
        return;
    }
    s_cruise_scale_permille = 1000U;
    s_key3_base_center_speed_mm_s = 0;
    s_key3_scaled_center_speed_mm_s = 0;
    distance_mm = run_distance_mm(left_encoder_total, right_encoder_total);
    s_current_distance_mm = distance_mm;
    s_previous_phase = s_phase;
    if (s_post_pass_force_ab_phase) {
        s_phase = TRACK_PHASE_AB_STRAIGHT;
    } else if (s_run_profile ==
               RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        service_key1_geometry_phase(sample, distance_mm);
    } else {
        s_phase = phase_for_distance(distance_mm);
    }
    s_key1_arc_section = key1_arc_section_for_distance(
        distance_mm, &s_key1_arc_progress_permille);
    if ((s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
        (s_previous_phase == TRACK_PHASE_BC_ARC) &&
        (s_phase == TRACK_PHASE_CD_STRAIGHT)) {
        s_key1_bc_cd_state = KEY1_BC_EXIT_BLEND;
        s_key1_bc_exit_start_mm = distance_mm;
        s_key1_bc_exit_curve_ff_start_mm_s =
            s_curve_feedforward_speed;
        s_key1_cd_reacquire_start_tick = s_run_ticks;
        s_key1_cd_center_confirm_ticks = 0U;
        s_key1_cd_reacquire_timed_out = false;
    }
    if (!key1_bc_control_active()) {
        s_key1_bc_curve_ff_raw_mm_s = 0;
        s_key1_bc_line_corr_raw_mm_s = 0;
        s_key1_bc_line_corr_filtered_mm_s = 0;
        s_key1_bc_total_steer_raw_mm_s = 0;
        s_key1_bc_total_steer_limited_mm_s = 0;
        s_key1_bc_steer_min_active = false;
        s_key1_bc_steer_max_active = false;
    }
    if (!key1_arc_q1_active()) {
        s_key1_arc_curve_ff_raw_mm_s = 0;
        s_key1_arc_line_corr_raw_mm_s = 0;
        s_key1_arc_line_corr_filtered_mm_s = 0;
        s_key1_arc_total_steer_raw_mm_s = 0;
        s_key1_arc_total_steer_limited_mm_s = 0;
        s_key1_arc_steer_direction_preserved = true;
        s_key1_arc_steer_min_active = false;
        s_key1_arc_steer_max_active = false;
    }
    s_key1_phase_base_speed_mm_s = 0;
    s_key1_phase_request_speed_mm_s = 0;
    s_key1_slewed_center_speed_mm_s = 0;
    s_key1_phase_speed_blend_active = false;
    s_key1_speed_limit_reason = KEY1_SPEED_LIMIT_NONE;
    s_key1_fast_a_search_active = false;
    s_key1_finish_decel_stage = KEY1_FINISH_DECEL_NONE;
    s_key1_finish_entry_target_speed_mm_s =
        KEY1_VALIDATED_BRAKE_ENTRY_SPEED_MM_S;
    s_key1_finish_entry_actual_speed_mm_s =
        s_measured_center_speed_mm_s;
    s_key1_finish_entry_speed_ok =
        s_measured_center_speed_mm_s <=
        (KEY1_VALIDATED_BRAKE_ENTRY_SPEED_MM_S +
         KEY1_FINISH_ENTRY_SPEED_TOL_MM_S);
    s_key1_finish_speed_governor_active = false;
    s_key1_speed_reduction_source =
        KEY1_SPEED_REDUCTION_NONE;
    s_curve_blend_q10 = s_post_pass_force_ab_phase ?
        0U : curve_blend_for_distance(distance_mm);
    if (!s_running) {
        fill_command(command, 0, 0, 0, false,
                     distance_mm, false, false);
        return;
    }

    s_run_ticks++;
    age_command_oscillation();
    refresh_line_input(sample);
    service_key1_arc_line_continuity(sample);
    s_line_zone = detect_line_zone(sample, distance_mm);
    service_key1_bc_oscillation();
    service_key1_bc_cd_transition(sample, distance_mm);
    if ((s_line_zone == LINE_ZONE_EDGE_WARNING) ||
        (s_line_zone == LINE_ZONE_LOST) ||
        (distance_mm >= A_SEARCH_ENABLE_MM)) {
        disable_load_compensation();
    }
    if (sample->communication_ok && sample->raw_line_valid) {
        s_last_valid_error = sample->raw_position;
        if (s_last_valid_error < 0) {
            s_last_line_sign = -1;
        } else if (s_last_valid_error > 0) {
            s_last_line_sign = 1;
        }
    }

    if (s_mode == LINE_MODE_COMPLETE) {
        fill_command(command, 0, 0, 0, false,
                     distance_mm, true, false);
        return;
    }

    if (s_finish_crawl_enabled &&
        s_mode == LINE_MODE_FINISH_CRAWL) {
        if (finish_distance_mm(left_encoder_total, right_encoder_total) >=
            FINISH_ADVANCE_MM) {
            s_mode = LINE_MODE_COMPLETE;
            fill_command(command, 0, 0, 0, false,
                         distance_mm, true, false);
            return;
        }
        center_target = slew_center_speed(LINE_FINISH_CRAWL_SPEED_MM_S);
        s_curve_feedforward_speed = active_curve_feedforward(
            center_target, distance_mm);
        if (sample->raw_line_valid) {
            (void)update_line_pd(sample);
        }
        fill_command(command, center_target, 0, 0, false,
                     distance_mm, false, false);
        return;
    }

    if (s_finish_crawl_enabled &&
        (distance_mm >= FINISH_ARM_DISTANCE_MM) &&
        (s_run_ticks >= FINISH_ARM_TIME_TICKS) &&
        sample->junction) {
        if (s_finish_confirm_ticks < FINISH_LINE_CONFIRM_TICKS) {
            s_finish_confirm_ticks++;
        }
    } else {
        s_finish_confirm_ticks = 0U;
    }
    if (s_finish_crawl_enabled &&
        (s_finish_confirm_ticks >= FINISH_LINE_CONFIRM_TICKS)) {
        s_mode = LINE_MODE_FINISH_CRAWL;
        s_finish_left_start = left_encoder_total;
        s_finish_right_start = right_encoder_total;
        s_lost_ticks = 0U;
        center_target = slew_center_speed(LINE_FINISH_CRAWL_SPEED_MM_S);
        s_curve_feedforward_speed = active_curve_feedforward(
            center_target, distance_mm);
        fill_command(command, center_target, 0, 0, false,
                     distance_mm, false, false);
        return;
    }

    if (s_line_zone == LINE_ZONE_LOST) {
        uint32_t lost_timeout;
        uint32_t lost_distance_limit;
        uint32_t lost_ms;

        finish_reacquire =
            ((s_run_profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) ||
             (s_run_profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP)) &&
            (distance_mm >= A_SEARCH_ENABLE_MM) &&
            !s_post_pass_active;
        if (s_lost_ticks == 0U) {
            s_lost_start_distance_mm = distance_mm;
        }
        if (s_lost_ticks < UINT16_MAX) {
            s_lost_ticks++;
        }
        s_lost_recovery_distance_mm =
            (distance_mm >= s_lost_start_distance_mm) ?
            (distance_mm - s_lost_start_distance_mm) : 0U;
        s_reacquire_frames = 0U;
        s_reacquire_frame_count = sample->frame_count;
        s_line_oscillation_active = false;
        s_line_error_sign_change_count = 0U;
        s_mode = finish_reacquire ?
            LINE_MODE_FINISH_REACQUIRE : LINE_MODE_SEARCH;
        lost_timeout = active_lost_timeout_ms(finish_reacquire);
        lost_distance_limit =
            active_lost_distance_limit(finish_reacquire);
        lost_ms = (uint32_t)s_lost_ticks *
                  (CONTROL_PERIOD_US / 1000U);
        if ((lost_ms >= lost_timeout) ||
            (s_lost_recovery_distance_mm >= lost_distance_limit)) {
            s_mode = LINE_MODE_LOST_STOP;
            s_line_correction_speed = 0;
            s_curve_feedforward_speed = 0;
            fill_command(command, 0, 0, 0, false,
                         distance_mm, false, true);
            return;
        }
        if ((s_run_profile ==
             RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
            !finish_reacquire) {
            s_key1_speed_limit_reason =
                KEY1_SPEED_LIMIT_LOST;
            s_key1_speed_reduction_source =
                KEY1_SPEED_REDUCTION_LINE_LOST;
            s_key1_phase_request_speed_mm_s =
                lost_speed(false);
            center_target = slew_key1_lost_speed(
                s_key1_phase_request_speed_mm_s);
        } else {
            center_target = slew_center_speed(
                lost_speed(finish_reacquire));
        }
        s_curve_feedforward_speed = active_curve_feedforward(
            center_target, distance_mm);
        s_line_correction_speed =
            (int32_t)s_last_line_sign * LINE_STEER_SIGN *
            lost_correction(finish_reacquire);
        fill_command(command, center_target, 0, 0, false,
                     distance_mm, false, false);
        return;
    }

    if ((s_mode == LINE_MODE_SEARCH) ||
        (s_mode == LINE_MODE_FINISH_REACQUIRE)) {
        bool was_finish_reacquire =
            s_mode == LINE_MODE_FINISH_REACQUIRE;

        if (sample->new_frame &&
            (sample->frame_count != s_reacquire_frame_count)) {
            s_reacquire_frame_count = sample->frame_count;
            if (s_reacquire_frames < LINE_REACQUIRE_CONFIRM_COUNT) {
                s_reacquire_frames++;
            }
        }
        if (s_reacquire_frames < LINE_REACQUIRE_CONFIRM_COUNT) {
            if ((s_run_profile ==
                 RUN_PROFILE_KEY1_FAST_LAP_STOP_A) &&
                !was_finish_reacquire) {
                s_key1_speed_limit_reason =
                    KEY1_SPEED_LIMIT_LOST;
                s_key1_speed_reduction_source =
                    KEY1_SPEED_REDUCTION_LINE_LOST;
                s_key1_phase_request_speed_mm_s =
                    lost_speed(false);
                center_target = slew_key1_lost_speed(
                    s_key1_phase_request_speed_mm_s);
            } else {
                center_target = slew_center_speed(
                    lost_speed(was_finish_reacquire));
            }
            s_curve_feedforward_speed = active_curve_feedforward(
                center_target, distance_mm);
            s_line_correction_speed =
                (int32_t)s_last_line_sign * LINE_STEER_SIGN *
                lost_correction(was_finish_reacquire);
            fill_command(command, center_target, 0, 0, false,
                         distance_mm, false, false);
            return;
        }
        s_lost_ticks = 0U;
        s_lost_recovery_distance_mm = 0U;
        s_reacquire_frames = 0U;
        s_mode = LINE_MODE_TRACK;
        reset_line_pd(sample->raw_position, sample->frame_count);
    }

    s_mode = LINE_MODE_TRACK;
    s_lost_ticks = 0U;
    if (s_key1_arc_line_grace_active &&
        key1_arc_q1_active()) {
        disable_load_compensation();
        s_key1_phase_base_speed_mm_s =
            key1_phase_center_speed(distance_mm);
        s_key1_phase_request_speed_mm_s =
            KEY1_ARC_GRACE_SPEED_MM_S;
        s_key1_speed_limit_reason =
            KEY1_SPEED_LIMIT_ARC_GRACE;
        s_key1_speed_reduction_source =
            KEY1_SPEED_REDUCTION_LINE_LOST;
        center_target = slew_key1_cruise_speed(
            s_key1_phase_request_speed_mm_s);
        s_curve_feedforward_speed = active_curve_feedforward(
            center_target, distance_mm);
        update_key1_arc_grace_correction();
        apply_key1_arc_q1_total_steering(true);
        fill_command(command, center_target, 0, 0, false,
                     distance_mm, false, false);
        return;
    }
    if (s_line_zone == LINE_ZONE_EDGE_WARNING) {
        int32_t edge_target = edge_speed();
        int32_t edge_line_correction =
            (int32_t)s_last_line_sign * LINE_STEER_SIGN *
            edge_correction();

        if (s_run_profile ==
            RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
            s_key1_phase_base_speed_mm_s =
                key1_phase_center_speed(distance_mm);
            s_key1_speed_limit_reason =
                KEY1_SPEED_LIMIT_EDGE;
            s_key1_speed_reduction_source =
                KEY1_SPEED_REDUCTION_EDGE;
        }
        if (key1_arc_q1_active()) {
            disable_load_compensation();
            s_key1_phase_base_speed_mm_s =
                key1_phase_center_speed(distance_mm);
            s_key1_phase_request_speed_mm_s =
                key1_da_q1_active() ?
                KEY1_DA_Q1_EDGE_SPEED_MM_S :
                KEY1_BC_Q1_EDGE_SPEED_MM_S;
            s_key1_speed_limit_reason =
                KEY1_SPEED_LIMIT_EDGE;
            s_key1_speed_reduction_source =
                KEY1_SPEED_REDUCTION_EDGE;
            center_target = slew_key1_cruise_speed(
                s_key1_phase_request_speed_mm_s);
        } else if (key1_bc_control_active()) {
            s_key1_phase_request_speed_mm_s =
                KEY1_BC_EDGE_SPEED_MM_S;
            center_target = slew_key1_cruise_speed(
                KEY1_BC_EDGE_SPEED_MM_S);
        } else if (key1_cd_transition_active()) {
            s_key1_phase_request_speed_mm_s =
                KEY1_CD_REACQUIRE_SPEED_MM_S;
            center_target = slew_key1_bc_cd_speed(
                KEY1_CD_REACQUIRE_SPEED_MM_S);
        } else if (key1_da_stable_range(distance_mm)) {
            edge_target = key1_da_speed_request(
                KEY1_SPEED_DA_MM_S);
            s_key1_phase_request_speed_mm_s = edge_target;
            center_target = slew_key1_da_speed(edge_target);
        } else if (key1_a_search_detect_only_range(
                       distance_mm)) {
            s_key1_phase_request_speed_mm_s = edge_target;
            center_target = slew_key1_lost_speed(edge_target);
        } else {
            if (s_run_profile ==
                RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
                edge_target = key1_startup_center_limit(
                    edge_target, KEY3_SPEED_EDGE_MM_S);
                s_key1_phase_request_speed_mm_s =
                    edge_target;
                center_target = slew_key1_cruise_speed(
                    edge_target);
            } else {
                center_target = slew_center_speed(edge_target);
            }
        }
        s_curve_feedforward_speed = active_curve_feedforward(
            center_target, distance_mm);
        if (key1_arc_q1_active()) {
            s_key1_arc_line_corr_raw_mm_s =
                edge_line_correction;
        }
        if (key1_bc_control_active()) {
            s_key1_bc_line_corr_raw_mm_s =
                edge_line_correction;
        }
        (void)slew_line_correction(edge_line_correction);
        if (key1_arc_q1_active()) {
            s_key1_arc_line_corr_filtered_mm_s =
                s_line_correction_speed;
            apply_key1_arc_q1_total_steering(true);
        } else if (key1_bc_control_active()) {
            s_key1_bc_line_corr_filtered_mm_s =
                s_line_correction_speed;
            apply_key1_bc_total_steering(true);
        }
    } else {
        if (key1_arc_q1_active()) {
            center_target = normal_center_target(
                distance_mm, &progress_margin_permille,
                &boost, &behind_schedule);
            center_target = slew_key1_cruise_speed(
                center_target);
            s_curve_feedforward_speed = active_curve_feedforward(
                center_target, distance_mm);
            (void)update_line_pd(sample);
            apply_key1_arc_q1_total_steering(false);
        } else if (key1_bc_control_active()) {
            center_target = normal_center_target(
                distance_mm, &progress_margin_permille,
                &boost, &behind_schedule);
            center_target = slew_key1_cruise_speed(
                center_target);
            s_curve_feedforward_speed = active_curve_feedforward(
                center_target, distance_mm);
            (void)update_line_pd(sample);
            apply_key1_bc_total_steering(false);
        } else if (key1_cd_transition_active()) {
            disable_load_compensation();
            center_target = slew_key1_bc_cd_speed(
                KEY1_CD_REACQUIRE_SPEED_MM_S);
            s_curve_feedforward_speed = active_curve_feedforward(
                center_target, distance_mm);
            (void)update_line_pd(sample);
        } else {
            center_target = normal_center_target(
                distance_mm, &progress_margin_permille,
                &boost, &behind_schedule);
        }
        if (key1_da_stable_range(distance_mm) &&
            !key1_arc_q1_active()) {
            center_target = slew_key1_da_speed(
                key1_da_speed_request(center_target));
            s_curve_feedforward_speed = active_curve_feedforward(
                center_target, distance_mm);
            (void)update_line_pd(sample);
        } else if (!key1_bc_control_active() &&
                   !key1_cd_transition_active() &&
                   !key1_arc_q1_active()) {
            if (s_run_profile ==
                RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
                center_target =
                    s_key1_finish_speed_governor_active ?
                    slew_key1_lost_speed(center_target) :
                    slew_key1_cruise_speed(center_target);
            } else {
                center_target = slew_center_speed(center_target);
            }
            s_curve_feedforward_speed = active_curve_feedforward(
                center_target, distance_mm);
            (void)update_line_pd(sample);
        }
    }
    fill_command(command, center_target, progress_margin_permille,
                 boost, behind_schedule, distance_mm, false, false);
}
