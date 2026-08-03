#ifndef LINE_CONTROLLER_H
#define LINE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include <control/run_profile.h>
#include <drivers/yahboom_ir8_sensor.h>

typedef enum {
    LINE_MODE_STOP = 0,
    LINE_MODE_TRACK = 1,
    LINE_MODE_SEARCH = 2,
    LINE_MODE_FINISH_CRAWL = 3,
    LINE_MODE_COMPLETE = 4,
    LINE_MODE_LOST_STOP = 5,
    LINE_MODE_FINISH_REACQUIRE = 6
} line_mode_t;

typedef enum {
    TRACK_PHASE_AB_STRAIGHT = 0,
    TRACK_PHASE_BC_ARC,
    TRACK_PHASE_CD_STRAIGHT,
    TRACK_PHASE_DA_ARC,
    TRACK_PHASE_A_SEARCH
} track_phase_t;

/* 兼容原有状态名；内部和日志统一按赛道相位解释。 */
typedef track_phase_t track_segment_t;
#define TRACK_SEGMENT_AB_STRAIGHT TRACK_PHASE_AB_STRAIGHT
#define TRACK_SEGMENT_BC_CURVE    TRACK_PHASE_BC_ARC
#define TRACK_SEGMENT_CD_STRAIGHT TRACK_PHASE_CD_STRAIGHT
#define TRACK_SEGMENT_DA_CURVE    TRACK_PHASE_DA_ARC
#define TRACK_SEGMENT_FINISH      TRACK_PHASE_A_SEARCH

typedef enum {
    LINE_ZONE_CENTER = 0,
    LINE_ZONE_NORMAL,
    LINE_ZONE_EDGE_WARNING,
    LINE_ZONE_LOST
} line_zone_t;

typedef enum {
    DA_SPEED_NORMAL = 0,
    DA_SPEED_EDGE_PENDING,
    DA_SPEED_EDGE_ACTIVE,
    DA_SPEED_RECOVERING
} key1_da_speed_state_t;

typedef enum {
    KEY1_BC_TRACK = 0,
    KEY1_BC_EXIT_BLEND,
    KEY1_CD_REACQUIRE,
    KEY1_CD_CENTERED
} key1_bc_cd_transition_state_t;

typedef enum {
    KEY1_ARC_SECTION_NONE = 0,
    KEY1_ARC_SECTION_BC_Q1,
    KEY1_ARC_SECTION_BC_Q2,
    KEY1_ARC_SECTION_DA_Q1,
    KEY1_ARC_SECTION_DA_Q2
} key1_arc_section_t;

typedef enum {
    KEY1_ARC_EDGE_CLEAR = 0,
    KEY1_ARC_EDGE_PENDING,
    KEY1_ARC_EDGE_ACTIVE,
    KEY1_ARC_EDGE_EXIT_PENDING
} key1_arc_edge_state_t;

typedef enum {
    KEY1_SPEED_LIMIT_NONE = 0,
    KEY1_SPEED_LIMIT_LARGE_ERROR,
    KEY1_SPEED_LIMIT_EDGE,
    KEY1_SPEED_LIMIT_ARC_GRACE,
    KEY1_SPEED_LIMIT_LOST,
    KEY1_SPEED_LIMIT_FINISH,
    KEY1_SPEED_LIMIT_TARGET
} key1_speed_limit_reason_t;

typedef enum {
    KEY1_FINISH_DECEL_NONE = 0,
    KEY1_FINISH_DECEL_FAST_SEARCH,
    KEY1_FINISH_DECEL_STAGE1,
    KEY1_FINISH_DECEL_STAGE2,
    KEY1_FINISH_DECEL_FINAL_ENTRY
} key1_finish_decel_stage_t;

typedef enum {
    KEY1_PHASE_APPROACH = 0,
    KEY1_PHASE_ARMED,
    KEY1_PHASE_CONFIRMING,
    KEY1_PHASE_ACTIVE,
    KEY1_PHASE_EXIT_CONFIRMING
} key1_phase_gate_state_t;

typedef enum {
    KEY1_SPEED_REDUCTION_NONE = 0,
    KEY1_SPEED_REDUCTION_PHASE_BLEND,
    KEY1_SPEED_REDUCTION_LARGE_ERROR,
    KEY1_SPEED_REDUCTION_EDGE,
    KEY1_SPEED_REDUCTION_LINE_LOST,
    KEY1_SPEED_REDUCTION_FINISH
} key1_speed_reduction_source_t;

typedef enum {
    COMMAND_OSC_REASON_NONE = 0,
    COMMAND_OSC_REASON_EDGE_TOGGLE,
    COMMAND_OSC_REASON_CENTER_TARGET,
    COMMAND_OSC_REASON_LINE_CORRECTION,
    COMMAND_OSC_REASON_WHEEL_TARGET_DIFF
} command_oscillation_reason_t;

/*
 * KEY1 和 KEY3 共用的唯一稳定巡线控制配置。速度不放在这里，避免高速
 * 任务意外放大 P/PD、边缘或丢线纠偏。
 */
typedef struct {
    int32_t line_kp_num;
    int32_t line_kp_den;
    int32_t line_kd_num;
    int32_t line_kd_den;
    int32_t center_deadband;
    int32_t normal_corr_limit_mm_s;
    int32_t edge_corr_limit_mm_s;
    int32_t edge_enter_pos;
    int32_t edge_exit_pos;
    uint8_t edge_enter_black_count;
    uint16_t edge_enter_confirm_ticks;
    uint16_t edge_exit_confirm_ticks;
    int32_t line_corr_slew_mm_s_per_tick;
    int32_t lost_recovery_speed_mm_s;
    int32_t lost_recovery_corr_mm_s;
    uint32_t lost_timeout_ms;
    uint32_t lost_distance_limit_mm;
} stable_line_control_config_t;

/* 任务差异只保留在中心速度、启动斜坡、时间目标和普通循迹内轮下限。 */
typedef struct {
    int32_t straight_speed_mm_s;
    int32_t arc_speed_mm_s;
    int32_t normal_turn_speed_mm_s;
    int32_t edge_speed_mm_s;
    int32_t a_search_speed_mm_s;
    int32_t final_crawl_speed_mm_s;
    int32_t ramp_up_mm_s_per_tick;
    int32_t ramp_down_mm_s_per_tick;
    int32_t min_track_inner_speed_mm_s;
    uint32_t target_lap_ms;
} task_speed_profile_t;

extern const stable_line_control_config_t g_stable_line_control;
extern const task_speed_profile_t g_key1_fast_speed_profile;
extern const task_speed_profile_t g_key3_stable_speed_profile;

typedef struct {
    line_mode_t mode;
    track_segment_t segment;
    track_phase_t phase;
    int32_t linear_mm_s;
    int32_t angular_mrad_s;
    int32_t map_feedforward_mrad_s;
    int32_t line_correction_mrad_s;
    int32_t center_target_mm_s;
    int32_t curve_feedforward_mm_s;
    int32_t line_correction_speed_mm_s;
    int32_t control_position;
    int32_t filtered_error;
    int32_t derivative;
    int32_t integral;
    uint32_t lap_distance_mm;
    uint32_t run_time_ms;
    uint16_t curve_blend_q10;
    uint16_t lost_ticks;
    line_zone_t zone;
    bool edge_warning;
    int32_t last_valid_error;
    int8_t lost_recovery_direction;
    uint32_t lost_recovery_distance_mm;
    uint32_t lost_timeout_limit_ms;
    bool line_oscillation_active;
    uint8_t line_error_sign_change_count;
    uint8_t edge_mode_toggle_count;
    bool command_oscillation_active;
    command_oscillation_reason_t command_oscillation_reason;
    int32_t center_target_delta_mm_s;
    int32_t line_correction_delta_mm_s;
    int32_t wheel_target_diff_delta_mm_s;
    bool min_inner_speed_active;
    int32_t min_inner_speed_mm_s;
    bool individual_inner_limit;
    bool key1_bc_control_active;
    int32_t key1_bc_curve_ff_raw_mm_s;
    int32_t key1_bc_line_corr_raw_mm_s;
    int32_t key1_bc_line_corr_filtered_mm_s;
    int32_t key1_bc_total_steer_raw_mm_s;
    int32_t key1_bc_total_steer_limited_mm_s;
    bool key1_bc_steer_min_active;
    bool key1_bc_steer_max_active;
    bool key1_bc_oscillation_active;
    uint8_t key1_bc_osc_sign_cross_count;
    uint32_t key1_bc_osc_hold_remaining_ms;
    key1_bc_cd_transition_state_t key1_bc_cd_state;
    uint32_t key1_bc_exit_blend_remaining_mm;
    bool key1_cd_reacquire_active;
    uint32_t key1_cd_reacquire_ms;
    uint32_t key1_cd_center_confirm_ms;
    key1_arc_section_t key1_arc_section;
    uint16_t key1_arc_progress_permille;
    bool key1_arc_q1_active;
    int32_t key1_arc_curve_ff_raw_mm_s;
    int32_t key1_arc_line_corr_raw_mm_s;
    int32_t key1_arc_line_corr_filtered_mm_s;
    int32_t key1_arc_total_steer_raw_mm_s;
    int32_t key1_arc_total_steer_limited_mm_s;
    bool key1_arc_steer_direction_preserved;
    bool key1_arc_steer_min_active;
    bool key1_arc_steer_max_active;
    key1_arc_edge_state_t key1_arc_edge_state;
    uint32_t key1_arc_edge_enter_ms;
    uint32_t key1_arc_edge_exit_ms;
    uint8_t key1_arc_line_union_mask;
    uint32_t key1_arc_last_valid_age_ms;
    bool key1_arc_line_grace_active;
    uint32_t key1_arc_line_grace_ms;
    int32_t key1_phase_base_speed_mm_s;
    int32_t key1_phase_request_speed_mm_s;
    int32_t key1_slewed_center_speed_mm_s;
    bool key1_phase_speed_blend_active;
    key1_speed_limit_reason_t key1_speed_limit_reason;
    int32_t key1_wheel_target_max_mm_s;
    bool key1_fast_a_search_active;
    key1_finish_decel_stage_t key1_finish_decel_stage;
    int32_t key1_finish_entry_target_speed_mm_s;
    int32_t key1_finish_entry_actual_speed_mm_s;
    bool key1_finish_entry_speed_ok;
    bool key1_finish_speed_governor_active;
    uint32_t key1_geometry_b_mm;
    uint32_t key1_geometry_c_mm;
    uint32_t key1_geometry_d_mm;
    uint32_t key1_geometry_a_mm;
    key1_phase_gate_state_t key1_phase_gate_state;
    bool key1_phase_armed;
    bool key1_phase_confirming;
    uint32_t key1_phase_confirm_ms;
    bool key1_phase_force_active;
    int32_t key1_phase_entry_offset_mm;
    uint16_t key1_bc_progress_cal_permille;
    uint16_t key1_da_progress_cal_permille;
    track_phase_t key1_track_geometry_phase;
    bool key1_finish_detection_phase;
    key1_speed_reduction_source_t key1_speed_reduction_source;
    uint32_t key1_phase_entry_blend_remaining_mm;
    bool finish_speed_limited;
    bool a_search_active;
    int32_t schedule_progress_permille;
    int32_t schedule_speed_boost_mm_s;
    bool schedule_boost_allowed;
    bool behind_schedule;
    key1_da_speed_state_t key1_da_speed_state;
    uint32_t key1_da_pending_ms;
    uint32_t key1_da_active_ms;
    int32_t key1_da_speed_request_mm_s;
    int32_t key1_da_speed_slewed_mm_s;
    bool key1_da_min_speed_applied;
    bool key1_da_stutter_detected;
    int32_t key1_da_target_drop_mm_s;
    bool key1_a_search_detect_only;
    bool key1_final_decel_active;
    bool load_comp_active;
    int32_t load_comp_deficit_permille;
    int32_t load_comp_boost_mm_s;
    uint16_t cruise_scale_permille;
    int32_t key3_base_center_speed_mm_s;
    int32_t key3_scaled_center_speed_mm_s;
    int32_t effective_pwm_max_ticks;
    uint32_t target_lap_ms;
    uint32_t score_deadline_ms;
    uint32_t safety_timeout_ms;
    bool score_overtime;
    bool finished;
    bool safety_stop;
} line_command_t;

void line_controller_init(void);
void line_controller_start(int32_t left_encoder_total,
                           int32_t right_encoder_total,
                           run_profile_t profile,
                           bool finish_crawl_enabled);
void line_controller_stop(void);
void line_controller_set_finish_speed_limit(int32_t maximum_mm_s);
void line_controller_set_post_pass(bool active, bool force_ab_phase);
void line_controller_set_key1_speed_headroom(bool available);
void line_controller_set_key3_pwm_saturated(bool saturated);
void line_controller_set_measured_center_speed(int32_t measured_mm_s);
void line_controller_update(const yahboom_ir8_sample_t *sample,
                            int32_t left_encoder_total,
                            int32_t right_encoder_total,
                            line_command_t *command);

#endif
