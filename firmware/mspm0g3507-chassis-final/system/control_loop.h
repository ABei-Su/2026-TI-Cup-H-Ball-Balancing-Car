#ifndef LINE_FOLLOWER_CONTROL_LOOP_H
#define LINE_FOLLOWER_CONTROL_LOOP_H

#include <stdbool.h>
#include <stdint.h>

#include <control/line_controller.h>
#include <control/motion_controller.h>

typedef enum {
    KEY_MODE_NONE = 0,
    KEY_MODE_REMOTE,
    KEY_MODE_KEY1,
    KEY_MODE_KEY2,
    KEY_MODE_KEY3,
    KEY_MODE_PB21
} key_mode_t;

typedef enum {
    START_STATE_IDLE = 0,
    START_STATE_ACQUIRE,
    START_STATE_TRACK,
    START_STATE_REJECTED
} start_state_t;

typedef enum {
    STARTUP_LINE_ACQUIRE = 0,
    STARTUP_STRAIGHT_LAUNCH,
    STARTUP_STEERING_BLEND,
    STARTUP_NORMAL_TRACK
} stable_start_state_t;

typedef enum {
    START_REASON_NONE = 0,
    START_REASON_VALID_LINE,
    START_REASON_EDGE_ACQUIRE,
    START_REASON_FINISH_MARKER,
    START_REASON_NO_RECENT_LINE,
    START_REASON_SENSOR_OFFLINE,
    START_REASON_POWER_GUARD,
    START_REASON_ACQUIRE_TIMEOUT
} start_reason_t;

typedef enum {
    LAP_IDLE = 0,
    LAP_WAIT_START_MARKER,
    LAP_WAIT_DEPART,
    LAP_ARMING,
    LAP_ARMED,
    LAP_MARKER_CONFIRMED,
    LAP_STOPPING,
    LAP_COMPLETE,
    LAP_TIMEOUT
} lap_state_t;

typedef enum {
    KEY2_AB_IDLE = 0,
    KEY2_TRACK_TO_B,
    KEY2_B_CROSSED,
    KEY2_POST_B_PASS,
    KEY2_FINISH_HOLD,
    KEY2_COMPLETE,
    KEY2_AB_TIMEOUT
} key2_ab_state_t;

typedef enum {
    FINISH_STOP_IDLE = 0,
    FINISH_STOP_A_APPROACH,
    FINISH_STOP_A_PREBRAKE,
    FINISH_STOP_MARKER_CONFIRMED,
    FINISH_STOP_BRAKING,
    FINISH_STOP_HOLD,
    FINISH_STOP_COMPLETE,
    FINISH_STOP_FALLBACK
} finish_stop_state_t;

typedef enum {
    KEY1_FINISH_IDLE = 0,
    KEY1_FINISH_APPROACH,
    KEY1_FINISH_PREBRAKE,
    KEY1_FINISH_MARKER_CRAWL,
    KEY1_FINISH_MARKER_CONFIRMING,
    KEY1_FINISH_MARKER_CONFIRMED,
    KEY1_FINISH_STOP_OFFSET,
    KEY1_FINISH_HOLD
} key1_finish_state_t;

typedef enum {
    KEY1_MARKER_CLASS_NONE = 0,
    KEY1_MARKER_CLASS_WEAK_5,
    KEY1_MARKER_CLASS_MEDIUM_6,
    KEY1_MARKER_CLASS_STRONG_7_8
} key1_marker_class_t;

typedef enum {
    KEY1_FINISH_SPEED_IDLE = 0,
    KEY1_FINISH_SPEED_FAST_APPROACH,
    KEY1_FINISH_SPEED_CONTROLLED_DECEL,
    KEY1_FINISH_SPEED_MARKER_SEARCH,
    KEY1_FINISH_SPEED_MARKER_CANDIDATE,
    KEY1_FINISH_SPEED_STOP
} key1_finish_speed_state_t;

typedef enum {
    DISPLAY_SOURCE_DEBUG_TOTAL = 0,
    DISPLAY_SOURCE_KEY1_LAP,
    DISPLAY_SOURCE_KEY2_AB,
    DISPLAY_SOURCE_KEY3_LAP
} display_source_t;

typedef struct {
    uint32_t button_press_ms;
    uint32_t motor_enable_ms;
    uint32_t motion_start_ms;
    uint32_t score_event_ms;
    uint32_t final_stop_ms;
    bool motion_start_latched;
    bool score_event_latched;
    bool final_stop_latched;
} task_timing_state_t;

typedef enum {
    KEY1_STOP_SOURCE_NONE = 0,
    KEY1_STOP_SOURCE_PREDICTED_DISTANCE,
    KEY1_STOP_SOURCE_CONFIRMED_MARKER,
    KEY1_STOP_SOURCE_HARD_SAFETY
} key1_stop_source_t;

typedef enum {
    KEY1_FINAL_ALIGN_BLOCK_NONE = 0,
    KEY1_FINAL_ALIGN_BLOCK_NOT_KEY1,
    KEY1_FINAL_ALIGN_BLOCK_TOO_EARLY,
    KEY1_FINAL_ALIGN_BLOCK_LINE_INVALID,
    KEY1_FINAL_ALIGN_BLOCK_EDGE,
    KEY1_FINAL_ALIGN_BLOCK_LOST,
    KEY1_FINAL_ALIGN_BLOCK_LINE_PRIORITY,
    KEY1_FINAL_ALIGN_BLOCK_MARKER_CONFIRMED,
    KEY1_FINAL_ALIGN_BLOCK_FINISH_HOLD
} key1_final_align_block_reason_t;

typedef enum {
    STOP_REASON_NONE = 0,
    STOP_REASON_USER,
    STOP_REASON_NORMAL_FINISH,
    STOP_REASON_KEY1_A_MARKER_STOP,
    STOP_REASON_KEY2_B_PASSED,
    STOP_REASON_KEY2_B_PASSED_AND_STOPPED,
    STOP_REASON_KEY2_B_PASSED_AND_BC_MID_STOPPED,
    STOP_REASON_KEY3_FIRST_LAP_PASSED,
    STOP_REASON_KEY3_A_MARKER_STOP,
    STOP_REASON_KEY3_A_PASSED_AND_STOPPED,
    STOP_REASON_KEY3_A_PASSED_AND_AB_MID_STOPPED,
    STOP_REASON_KEY1_A_MARKER_NOT_FOUND,
    STOP_REASON_ODOM_FINISH_GUARD,
    STOP_REASON_KEY1_TIMEOUT,
    STOP_REASON_KEY2_TIMEOUT,
    STOP_REASON_KEY3_TIMEOUT,
    STOP_REASON_KEY1_LINE_LOST,
    STOP_REASON_KEY3_ODOM_FALLBACK,
    STOP_REASON_START_ACQUIRE_TIMEOUT,
    STOP_REASON_LINE_LOST,
    STOP_REASON_DIRECTION_FAULT,
    STOP_REASON_STALL
} stop_reason_t;

typedef enum {
    KEY1_BOOST_BLOCK_NONE = 0,
    KEY1_BOOST_BLOCK_NOT_KEY1,
    KEY1_BOOST_BLOCK_LINE_INVALID,
    KEY1_BOOST_BLOCK_EDGE,
    KEY1_BOOST_BLOCK_LOST,
    KEY1_BOOST_BLOCK_FINISH,
    KEY1_BOOST_BLOCK_UNSTABLE,
    KEY1_BOOST_BLOCK_PWM_LIMIT
} key1_boost_block_reason_t;

typedef enum {
    INNER_LIMIT_SIDE_NONE = 0,
    INNER_LIMIT_SIDE_LEFT,
    INNER_LIMIT_SIDE_RIGHT
} inner_limit_side_t;

typedef struct {
    bool running;
    bool completed;
    bool safety_stop;
    bool direction_check_active;
    bool left_direction_fault;
    bool right_direction_fault;
    bool left_stall_fault;
    bool right_stall_fault;
    bool imu_fresh;
    bool imu_bias_ready;
    bool imu_used;
    bool sensor_warmup_done;
    bool sensor_start_ready;
    bool sensor_link_ok;
    bool line_valid;
    uint8_t sensor_high_mask;
    uint8_t sensor_raw_black_mask;
    uint8_t sensor_raw_active_count;
    uint8_t sensor_black_mask;
    uint8_t sensor_active_count;
    int32_t sensor_raw_position;
    uint32_t sensor_frame_count;
    uint32_t sensor_frame_error_count;
    line_mode_t line_mode;
    track_segment_t track_segment;
    uint16_t curve_blend_q10;
    uint16_t speed_scale_q10;
    int32_t line_position;
    int32_t line_error;
    int32_t line_derivative;
    int32_t command_linear_mm_s;
    int32_t command_angular_mrad_s;
    int32_t map_feedforward_mrad_s;
    int32_t line_correction_mrad_s;
    int32_t line_integral;
    int32_t control_position;
    int32_t center_target_mm_s;
    int32_t center_actual_mm_s;
    int32_t curve_feedforward_mm_s;
    int32_t line_correction_speed_mm_s;
    bool line_oscillation_active;
    uint8_t line_error_sign_change_count;
    uint8_t edge_mode_toggle_count;
    bool command_oscillation_active;
    command_oscillation_reason_t command_oscillation_reason;
    int32_t center_target_delta_mm_s;
    int32_t line_correction_delta_mm_s;
    int32_t wheel_target_diff_delta_mm_s;
    int32_t schedule_progress_permille;
    int32_t schedule_speed_boost_mm_s;
    bool behind_schedule;
    int32_t key1_effective_center_target_mm_s;
    int32_t key1_progress_error_permille;
    bool key1_progress_boost_allowed;
    key1_boost_block_reason_t key1_progress_boost_block_reason;
    bool key1_center_speed_priority;
    bool key1_steering_clamp_active;
    int32_t key1_min_inner_speed_applied_mm_s;
    inner_limit_side_t inner_limit_side;
    int32_t inner_limit_value_mm_s;
    bool inner_limit_preserved_steering;
    bool inner_limit_steering_lost;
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
    bool key1_wheel_target_limit_active;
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
    bool score_overtime;
    uint32_t safety_timeout_ms;
    int32_t left_target_q8;
    int32_t right_target_q8;
    int32_t left_measured_q8;
    int32_t right_measured_q8;
    int32_t left_target_mm_s;
    int32_t right_target_mm_s;
    int32_t wheel_target_raw_left_mm_s;
    int32_t wheel_target_raw_right_mm_s;
    uint16_t wheel_target_scale_permille;
    bool inner_speed_limit_active;
    int32_t left_speed_mm_s;
    int32_t right_speed_mm_s;
    int32_t left_speed_error_mm_s;
    int32_t right_speed_error_mm_s;
    int32_t left_pwm_feedforward;
    int32_t right_pwm_feedforward;
    int32_t left_pwm_pi;
    int32_t right_pwm_pi;
    bool left_speed_saturated;
    bool right_speed_saturated;
    uint32_t saturation_duration_ms;
    bool steering_limited_by_saturation;
    bool center_speed_preserved;
    int32_t left_pwm;
    int32_t right_pwm;
    motion_control_mode_t control_mode;
    int32_t target_base_pwm;
    int32_t base_pwm;
    int32_t correction_raw_pwm;
    int32_t correction_limit_pwm;
    int32_t correction_output_pwm;
    int32_t left_trim_pwm;
    int32_t right_trim_pwm;
    int32_t left_pre_limit_pwm;
    int32_t right_pre_limit_pwm;
    int32_t output_limit_pwm;
    int32_t desired_yaw_rate_mrad_s;
    int32_t measured_yaw_rate_mrad_s;
    int32_t encoder_yaw_rate_mrad_s;
    int32_t heading_error_mrad;
    int32_t yaw_correction_mm_s;
    int32_t yaw_mrad;
    int32_t key1_start_heading_mdeg;
    int32_t key1_current_heading_mdeg;
    int32_t key1_heading_error_mdeg;
    int32_t key1_gyro_z_mdps;
    int32_t key1_encoder_heading_mdeg;
    uint16_t key1_heading_blend_permille;
    int32_t key1_heading_corr_mm_s;
    bool key1_heading_align_active;
    bool key1_heading_align_ok;
    bool key1_final_align_active;
    uint32_t key1_final_align_ms;
    uint32_t key1_final_align_extra_mm;
    bool key1_heading_align_unavailable;
    bool key1_final_parallel_align_active;
    int32_t key1_final_parallel_align_delta_mm_s;
    int32_t key1_final_align_left_add_mm_s;
    int32_t key1_final_align_right_sub_mm_s;
    key1_final_align_block_reason_t key1_final_align_block_reason;
    uint32_t lap_distance_mm;
    uint32_t left_distance_mm;
    uint32_t right_distance_mm;
    uint32_t run_time_ms;
    uint32_t button_to_motion_ms;
    uint32_t motion_start_timestamp_ms;
    uint32_t score_event_timestamp_ms;
    uint32_t score_elapsed_ms;
    uint32_t final_stop_elapsed_ms;
    uint32_t display_score_ms;
    display_source_t display_source;
    bool motion_start_latched;
    bool score_event_latched;
    bool final_stop_latched;
    uint16_t line_lost_ticks;
    uint32_t line_lost_ms;
    line_zone_t line_zone;
    bool edge_warning;
    int32_t last_valid_error;
    int8_t lost_recovery_direction;
    uint32_t lost_recovery_distance_mm;
    uint32_t lost_timeout_limit_ms;
    key_mode_t key_mode;
    h_task_mode_t task_mode;
    run_profile_t run_profile;
    start_state_t start_state;
    bool start_accept;
    start_reason_t start_reason;
    bool started_on_finish_marker;
    lap_state_t lap_state;
    key2_ab_state_t key2_ab_state;
    bool lap_armed;
    uint8_t lap_count;
    uint32_t lap_time_ms;
    bool finish_candidate;
    uint32_t finish_confirm_ms;
    uint8_t marker_union_mask;
    uint8_t marker_peak_count;
    bool marker_left_seen;
    bool marker_center_seen;
    bool marker_right_seen;
    bool marker_level;
    bool marker_event_pulse;
    bool marker_latched;
    bool marker_rearmed;
    uint8_t marker_event_count;
    uint32_t marker_event_distance_mm;
    bool finish_approach;
    bool a_search_active;
    bool a_marker_valid;
    uint32_t a_search_enable_mm;
    uint32_t a_search_soft_end_mm;
    uint32_t a_search_hard_end_mm;
    uint32_t ab_target_mm;
    uint32_t ab_time_ms;
    bool ab_passed;
    uint32_t key2_distance_target_mm;
    uint32_t key2_distance_remaining_mm;
    bool key2_stop_triggered;
    bool key2_b_cross_latched;
    uint32_t key2_b_cross_distance_mm;
    uint32_t key2_b_cross_ms;
    bool key2_post_b_pass_active;
    uint32_t key2_post_b_pass_target_mm;
    uint32_t key2_post_b_pass_travel_mm;
    uint32_t key2_post_b_pass_remaining_mm;
    uint32_t key2_final_stop_distance_mm;
    uint32_t key2_final_stop_ms;
    uint32_t key2_bc_mid_target_distance_mm;
    uint16_t key2_bc_progress_permille;
    uint32_t key2_bc_mid_remaining_mm;
    bool key2_bc_mid_decel_active;
    bool key3_a_marker_detected;
    uint32_t key3_marker_distance_mm;
    uint32_t key3_stop_target_mm;
    uint32_t key3_post_a_remaining_mm;
    bool key3_a_cross_latched;
    uint32_t key3_a_cross_distance_mm;
    uint32_t key3_a_cross_ms;
    bool key3_post_a_pass_active;
    uint32_t key3_post_a_pass_target_mm;
    uint32_t key3_post_a_pass_travel_mm;
    uint32_t key3_post_a_pass_remaining_mm;
    uint32_t key3_final_stop_distance_mm;
    uint32_t key3_final_stop_ms;
    uint32_t key3_ab_mid_target_mm;
    uint32_t key3_ab_mid_remaining_mm;
    bool key3_ab_mid_decel_active;
    bool key3_post_a_speed_transition_active;
    int32_t key3_post_a_entry_target_mm_s;
    int32_t key3_post_a_entry_actual_mm_s;
    int32_t key3_post_a_request_speed_mm_s;
    int32_t key3_post_a_slewed_speed_mm_s;
    int32_t key3_post_a_speed_delta_per_tick;
    bool key3_post_a_accel_limit_active;
    bool key3_post_a_curve_ff_blend_active;
    uint32_t key3_post_a_curve_ff_blend_remaining_ms;
    int32_t post_pass_speed_target_mm_s;
    uint32_t post_pass_timeout_remaining_ms;
    bool post_pass_timeout;
    bool post_pass_encoder_stall;
    stable_start_state_t stable_start_state;
    uint32_t stable_start_line_confirm_ms;
    int32_t stable_start_steer_limit_mm_s;
    uint16_t stable_start_steer_scale_permille;
    int32_t stable_start_sync_error_mm_s;
    int32_t stable_start_sync_corr_mm_s;
    bool stable_start_min_wheel_applied;
    bool stable_start_complete;
    bool key3_odom_fallback_active;
    uint32_t key1_predicted_a_marker_mm;
    uint32_t key1_brake_trigger_mm;
    finish_stop_state_t finish_stop_state;
    uint32_t finish_hold_ms;
    uint32_t finish_hold_remaining_ms;
    bool lap_time_latched;
    bool motor_zero_confirmed;
    uint32_t finish_marker_mm;
    uint32_t finish_stop_target_mm;
    uint32_t finish_brake_trigger_mm;
    uint32_t finish_distance_remaining_mm;
    bool finish_braking;
    int32_t stop_position_compensation_mm;
    key1_finish_state_t key1_finish_state;
    bool key1_marker_search_active;
    bool key1_marker_candidate_active;
    uint32_t key1_marker_candidate_ms;
    uint32_t key1_marker_candidate_travel_mm;
    uint8_t key1_marker_peak_count;
    bool key1_marker_span_valid;
    bool key1_marker_distance_gate_ok;
    bool key1_marker_strong_confirm;
    key1_marker_class_t key1_marker_class;
    uint32_t key1_marker_required_confirm_ms;
    bool key1_a_marker_confirmed;
    key1_stop_source_t key1_stop_source;
    uint32_t key1_confirmed_marker_mm;
    uint32_t key1_marker_to_stop_offset_mm;
    uint32_t key1_actual_stop_target_mm;
    bool key1_stop_immediate_after_confirm;
    bool key1_marker_crawl_active;
    int32_t key1_marker_crawl_speed_mm_s;
    key1_finish_speed_state_t key1_finish_speed_state;
    int32_t key1_finish_request_speed_mm_s;
    int32_t key1_finish_actual_speed_mm_s;
    int32_t key1_crawl_pi_l;
    int32_t key1_crawl_pi_r;
    bool key1_crawl_pi_clamp_active;
    bool key1_crawl_stall_active;
    uint32_t key1_crawl_stall_ms;
    bool key1_crawl_breakaway_active;
    int32_t key1_crawl_pwm_ff_min;
    int32_t key2_ab_normal_speed_mm_s;
    int32_t key2_pwm_max_effective;
    bool key2_pwm_limit_active;
    bool steer_response_ok;
    bool steer_polarity_fault;
    int32_t steer_sign_applied;
    int32_t steer_error_magnitude_before;
    int32_t steer_error_magnitude_after;
    uint32_t key1_required_avg_speed_mm_s;
    int32_t key1_measured_max_left_speed_mm_s;
    int32_t key1_measured_max_right_speed_mm_s;
    int32_t key1_measured_max_center_speed_mm_s;
    bool key1_speed_capability_valid;
    bool key1_speed_capability_ok;
    int32_t encoder_diff_mm;
    bool encoder_diff_warn;
    bool ball_target_preserved;
    bool ball_feedback_available;
    int32_t ball_error_mm;
    bool ball_speed_limit_active;
    stop_reason_t stop_reason;
    uint16_t left_stall_ticks;
    uint16_t right_stall_ticks;
    uint32_t imu_read_errors;
    uint32_t sensor_warmup_remaining_ms;
    uint32_t control_ticks;
} line_follower_status_t;

void control_loop_init(bool power_recovery_active);
void control_loop_isr(void);
void control_loop_get_status(line_follower_status_t *status);
bool control_loop_take_telemetry_due(void);
bool control_loop_take_imu_sample_due(void);
void control_loop_set_imu_sample(int32_t gyro_z_mdps, bool calibrated);
void control_loop_invalidate_imu_sample(void);
bool control_loop_request_start(void);
void control_loop_request_stop(void);
void control_loop_request_diagnostic_stop(void);
bool control_loop_try_enter_diagnostic(void);
void control_loop_exit_diagnostic(void);
bool control_loop_diagnostic_interlocked(void);
bool control_loop_set_speed_scale_q10(uint16_t scale_q10);
void control_loop_end_power_recovery(void);
bool control_loop_power_recovery_active(void);

#endif
