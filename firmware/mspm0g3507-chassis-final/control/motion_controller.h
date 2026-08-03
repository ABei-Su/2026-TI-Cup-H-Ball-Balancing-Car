#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include <control/run_profile.h>

typedef enum {
    MOTION_CONTROL_STOP = 0,
    MOTION_CONTROL_STARTUP_ACQUIRE,
    MOTION_CONTROL_STARTUP_TRACK,
    MOTION_CONTROL_TRACK,
    MOTION_CONTROL_LOST_RECOVERY,
    MOTION_CONTROL_FINISH_REACQUIRE
} motion_control_mode_t;

typedef struct {
    motion_control_mode_t mode;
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
    int32_t left_target_mm_s;
    int32_t right_target_mm_s;
    int32_t left_measured_mm_s;
    int32_t right_measured_mm_s;
    int32_t left_speed_error_mm_s;
    int32_t right_speed_error_mm_s;
    int32_t left_pwm_feedforward;
    int32_t right_pwm_feedforward;
    int32_t left_pwm_pi;
    int32_t right_pwm_pi;
    bool left_speed_saturated;
    bool right_speed_saturated;
    bool key1_crawl_pi_clamp_active;
    bool key1_crawl_stall_active;
    uint32_t key1_crawl_stall_ms;
    bool key1_crawl_breakaway_active;
    int32_t key1_crawl_pwm_ff_min;
} motion_control_status_t;

void motion_controller_init(void);
void motion_controller_start(void);
void motion_controller_stop(void);
void motion_controller_emergency_stop(void);
void motion_controller_reset(void);
void motion_controller_set_gentle_start(bool enabled);
void motion_controller_update(int32_t left_target_mm_s,
                              int32_t right_target_mm_s,
                              int32_t left_measured_mm_s,
                              int32_t right_measured_mm_s,
                              uint32_t run_time_ms,
                              bool lost_recovery,
                              bool finish_reacquire,
                              run_profile_t profile,
                              bool startup_acquire,
                              bool key1_finish_low_speed,
                              bool line_valid);
void motion_controller_set_open_loop(int32_t left_pwm, int32_t right_pwm);
bool motion_controller_is_running(void);
void motion_controller_get_status(motion_control_status_t *status);

#endif
