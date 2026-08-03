#ifndef RUN_PROFILE_H
#define RUN_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    H_TASK_NONE = 0,
    H_TASK_KEY1_FAST_LAP_STOP_A,
    H_TASK_KEY2_STABLE_AB,
    H_TASK_KEY3_STABLE_FULL_LAP
} h_task_mode_t;

typedef enum {
    RUN_PROFILE_NORMAL = 0,
    RUN_PROFILE_KEY1_FAST_LAP_STOP_A,
    RUN_PROFILE_KEY2_STABLE_AB,
    RUN_PROFILE_KEY3_STABLE_FULL_LAP
} run_profile_t;

typedef struct {
    uint32_t target_time_ms;
    uint32_t warning_time_ms;
    uint32_t hard_timeout_ms;
    int16_t pwm_straight;
    int16_t pwm_gentle;
    int16_t pwm_medium;
    int16_t pwm_hard;
    int16_t err_center;
    int16_t err_gentle;
    int16_t err_medium;
    int16_t err_hard;
    int16_t corr_limit_center;
    int16_t corr_limit_gentle;
    int16_t corr_limit_medium;
    int16_t corr_limit_hard;
    uint32_t startup_ramp_ms;
    int16_t startup_pwm_limit;
    int16_t base_slew_up;
    int16_t base_slew_down;
    int16_t corr_slew;
    int16_t min_inner_pwm;
    int16_t approach_pwm;
    int16_t approach_corr_limit;
    bool stop_at_a;
    bool stop_at_b;
    bool precision_stop;
    bool stability_priority;
} h_motion_profile_t;

#endif
