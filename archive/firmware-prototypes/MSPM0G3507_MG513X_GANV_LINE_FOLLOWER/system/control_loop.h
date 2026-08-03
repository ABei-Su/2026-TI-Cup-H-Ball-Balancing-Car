#ifndef LINE_FOLLOWER_CONTROL_LOOP_H
#define LINE_FOLLOWER_CONTROL_LOOP_H

#include <stdbool.h>
#include <stdint.h>

#include <control/line_controller.h>

typedef struct {
    bool running;
    bool safety_stop;
    bool direction_check_active;
    bool left_direction_fault;
    bool right_direction_fault;
    bool imu_fresh;
    bool imu_bias_ready;
    bool imu_used;
    uint8_t sensor_high_mask;
    uint8_t sensor_black_mask;
    uint8_t sensor_active_count;
    line_mode_t line_mode;
    int32_t line_position;
    int32_t line_error;
    int32_t line_derivative;
    int32_t command_linear_mm_s;
    int32_t command_angular_mrad_s;
    int32_t left_target_q8;
    int32_t right_target_q8;
    int32_t left_measured_q8;
    int32_t right_measured_q8;
    int32_t left_pwm;
    int32_t right_pwm;
    int32_t desired_yaw_rate_mrad_s;
    int32_t measured_yaw_rate_mrad_s;
    int32_t heading_error_mrad;
    int32_t yaw_correction_mm_s;
    int32_t yaw_mrad;
    int32_t corner_yaw_mrad;
    uint16_t line_lost_ticks;
    uint32_t imu_read_errors;
    uint32_t control_ticks;
} line_follower_status_t;

void control_loop_init(void);
void control_loop_isr(void);
void control_loop_get_status(line_follower_status_t *status);
bool control_loop_take_telemetry_due(void);
void control_loop_request_start(void);
void control_loop_request_stop(void);

#endif
