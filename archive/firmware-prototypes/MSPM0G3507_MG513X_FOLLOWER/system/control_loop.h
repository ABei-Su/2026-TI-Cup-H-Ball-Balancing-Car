#ifndef FOLLOWER_CONTROL_LOOP_H
#define FOLLOWER_CONTROL_LOOP_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool running;
    bool link_fresh;
    bool buffering;
    bool emergency_stop;
    bool direction_check_active;
    bool left_direction_fault;
    bool right_direction_fault;
    bool imu_fresh;
    bool imu_bias_ready;
    bool imu_used;
    int8_t imu_sign;
    int32_t left_target_q8;
    int32_t right_target_q8;
    int32_t left_measured_q8;
    int32_t right_measured_q8;
    int32_t received_linear_mm_s;
    int32_t received_angular_mrad_s;
    int32_t command_linear_mm_s;
    int32_t command_angular_mrad_s;
    int32_t left_pwm;
    int32_t right_pwm;
    int32_t desired_yaw_rate_mrad_s;
    int32_t measured_yaw_rate_mrad_s;
    int32_t heading_error_mrad;
    int32_t yaw_correction_mm_s;
    int32_t imu_bias_mrad_s;
    uint32_t imu_read_errors;
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint32_t sequence_gaps;
    uint32_t rx_overflows;
    uint16_t queued_frames;
    uint32_t control_ticks;
} follower_status_t;

void control_loop_init(void);
void control_loop_isr(void);
void control_loop_get_status(follower_status_t *status);
bool control_loop_take_telemetry_due(void);

#endif
