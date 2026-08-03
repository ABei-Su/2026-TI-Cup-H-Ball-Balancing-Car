#ifndef CONTROL_LOOP_H
#define CONTROL_LOOP_H

#include <stdbool.h>
#include <stdint.h>

#include "config/robot_types.h"

void control_loop_init(void);
void control_loop_isr(void);
bool control_loop_start(void);
void control_loop_stop(void);
void control_loop_set_mode(robot_mode_t mode);
robot_mode_t control_loop_get_mode(void);
void control_loop_set_open_loop_pwm(int32_t left_pwm, int32_t right_pwm);
void control_loop_set_speed_targets(int32_t left_target_q8, int32_t right_target_q8);
void control_loop_set_gyro_sample(int32_t gyro_z_mdps, bool calibrated);
void control_loop_invalidate_gyro_sample(void);
void control_loop_set_gyro_enabled(bool enabled);
bool control_loop_get_gyro_enabled(void);
bool control_loop_set_gyro_divisor(int32_t divisor);
int32_t control_loop_get_gyro_divisor(void);
bool control_loop_set_target_laps(uint8_t laps);
uint8_t control_loop_get_target_laps(void);
uint8_t control_loop_get_completed_laps(void);
bool control_loop_set_line_speed_level(uint8_t level);
uint8_t control_loop_get_line_speed_level(void);
bool control_loop_get_snapshot(control_debug_snapshot_t *snapshot);
bool control_loop_take_debug_due(void);
bool control_loop_take_imu_sample_due(void);
bool control_loop_take_car_link_due(void);

#endif
