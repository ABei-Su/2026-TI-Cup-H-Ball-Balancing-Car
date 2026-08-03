#ifndef LINE_CONTROLLER_H
#define LINE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "config/robot_types.h"
#include "drivers/line_sensor.h"

typedef struct {
    int32_t left_target;
    int32_t right_target;
    int32_t correction;
    line_state_t state;
    robot_fault_t fault;
} line_control_output_t;

void line_controller_init(void);
void line_controller_reset(void);
void line_controller_set_running(bool running);
line_control_output_t line_controller_update(const line_observation_t *observation,
                                             int32_t gyro_correction,
                                             int32_t gyro_z_mdps,
                                             bool gyro_angle_available,
                                             int32_t left_encoder_total,
                                             int32_t right_encoder_total);
bool line_controller_set_target_laps(uint8_t laps);
uint8_t line_controller_get_target_laps(void);
uint8_t line_controller_get_completed_laps(void);
bool line_controller_set_speed_level(uint8_t level);
uint8_t line_controller_get_speed_level(void);
uint8_t line_controller_get_corner_count(void);
uint32_t line_controller_get_total_corner_count(void);
uint32_t line_controller_get_intersection_count(void);
uint32_t line_controller_get_run_time_ms(void);
uint32_t line_controller_get_last_lap_ms(void);
int32_t line_controller_get_turn_angle_mdeg(void);
int32_t line_controller_get_observed_error(void);
int32_t line_controller_get_observed_rate(void);
int32_t line_controller_get_applied_gyro_correction(void);

#endif
