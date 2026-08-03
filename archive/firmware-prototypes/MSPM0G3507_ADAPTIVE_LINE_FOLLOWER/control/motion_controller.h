#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

void motion_controller_init(void);
void motion_controller_start(void);
void motion_controller_stop(void);
void motion_controller_reset(void);
void motion_controller_update(int32_t left_target_q8, int32_t right_target_q8,
                              int32_t left_measured_q8, int32_t right_measured_q8);
void motion_controller_set_open_loop(int32_t left_pwm, int32_t right_pwm);
bool motion_controller_is_running(void);

#endif
