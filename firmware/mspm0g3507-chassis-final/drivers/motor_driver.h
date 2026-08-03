#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <stdbool.h>
#include <stdint.h>

void motor_driver_init(void);
void motor_driver_enable(bool enable);
void motor_driver_stop(void);
void motor_driver_brake(void);
void motor_driver_emergency_stop(void);
void motor_driver_set_left_pwm(int32_t signed_pwm);
void motor_driver_set_right_pwm(int32_t signed_pwm);
void motor_driver_set_pwm(int32_t left_pwm, int32_t right_pwm);
bool motor_driver_is_enabled(void);
int32_t motor_driver_get_left_pwm(void);
int32_t motor_driver_get_right_pwm(void);

#endif
