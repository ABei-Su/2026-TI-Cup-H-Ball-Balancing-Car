#ifndef SPEED_PI_H
#define SPEED_PI_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t kp;
    int32_t ki;
    int32_t scale;
    int32_t integral;
    int32_t output;
    int32_t output_min;
    int32_t output_max;
    int32_t integral_min;
    int32_t integral_max;
    bool saturated;
} speed_pi_t;

void speed_pi_init(speed_pi_t *controller, int32_t kp, int32_t ki, int32_t scale,
                   int32_t output_min, int32_t output_max);
void speed_pi_reset(speed_pi_t *controller);
bool speed_pi_clamp_negative_output(speed_pi_t *controller,
                                    int32_t negative_limit);
int32_t speed_pi_update(speed_pi_t *controller, int32_t target_speed,
                        int32_t measured_speed);

#endif
