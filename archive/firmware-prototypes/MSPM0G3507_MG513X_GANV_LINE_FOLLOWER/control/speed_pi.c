#include "control/speed_pi.h"

#include <limits.h>

static int32_t clamp_i64_to_i32(int64_t value, int32_t minimum, int32_t maximum)
{
    if (value < (int64_t)minimum) {
        return minimum;
    }
    if (value > (int64_t)maximum) {
        return maximum;
    }
    return (int32_t)value;
}

void speed_pi_init(speed_pi_t *controller, int32_t kp, int32_t ki, int32_t scale,
                   int32_t output_min, int32_t output_max)
{
    controller->kp = kp;
    controller->ki = ki;
    controller->scale = (scale > 0) ? scale : 1;
    controller->output_min = output_min;
    controller->output_max = output_max;
    controller->integral_min = INT32_MIN;
    controller->integral_max = INT32_MAX;
    speed_pi_reset(controller);
}

void speed_pi_reset(speed_pi_t *controller)
{
    controller->integral = 0;
    controller->output = 0;
}

int32_t speed_pi_update(speed_pi_t *controller, int32_t target_speed,
                        int32_t measured_speed)
{
    int32_t error = target_speed - measured_speed;
    int64_t candidate_integral = (int64_t)controller->integral +
                                 ((int64_t)controller->ki * error);
    int32_t limited_integral = clamp_i64_to_i32(candidate_integral,
                                                controller->integral_min,
                                                controller->integral_max);
    int64_t numerator = ((int64_t)controller->kp * error) + limited_integral;
    int64_t candidate_output = numerator / controller->scale;

    if (((candidate_output > controller->output_max) && (error > 0)) ||
        ((candidate_output < controller->output_min) && (error < 0))) {
        numerator = ((int64_t)controller->kp * error) + controller->integral;
        candidate_output = numerator / controller->scale;
    } else {
        controller->integral = limited_integral;
    }

    controller->output = clamp_i64_to_i32(candidate_output,
                                          controller->output_min,
                                          controller->output_max);
    return controller->output;
}
