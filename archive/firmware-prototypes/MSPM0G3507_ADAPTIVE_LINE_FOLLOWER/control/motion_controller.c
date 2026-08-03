#include "control/motion_controller.h"

#include "common/math_utils.h"
#include "config/robot_config.h"
#include "control/speed_pi.h"
#include "drivers/motor_driver.h"

static speed_pi_t s_left_pi;
static speed_pi_t s_right_pi;
static bool s_running;

static int32_t add_feedforward(int32_t pwm, int32_t target, int32_t feedforward)
{
    if (target > 0) {
        pwm += feedforward;
    } else if (target < 0) {
        pwm -= feedforward + MOTOR_REVERSE_PWM_FEEDFORWARD;
    }
    return clamp_i32(pwm, -(int32_t)MOTOR_PWM_MAX_TICKS,
                     (int32_t)MOTOR_PWM_MAX_TICKS);
}

void motion_controller_init(void)
{
    speed_pi_init(&s_left_pi, LEFT_SPEED_KP, LEFT_SPEED_KI, SPEED_PI_SCALE,
                  -(int32_t)MOTOR_PWM_MAX_TICKS, (int32_t)MOTOR_PWM_MAX_TICKS);
    speed_pi_init(&s_right_pi, RIGHT_SPEED_KP, RIGHT_SPEED_KI, SPEED_PI_SCALE,
                  -(int32_t)MOTOR_PWM_MAX_TICKS, (int32_t)MOTOR_PWM_MAX_TICKS);
    s_left_pi.integral_min = -SPEED_PI_INTEGRAL_LIMIT;
    s_left_pi.integral_max = SPEED_PI_INTEGRAL_LIMIT;
    s_right_pi.integral_min = -SPEED_PI_INTEGRAL_LIMIT;
    s_right_pi.integral_max = SPEED_PI_INTEGRAL_LIMIT;
    s_running = false;
}

void motion_controller_start(void)
{
    motion_controller_reset();
    motor_driver_enable(true);
    s_running = true;
}

void motion_controller_stop(void)
{
    s_running = false;
    speed_pi_reset(&s_left_pi);
    speed_pi_reset(&s_right_pi);
    motor_driver_emergency_stop();
}

void motion_controller_reset(void)
{
    speed_pi_reset(&s_left_pi);
    speed_pi_reset(&s_right_pi);
    motor_driver_stop();
}

void motion_controller_update(int32_t left_target_q8, int32_t right_target_q8,
                              int32_t left_measured_q8, int32_t right_measured_q8)
{
    int32_t left_pwm;
    int32_t right_pwm;
    if (!s_running) {
        motor_driver_emergency_stop();
        return;
    }

#if (ENABLE_SPEED_CLOSED_LOOP != 0)
    /*
     * A hard-corner inner wheel is commanded to an exact zero. Clear the
     * previously learned cruise integral so payload feed torque cannot keep
     * pushing that wheel through the corner; proportional feedback then
     * supplies immediate active braking from measured wheel speed.
     */
    if (left_target_q8 == 0) {
        speed_pi_reset(&s_left_pi);
    }
    if (right_target_q8 == 0) {
        speed_pi_reset(&s_right_pi);
    }
    left_pwm = speed_pi_update(&s_left_pi, left_target_q8, left_measured_q8);
    right_pwm = speed_pi_update(&s_right_pi, right_target_q8, right_measured_q8);
    left_pwm = add_feedforward(left_pwm, left_target_q8, LEFT_PWM_FEEDFORWARD);
    right_pwm = add_feedforward(right_pwm, right_target_q8, RIGHT_PWM_FEEDFORWARD);
#else
    left_pwm = left_target_q8;
    right_pwm = right_target_q8;
#endif
    motor_driver_set_pwm(left_pwm, right_pwm);
}

void motion_controller_set_open_loop(int32_t left_pwm, int32_t right_pwm)
{
    if (!s_running) {
        motor_driver_emergency_stop();
        return;
    }
    motor_driver_set_pwm(clamp_i32(left_pwm, -(int32_t)MOTOR_OPEN_LOOP_LIMIT_TICKS,
                                   (int32_t)MOTOR_OPEN_LOOP_LIMIT_TICKS),
                         clamp_i32(right_pwm, -(int32_t)MOTOR_OPEN_LOOP_LIMIT_TICKS,
                                   (int32_t)MOTOR_OPEN_LOOP_LIMIT_TICKS));
}

bool motion_controller_is_running(void)
{
    return s_running;
}
