b#include "control/motion_controller.h"

#include "common/math_utils.h"
#include "config/robot_config.h"
#include "control/speed_pi.h"
#include "drivers/motor_driver.h"

static speed_pi_t s_left_pi;
static speed_pi_t s_right_pi;
static bool s_running;
static int32_t s_left_ramped_q8;
static int32_t s_right_ramped_q8;
static int32_t s_left_applied_pwm;
static int32_t s_right_applied_pwm;

static int32_t abs_target(int32_t value)
{
    return (value < 0) ? -value : value;
}

static int32_t ramp_target(int32_t current, int32_t target)
{
    int32_t step = TARGET_ACCEL_STEP_Q8;
    int32_t delta = target - current;
    bool braking = (current != 0) &&
        ((target == 0) || ((current > 0) != (target > 0)) ||
         (abs_target(target) < abs_target(current)));
    if (braking) {
        step = TARGET_BRAKE_STEP_Q8;
    }
    if (delta > step) {
        delta = step;
    } else if (delta < -step) {
        delta = -step;
    }
    return current + delta;
}

static int32_t slew_pwm(int32_t current, int32_t target)
{
    int32_t step = MOTOR_PWM_SLEW_STEP_TICKS;
    int32_t delta = target - current;
    bool braking = (current != 0) &&
        (((current > 0) != (target > 0)) ||
         (abs_target(target) < abs_target(current)));

    if (braking) {
        step = MOTOR_PWM_BRAKE_SLEW_STEP_TICKS;
    }
    if (delta > step) {
        delta = step;
    } else if (delta < -step) {
        delta = -step;
    }
    return current + delta;
}

static int32_t add_feedforward(int32_t pwm, int32_t target,
                               int32_t static_feedforward,
                               int32_t pwm_per_count)
{
    int32_t feedforward = static_feedforward +
        (abs_target(target) * pwm_per_count) / SPEED_Q_ONE;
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
                  -SPEED_PI_CORRECTION_LIMIT_TICKS,
                  SPEED_PI_CORRECTION_LIMIT_TICKS);
    speed_pi_init(&s_right_pi, RIGHT_SPEED_KP, RIGHT_SPEED_KI, SPEED_PI_SCALE,
                  -SPEED_PI_CORRECTION_LIMIT_TICKS,
                  SPEED_PI_CORRECTION_LIMIT_TICKS);
    s_left_pi.integral_min = -SPEED_PI_INTEGRAL_LIMIT;
    s_left_pi.integral_max = SPEED_PI_INTEGRAL_LIMIT;
    s_right_pi.integral_min = -SPEED_PI_INTEGRAL_LIMIT;
    s_right_pi.integral_max = SPEED_PI_INTEGRAL_LIMIT;
    s_left_ramped_q8 = 0;
    s_right_ramped_q8 = 0;
    s_left_applied_pwm = 0;
    s_right_applied_pwm = 0;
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
    s_left_ramped_q8 = 0;
    s_right_ramped_q8 = 0;
    s_left_applied_pwm = 0;
    s_right_applied_pwm = 0;
    motor_driver_emergency_stop();
}

void motion_controller_reset(void)
{
    speed_pi_reset(&s_left_pi);
    speed_pi_reset(&s_right_pi);
    s_left_ramped_q8 = 0;
    s_right_ramped_q8 = 0;
    s_left_applied_pwm = 0;
    s_right_applied_pwm = 0;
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

    s_left_ramped_q8 = ramp_target(s_left_ramped_q8, left_target_q8);
    s_right_ramped_q8 = ramp_target(s_right_ramped_q8, right_target_q8);

#if (ENABLE_SPEED_CLOSED_LOOP != 0)
    /*
     * A hard-corner inner wheel is commanded to an exact zero. Clear the
     * previously learned cruise integral so payload feed torque cannot keep
     * pushing that wheel through the corner; proportional feedback then
     * supplies immediate active braking from measured wheel speed.
     */
    if (s_left_ramped_q8 == 0) {
        speed_pi_reset(&s_left_pi);
    }
    if (s_right_ramped_q8 == 0) {
        speed_pi_reset(&s_right_pi);
    }
    left_pwm = speed_pi_update(&s_left_pi, s_left_ramped_q8, left_measured_q8);
    right_pwm = speed_pi_update(&s_right_pi, s_right_ramped_q8, right_measured_q8);
    left_pwm = add_feedforward(left_pwm, s_left_ramped_q8,
                               LEFT_PWM_STATIC_FEEDFORWARD,
                               LEFT_PWM_PER_COUNT);
    right_pwm = add_feedforward(right_pwm, s_right_ramped_q8,
                                RIGHT_PWM_STATIC_FEEDFORWARD,
                                RIGHT_PWM_PER_COUNT);
#else
    left_pwm = s_left_ramped_q8;
    right_pwm = s_right_ramped_q8;
#endif
    s_left_applied_pwm = slew_pwm(s_left_applied_pwm, left_pwm);
    s_right_applied_pwm = slew_pwm(s_right_applied_pwm, right_pwm);
    motor_driver_set_pwm(s_left_applied_pwm, s_right_applied_pwm);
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
