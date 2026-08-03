#include "drivers/motor_driver.h"

#include "common/math_utils.h"
#include "config/robot_config.h"
#include "ti_msp_dl_config.h"

static bool s_enabled;
static bool s_output_awake;
static int32_t s_left_pwm;
static int32_t s_right_pwm;
static int8_t s_left_direction;
static int8_t s_right_direction;

static int8_t direction_code(int32_t signed_pwm)
{
    if (signed_pwm > 0) {
        return 1;
    }
    if (signed_pwm < 0) {
        return -1;
    }
    return 0;
}

static void set_direction(uint32_t pin1, uint32_t pin2, int32_t signed_pwm)
{
    if (signed_pwm > 0) {
        DL_GPIO_setPins(MOTOR_GPIO_PORT, pin1);
        DL_GPIO_clearPins(MOTOR_GPIO_PORT, pin2);
    } else if (signed_pwm < 0) {
        DL_GPIO_clearPins(MOTOR_GPIO_PORT, pin1);
        DL_GPIO_setPins(MOTOR_GPIO_PORT, pin2);
    } else {
        DL_GPIO_clearPins(MOTOR_GPIO_PORT, pin1 | pin2);
    }
}

/*
 * This exact TIMA1/PB2/PB3 hardware has now been verified from loaded-wheel
 * encoder data: compare=0 is 0% duty and increasing compare increases duty.
 * Do not invert this value. With the inverted mapping, a displayed command
 * of 106 produced LM/RM near 4000 Q8, proving the physical duty was near full.
 */
static uint32_t pwm_compare_from_command(int32_t signed_pwm)
{
    int32_t limited = clamp_i32(signed_pwm, -(int32_t)MOTOR_PWM_MAX_TICKS,
                                (int32_t)MOTOR_PWM_MAX_TICKS);
    return (uint32_t)((limited < 0) ? -limited : limited);
}

static void write_pwm_off(void)
{
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, 0U,
                                    GPIO_MOTOR_PWM_C0_IDX);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, 0U,
                                    GPIO_MOTOR_PWM_C1_IDX);
}

static void write_pwm(int32_t left_pwm, int32_t right_pwm)
{
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST,
                                    pwm_compare_from_command(left_pwm),
                                    GPIO_MOTOR_PWM_C0_IDX);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST,
                                    pwm_compare_from_command(right_pwm),
                                    GPIO_MOTOR_PWM_C1_IDX);
}

void motor_driver_init(void)
{
    s_enabled = false;
    s_output_awake = false;
    s_left_pwm = 0;
    s_right_pwm = 0;
    s_left_direction = 0;
    s_right_direction = 0;

    /* Disable the H-bridge before touching PWM or direction signals. */
    DL_GPIO_clearPins(MOTOR_GPIO_PORT, MOTOR_GPIO_STBY_PIN);
    write_pwm_off();
    DL_GPIO_clearPins(MOTOR_GPIO_PORT,
                      MOTOR_GPIO_AIN1_PIN | MOTOR_GPIO_AIN2_PIN |
                      MOTOR_GPIO_BIN1_PIN | MOTOR_GPIO_BIN2_PIN);
}

void motor_driver_enable(bool enable)
{
    if (!enable) {
        motor_driver_emergency_stop();
        return;
    }

    /* Arm only. STBY remains LOW until the first complete motor command has
     * been installed, preventing a direction/PWM startup transient. */
    DL_GPIO_clearPins(MOTOR_GPIO_PORT, MOTOR_GPIO_STBY_PIN);
    write_pwm_off();
    DL_GPIO_clearPins(MOTOR_GPIO_PORT,
                      MOTOR_GPIO_AIN1_PIN | MOTOR_GPIO_AIN2_PIN |
                      MOTOR_GPIO_BIN1_PIN | MOTOR_GPIO_BIN2_PIN);
    s_left_pwm = 0;
    s_right_pwm = 0;
    s_left_direction = 0;
    s_right_direction = 0;
    s_output_awake = false;
    s_enabled = true;
}

void motor_driver_stop(void)
{
    /* Coast/standby stop is deliberately used during power diagnosis. A
     * TB6612 short brake can create another high-current transient. */
    DL_GPIO_clearPins(MOTOR_GPIO_PORT, MOTOR_GPIO_STBY_PIN);
    write_pwm_off();
    DL_GPIO_clearPins(MOTOR_GPIO_PORT,
                      MOTOR_GPIO_AIN1_PIN | MOTOR_GPIO_AIN2_PIN |
                      MOTOR_GPIO_BIN1_PIN | MOTOR_GPIO_BIN2_PIN);
    s_left_pwm = 0;
    s_right_pwm = 0;
    s_left_direction = 0;
    s_right_direction = 0;
    s_output_awake = false;
}

void motor_driver_brake(void)
{
    /* Power-safe coast stop for the present MG513X/TB6612 diagnosis build. */
    motor_driver_stop();
}

void motor_driver_emergency_stop(void)
{
    motor_driver_stop();
    s_enabled = false;
}

void motor_driver_set_pwm(int32_t left_pwm, int32_t right_pwm)
{
    int32_t left_logical = clamp_i32(left_pwm,
                                     -(int32_t)MOTOR_PWM_MAX_TICKS,
                                     (int32_t)MOTOR_PWM_MAX_TICKS);
    int32_t right_logical = clamp_i32(right_pwm,
                                      -(int32_t)MOTOR_PWM_MAX_TICKS,
                                      (int32_t)MOTOR_PWM_MAX_TICKS);
    int32_t left_electrical =
        (LEFT_MOTOR_REVERSED != 0) ? -left_logical : left_logical;
    int32_t right_electrical =
        (RIGHT_MOTOR_REVERSED != 0) ? -right_logical : right_logical;
    int8_t new_left_direction;
    int8_t new_right_direction;
    bool direction_changed;

    if (!s_enabled) {
        left_logical = 0;
        right_logical = 0;
        left_electrical = 0;
        right_electrical = 0;
    }

    if ((left_electrical == 0) && (right_electrical == 0)) {
        motor_driver_stop();
        return;
    }

    new_left_direction = direction_code(left_electrical);
    new_right_direction = direction_code(right_electrical);
    direction_changed =
        (new_left_direction != s_left_direction) ||
        (new_right_direction != s_right_direction);

    if (!s_output_awake || direction_changed) {
        /* Install the entire next bridge state while the power stage sleeps. */
        DL_GPIO_clearPins(MOTOR_GPIO_PORT, MOTOR_GPIO_STBY_PIN);
        write_pwm_off();
        set_direction(MOTOR_GPIO_AIN1_PIN, MOTOR_GPIO_AIN2_PIN,
                      left_electrical);
        set_direction(MOTOR_GPIO_BIN1_PIN, MOTOR_GPIO_BIN2_PIN,
                      right_electrical);
        write_pwm(left_electrical, right_electrical);
        DL_GPIO_setPins(MOTOR_GPIO_PORT, MOTOR_GPIO_STBY_PIN);
        s_output_awake = true;
    } else {
        write_pwm(left_electrical, right_electrical);
    }

    s_left_pwm = left_logical;
    s_right_pwm = right_logical;
    s_left_direction = new_left_direction;
    s_right_direction = new_right_direction;
}

void motor_driver_set_left_pwm(int32_t signed_pwm)
{
    motor_driver_set_pwm(signed_pwm, s_right_pwm);
}

void motor_driver_set_right_pwm(int32_t signed_pwm)
{
    motor_driver_set_pwm(s_left_pwm, signed_pwm);
}

bool motor_driver_is_enabled(void)
{
    return s_enabled;
}

int32_t motor_driver_get_left_pwm(void)
{
    return s_left_pwm;
}

int32_t motor_driver_get_right_pwm(void)
{
    return s_right_pwm;
}
