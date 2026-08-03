#include "drivers/motor_driver.h"

#include "common/math_utils.h"
#include "config/robot_config.h"
#include "ti_msp_dl_config.h"

static bool s_enabled;
static int32_t s_left_pwm;
static int32_t s_right_pwm;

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

static uint32_t pwm_magnitude(int32_t signed_pwm)
{
    int32_t limited = clamp_i32(signed_pwm, -(int32_t)MOTOR_PWM_MAX_TICKS,
                                (int32_t)MOTOR_PWM_MAX_TICKS);
    return (uint32_t)((limited < 0) ? -limited : limited);
}

void motor_driver_init(void)
{
    s_enabled = false;
    s_left_pwm = 0;
    s_right_pwm = 0;
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, 0U, GPIO_MOTOR_PWM_C0_IDX);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, 0U, GPIO_MOTOR_PWM_C1_IDX);
    DL_GPIO_clearPins(MOTOR_GPIO_PORT, MOTOR_GPIO_AIN1_PIN | MOTOR_GPIO_AIN2_PIN |
                      MOTOR_GPIO_BIN1_PIN | MOTOR_GPIO_BIN2_PIN | MOTOR_GPIO_STBY_PIN);
}

void motor_driver_enable(bool enable)
{
    if (enable) {
        motor_driver_stop();
        DL_GPIO_setPins(MOTOR_GPIO_PORT, MOTOR_GPIO_STBY_PIN);
        s_enabled = true;
    } else {
        motor_driver_emergency_stop();
    }
}

void motor_driver_stop(void)
{
    s_left_pwm = 0;
    s_right_pwm = 0;
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, 0U, GPIO_MOTOR_PWM_C0_IDX);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, 0U, GPIO_MOTOR_PWM_C1_IDX);
    DL_GPIO_clearPins(MOTOR_GPIO_PORT, MOTOR_GPIO_AIN1_PIN | MOTOR_GPIO_AIN2_PIN |
                      MOTOR_GPIO_BIN1_PIN | MOTOR_GPIO_BIN2_PIN);
}

void motor_driver_emergency_stop(void)
{
    motor_driver_stop();
    DL_GPIO_clearPins(MOTOR_GPIO_PORT, MOTOR_GPIO_STBY_PIN);
    s_enabled = false;
}

void motor_driver_set_left_pwm(int32_t signed_pwm)
{
    int32_t logical = clamp_i32(signed_pwm, -(int32_t)MOTOR_PWM_MAX_TICKS,
                                (int32_t)MOTOR_PWM_MAX_TICKS);
    int32_t electrical = (LEFT_MOTOR_REVERSED != 0) ? -logical : logical;
    if (!s_enabled) {
        logical = 0;
        electrical = 0;
    }
    set_direction(MOTOR_GPIO_AIN1_PIN, MOTOR_GPIO_AIN2_PIN, electrical);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, pwm_magnitude(electrical),
                                    GPIO_MOTOR_PWM_C0_IDX);
    s_left_pwm = logical;
}

void motor_driver_set_right_pwm(int32_t signed_pwm)
{
    int32_t logical = clamp_i32(signed_pwm, -(int32_t)MOTOR_PWM_MAX_TICKS,
                                (int32_t)MOTOR_PWM_MAX_TICKS);
    int32_t electrical = (RIGHT_MOTOR_REVERSED != 0) ? -logical : logical;
    if (!s_enabled) {
        logical = 0;
        electrical = 0;
    }
    set_direction(MOTOR_GPIO_BIN1_PIN, MOTOR_GPIO_BIN2_PIN, electrical);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, pwm_magnitude(electrical),
                                    GPIO_MOTOR_PWM_C1_IDX);
    s_right_pwm = logical;
}

void motor_driver_set_pwm(int32_t left_pwm, int32_t right_pwm)
{
    motor_driver_set_left_pwm(left_pwm);
    motor_driver_set_right_pwm(right_pwm);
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
