#include <control/motion_controller.h>

#include <common/math_utils.h>
#include <config/robot_config.h>
#include <control/speed_pi.h>
#include <drivers/motor_driver.h>

#include <limits.h>

static speed_pi_t s_left_pi;
static speed_pi_t s_right_pi;
static bool s_running;
static bool s_gentle_start;
static int32_t s_left_applied_pwm;
static int32_t s_right_applied_pwm;
static motion_control_status_t s_status;
static uint16_t s_key1_crawl_stall_ticks;
static uint16_t s_key1_crawl_breakaway_ticks;
static bool s_key1_crawl_breakaway_used;

static void reset_key1_crawl_assist(void)
{
    s_key1_crawl_stall_ticks = 0U;
    s_key1_crawl_breakaway_ticks = 0U;
    s_key1_crawl_breakaway_used = false;
}

static int32_t maximum_i32(int32_t left, int32_t right)
{
    return (left > right) ? left : right;
}

static int32_t minimum_i32(int32_t left, int32_t right)
{
    return (left < right) ? left : right;
}

static uint32_t startup_window_ms(run_profile_t profile)
{
    if (profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        return KEY1_STARTUP_RAMP_MS;
    }
    if (profile == RUN_PROFILE_KEY2_STABLE_AB) {
        return KEY2_STARTUP_RAMP_MS;
    }
    if (profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) {
        return KEY3_STARTUP_RAMP_MS;
    }
    return STARTUP_PHASE_1_MS;
}

static int32_t speed_feedforward(int32_t target_mm_s,
                                 int32_t static_pwm,
                                 int32_t numerator,
                                 int32_t denominator,
                                 int32_t power_limit)
{
    int64_t pwm;

    if (target_mm_s <= 0) {
        return 0;
    }
    if (denominator <= 0) {
        denominator = 1;
    }
    pwm = (int64_t)target_mm_s * numerator;
    pwm /= denominator;
    pwm += static_pwm;
    return clamp_i32((int32_t)pwm, 0, power_limit);
}

static void configure_pi_output_limits(speed_pi_t *controller,
                                       int32_t feedforward_pwm,
                                       int32_t trim_pwm,
                                       int32_t power_limit)
{
    int32_t minimum = -feedforward_pwm - trim_pwm;
    int32_t maximum = power_limit - feedforward_pwm - trim_pwm;

    controller->output_min = maximum_i32(
        minimum, -SPEED_PI_CORRECTION_LIMIT_TICKS);
    controller->output_max = minimum_i32(
        maximum, SPEED_PI_CORRECTION_LIMIT_TICKS);
    if (controller->output_min > controller->output_max) {
        controller->output_min = controller->output_max;
    }
}

static void clear_motion_status(void)
{
    s_status.mode = MOTION_CONTROL_STOP;
    s_status.target_base_pwm = 0;
    s_status.base_pwm = 0;
    s_status.correction_raw_pwm = 0;
    s_status.correction_limit_pwm = 0;
    s_status.correction_output_pwm = 0;
    s_status.left_trim_pwm = 0;
    s_status.right_trim_pwm = 0;
    s_status.left_pre_limit_pwm = 0;
    s_status.right_pre_limit_pwm = 0;
    s_status.output_limit_pwm = 0;
    s_status.left_target_mm_s = 0;
    s_status.right_target_mm_s = 0;
    s_status.left_measured_mm_s = 0;
    s_status.right_measured_mm_s = 0;
    s_status.left_speed_error_mm_s = 0;
    s_status.right_speed_error_mm_s = 0;
    s_status.left_pwm_feedforward = 0;
    s_status.right_pwm_feedforward = 0;
    s_status.left_pwm_pi = 0;
    s_status.right_pwm_pi = 0;
    s_status.left_speed_saturated = false;
    s_status.right_speed_saturated = false;
    s_status.key1_crawl_pi_clamp_active = false;
    s_status.key1_crawl_stall_active = false;
    s_status.key1_crawl_stall_ms = 0U;
    s_status.key1_crawl_breakaway_active = false;
    s_status.key1_crawl_pwm_ff_min = 0;
}

void motion_controller_init(void)
{
    speed_pi_init(&s_left_pi, LEFT_SPEED_KP, LEFT_SPEED_KI,
                  SPEED_PI_SCALE,
                  -SPEED_PI_CORRECTION_LIMIT_TICKS,
                  SPEED_PI_CORRECTION_LIMIT_TICKS);
    speed_pi_init(&s_right_pi, RIGHT_SPEED_KP, RIGHT_SPEED_KI,
                  SPEED_PI_SCALE,
                  -SPEED_PI_CORRECTION_LIMIT_TICKS,
                  SPEED_PI_CORRECTION_LIMIT_TICKS);
    s_left_pi.integral_min = -SPEED_PI_INTEGRAL_LIMIT;
    s_left_pi.integral_max = SPEED_PI_INTEGRAL_LIMIT;
    s_right_pi.integral_min = -SPEED_PI_INTEGRAL_LIMIT;
    s_right_pi.integral_max = SPEED_PI_INTEGRAL_LIMIT;
    s_running = false;
    s_gentle_start = true;
    s_left_applied_pwm = 0;
    s_right_applied_pwm = 0;
    clear_motion_status();
    reset_key1_crawl_assist();
    motor_driver_init();
    motor_driver_emergency_stop();
}

void motion_controller_set_gentle_start(bool enabled)
{
    s_gentle_start = enabled;
}

void motion_controller_start(void)
{
    speed_pi_reset(&s_left_pi);
    speed_pi_reset(&s_right_pi);
    s_left_applied_pwm = 0;
    s_right_applied_pwm = 0;
    clear_motion_status();
    reset_key1_crawl_assist();
    s_running = true;
    motor_driver_enable(true);
    motor_driver_set_pwm(0, 0);
}

void motion_controller_stop(void)
{
    s_running = false;
    speed_pi_reset(&s_left_pi);
    speed_pi_reset(&s_right_pi);
    s_left_applied_pwm = 0;
    s_right_applied_pwm = 0;
    clear_motion_status();
    reset_key1_crawl_assist();
    motor_driver_stop();
}

void motion_controller_emergency_stop(void)
{
    s_running = false;
    speed_pi_reset(&s_left_pi);
    speed_pi_reset(&s_right_pi);
    s_left_applied_pwm = 0;
    s_right_applied_pwm = 0;
    clear_motion_status();
    reset_key1_crawl_assist();
    motor_driver_emergency_stop();
}

void motion_controller_reset(void)
{
    speed_pi_reset(&s_left_pi);
    speed_pi_reset(&s_right_pi);
    s_left_applied_pwm = 0;
    s_right_applied_pwm = 0;
    clear_motion_status();
    reset_key1_crawl_assist();
    if (s_running) {
        motor_driver_set_pwm(0, 0);
    }
}

void motion_controller_update(int32_t left_target_mm_s,
                              int32_t right_target_mm_s,
                              int32_t left_measured_mm_s,
                              int32_t right_measured_mm_s,
                              uint32_t run_time_ms,
                              bool lost_recovery,
                              bool finish_reacquire,
                              run_profile_t profile,
                              bool startup_acquire,
                              bool key1_finish_low_speed,
                              bool line_valid)
{
    int32_t power_limit;
    int32_t wheel_target_limit;
    int32_t trim;
    int32_t left_ff;
    int32_t right_ff;
    int32_t left_pi_output;
    int32_t right_pi_output;
    int32_t left_pre_limit;
    int32_t right_pre_limit;
    bool left_final_saturation;
    bool right_final_saturation;
    int32_t center_target_mm_s;
    int32_t center_measured_mm_s;
    bool crawl_pi_clamped = false;
    bool key1_crawl_context;

    if (!s_running) {
        motor_driver_emergency_stop();
        return;
    }
    wheel_target_limit =
        (profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) ?
        KEY1_WHEEL_TARGET_MAX_MM_S : WHEEL_TARGET_MAX_MM_S;
    left_target_mm_s = clamp_i32(
        left_target_mm_s, 0, wheel_target_limit);
    right_target_mm_s = clamp_i32(
        right_target_mm_s, 0, wheel_target_limit);
    if ((left_target_mm_s == 0) && (right_target_mm_s == 0)) {
        speed_pi_reset(&s_left_pi);
        speed_pi_reset(&s_right_pi);
        s_left_applied_pwm = 0;
        s_right_applied_pwm = 0;
        clear_motion_status();
        motor_driver_set_pwm(0, 0);
        return;
    }

    center_target_mm_s = (left_target_mm_s + right_target_mm_s) / 2;
    center_measured_mm_s = (left_measured_mm_s + right_measured_mm_s) / 2;
    key1_crawl_context =
        key1_finish_low_speed && line_valid &&
        (profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A);
    if (!key1_crawl_context) {
        reset_key1_crawl_assist();
    } else if (center_measured_mm_s >= KEY1_CRAWL_RECOVER_SPEED_MM_S) {
        reset_key1_crawl_assist();
    } else if ((center_target_mm_s >= KEY1_MARKER_CANDIDATE_SPEED_MM_S) &&
               (center_measured_mm_s < KEY1_CRAWL_STALL_SPEED_MM_S)) {
        if (s_key1_crawl_stall_ticks < UINT16_MAX) {
            s_key1_crawl_stall_ticks++;
        }
        if (!s_key1_crawl_breakaway_used &&
            (((uint32_t)s_key1_crawl_stall_ticks *
              (CONTROL_PERIOD_US / 1000U)) >=
             KEY1_CRAWL_STALL_CONFIRM_MS)) {
            s_key1_crawl_breakaway_ticks = (uint16_t)(
                KEY1_CRAWL_BREAKAWAY_HOLD_MS * 1000U /
                CONTROL_PERIOD_US);
            s_key1_crawl_breakaway_used = true;
            s_key1_crawl_stall_ticks = 0U;
        }
    } else {
        s_key1_crawl_stall_ticks = 0U;
    }

    power_limit = startup_acquire ? START_ACQUIRE_PWM_MAX :
        ((profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) ?
         KEY1_PWM_MAX_TICKS :
         ((profile == RUN_PROFILE_KEY3_STABLE_FULL_LAP) ?
          KEY3_PWM_MAX_TICKS :
          ((profile == RUN_PROFILE_KEY2_STABLE_AB) ?
           KEY2_PWM_MAX_TICKS : MOTOR_RUN_PWM_LIMIT_TICKS)));
    trim = lost_recovery ? 0 : MOTOR_STRAIGHT_TRIM_TICKS;
    if (profile == RUN_PROFILE_KEY1_FAST_LAP_STOP_A) {
        left_ff = speed_feedforward(
            left_target_mm_s, LEFT_PWM_STATIC_FEEDFORWARD,
            KEY1_LEFT_SPEED_FF_NUM, KEY1_LEFT_SPEED_FF_DEN,
            power_limit);
        right_ff = speed_feedforward(
            right_target_mm_s, RIGHT_PWM_STATIC_FEEDFORWARD,
            KEY1_RIGHT_SPEED_FF_NUM, KEY1_RIGHT_SPEED_FF_DEN,
            power_limit);
    } else {
        /* KEY2/KEY3冻结：继续使用原900/230前馈和900软件上限。 */
        left_ff = speed_feedforward(
            left_target_mm_s, LEFT_PWM_STATIC_FEEDFORWARD,
            LEFT_SPEED_FF_NUM, LEFT_SPEED_FF_DEN, power_limit);
        right_ff = speed_feedforward(
            right_target_mm_s, RIGHT_PWM_STATIC_FEEDFORWARD,
            RIGHT_SPEED_FF_NUM, RIGHT_SPEED_FF_DEN, power_limit);
    }
    if (key1_crawl_context &&
        (s_key1_crawl_breakaway_ticks > 0U)) {
        left_ff = maximum_i32(left_ff, KEY1_CRAWL_PWM_FF_MIN);
        right_ff = maximum_i32(right_ff, KEY1_CRAWL_PWM_FF_MIN);
    }

#if (ENABLE_SPEED_CLOSED_LOOP != 0)
    if (left_target_mm_s == 0) {
        speed_pi_reset(&s_left_pi);
        left_pi_output = 0;
    } else {
        configure_pi_output_limits(
            &s_left_pi, left_ff, trim, power_limit);
        s_left_pi.integral_min = key1_crawl_context ?
            -(KEY1_FINISH_PI_NEGATIVE_LIMIT_TICKS *
              SPEED_PI_SCALE) :
            -SPEED_PI_INTEGRAL_LIMIT;
        if (key1_crawl_context) {
            crawl_pi_clamped |= speed_pi_clamp_negative_output(
                &s_left_pi, KEY1_FINISH_PI_NEGATIVE_LIMIT_TICKS);
        }
        left_pi_output = speed_pi_update(
            &s_left_pi, left_target_mm_s, left_measured_mm_s);
    }
    if (right_target_mm_s == 0) {
        speed_pi_reset(&s_right_pi);
        right_pi_output = 0;
    } else {
        configure_pi_output_limits(
            &s_right_pi, right_ff, -trim, power_limit);
        s_right_pi.integral_min = key1_crawl_context ?
            -(KEY1_FINISH_PI_NEGATIVE_LIMIT_TICKS *
              SPEED_PI_SCALE) :
            -SPEED_PI_INTEGRAL_LIMIT;
        if (key1_crawl_context) {
            crawl_pi_clamped |= speed_pi_clamp_negative_output(
                &s_right_pi, KEY1_FINISH_PI_NEGATIVE_LIMIT_TICKS);
        }
        right_pi_output = speed_pi_update(
            &s_right_pi, right_target_mm_s, right_measured_mm_s);
    }
#else
    left_pi_output = 0;
    right_pi_output = 0;
#endif

    left_pre_limit = (left_target_mm_s == 0) ? 0 :
        left_ff + trim + left_pi_output;
    right_pre_limit = (right_target_mm_s == 0) ? 0 :
        right_ff - trim + right_pi_output;
    s_left_applied_pwm = clamp_i32(left_pre_limit, 0, power_limit);
    s_right_applied_pwm = clamp_i32(right_pre_limit, 0, power_limit);
    left_final_saturation =
        (left_pre_limit != s_left_applied_pwm) || s_left_pi.saturated;
    right_final_saturation =
        (right_pre_limit != s_right_applied_pwm) || s_right_pi.saturated;

    s_status.mode = startup_acquire ?
        MOTION_CONTROL_STARTUP_ACQUIRE :
        (finish_reacquire ? MOTION_CONTROL_FINISH_REACQUIRE :
         (lost_recovery ? MOTION_CONTROL_LOST_RECOVERY :
          ((s_gentle_start &&
            (run_time_ms < startup_window_ms(profile))) ?
           MOTION_CONTROL_STARTUP_TRACK : MOTION_CONTROL_TRACK)));
    s_status.target_base_pwm = (left_ff + right_ff) / 2;
    s_status.base_pwm =
        (s_left_applied_pwm + s_right_applied_pwm) / 2;
    s_status.correction_raw_pwm =
        (left_pi_output - right_pi_output) / 2;
    s_status.correction_limit_pwm =
        SPEED_PI_CORRECTION_LIMIT_TICKS;
    s_status.correction_output_pwm =
        (s_left_applied_pwm - s_right_applied_pwm) / 2;
    s_status.left_trim_pwm = trim;
    s_status.right_trim_pwm = -trim;
    s_status.left_pre_limit_pwm = left_pre_limit;
    s_status.right_pre_limit_pwm = right_pre_limit;
    s_status.output_limit_pwm = power_limit;
    s_status.left_target_mm_s = left_target_mm_s;
    s_status.right_target_mm_s = right_target_mm_s;
    s_status.left_measured_mm_s = left_measured_mm_s;
    s_status.right_measured_mm_s = right_measured_mm_s;
    s_status.left_speed_error_mm_s =
        left_target_mm_s - left_measured_mm_s;
    s_status.right_speed_error_mm_s =
        right_target_mm_s - right_measured_mm_s;
    s_status.left_pwm_feedforward = left_ff;
    s_status.right_pwm_feedforward = right_ff;
    s_status.left_pwm_pi = left_pi_output;
    s_status.right_pwm_pi = right_pi_output;
    s_status.left_speed_saturated = left_final_saturation;
    s_status.right_speed_saturated = right_final_saturation;
    s_status.key1_crawl_pi_clamp_active =
        key1_crawl_context;
    (void)crawl_pi_clamped;
    s_status.key1_crawl_stall_active =
        key1_finish_low_speed && (s_key1_crawl_stall_ticks > 0U);
    s_status.key1_crawl_stall_ms =
        (uint32_t)s_key1_crawl_stall_ticks *
        (CONTROL_PERIOD_US / 1000U);
    s_status.key1_crawl_breakaway_active =
        key1_finish_low_speed &&
        (s_key1_crawl_breakaway_ticks > 0U);
    s_status.key1_crawl_pwm_ff_min =
        s_status.key1_crawl_breakaway_active ?
        KEY1_CRAWL_PWM_FF_MIN : 0;

    motor_driver_set_pwm(s_left_applied_pwm, s_right_applied_pwm);
    if (s_key1_crawl_breakaway_ticks > 0U) {
        s_key1_crawl_breakaway_ticks--;
    }
}

void motion_controller_set_open_loop(int32_t left_pwm, int32_t right_pwm)
{
    if (!s_running) {
        motor_driver_emergency_stop();
        return;
    }
    motor_driver_set_pwm(
        clamp_i32(left_pwm, -(int32_t)MOTOR_OPEN_LOOP_LIMIT_TICKS,
                  (int32_t)MOTOR_OPEN_LOOP_LIMIT_TICKS),
        clamp_i32(right_pwm, -(int32_t)MOTOR_OPEN_LOOP_LIMIT_TICKS,
                  (int32_t)MOTOR_OPEN_LOOP_LIMIT_TICKS));
}

bool motion_controller_is_running(void)
{
    return s_running;
}

void motion_controller_get_status(motion_control_status_t *status)
{
    if (status != 0) {
        *status = s_status;
    }
}
