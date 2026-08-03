#include "system/control_loop.h"

#include "common/math_utils.h"
#include "config/robot_config.h"
#include "control/line_controller.h"
#include "control/motion_controller.h"
#include "drivers/encoder.h"
#include "drivers/line_sensor.h"
#include "drivers/motor_driver.h"
#include "system/fault_manager.h"
#include "ti_msp_dl_config.h"

static volatile robot_mode_t s_mode;
static volatile int32_t s_open_left_pwm;
static volatile int32_t s_open_right_pwm;
static volatile int32_t s_speed_left_target;
static volatile int32_t s_speed_right_target;
static volatile bool s_in_progress;
static volatile bool s_debug_due;
static volatile bool s_imu_sample_due;
static volatile bool s_car_link_due;
static volatile uint32_t s_snapshot_sequence;
static volatile control_debug_snapshot_t s_snapshot;
static volatile int32_t s_gyro_z_mdps;
static volatile int32_t s_gyro_divisor;
static volatile uint32_t s_gyro_last_update_tick;
static volatile bool s_gyro_sample_valid;
static volatile bool s_gyro_calibrated;
static volatile bool s_gyro_enabled;
static int32_t s_gyro_kalman_state_mdps;
static uint32_t s_gyro_kalman_covariance;
static bool s_gyro_kalman_initialized;

static int32_t s_left_history[ENCODER_FILTER_WINDOW_TICKS];
static int32_t s_right_history[ENCODER_FILTER_WINDOW_TICKS];
static uint8_t s_speed_history_index;
static uint8_t s_speed_history_count;
static int32_t s_left_history_sum;
static int32_t s_right_history_sum;
static uint32_t s_tick_count;
static uint32_t s_left_no_response_ticks;
static uint32_t s_right_no_response_ticks;

static void set_corner_alert(bool active)
{
#if (ENABLE_CORNER_ALERT != 0)
    const uint32_t alert_pins = CORNER_ALERT_BUZZER_PIN |
                                CORNER_ALERT_RED_LED_PIN;
    if (active) {
        DL_GPIO_setPins(CORNER_ALERT_PORT, alert_pins);
    } else {
        DL_GPIO_clearPins(CORNER_ALERT_PORT, alert_pins);
    }
#else
    (void)active;
#endif
}

static void reset_speed_filter(void)
{
    uint8_t i;
    for (i = 0U; i < ENCODER_FILTER_WINDOW_TICKS; i++) {
        s_left_history[i] = 0;
        s_right_history[i] = 0;
    }
    s_speed_history_index = 0U;
    s_speed_history_count = 0U;
    s_left_history_sum = 0;
    s_right_history_sum = 0;
}

static int32_t filter_gyro_rate_kalman(int32_t measurement_mdps)
{
    int32_t innovation;
    uint32_t process_noise;
    uint32_t predicted_covariance;
    uint32_t gain_q15;
    uint64_t gain_numerator;
    uint64_t covariance_numerator;

    if (!s_gyro_kalman_initialized) {
        s_gyro_kalman_state_mdps = measurement_mdps;
        s_gyro_kalman_covariance = GYRO_KALMAN_MEASUREMENT_NOISE;
        s_gyro_kalman_initialized = true;
        return measurement_mdps;
    }

    innovation = measurement_mdps - s_gyro_kalman_state_mdps;
    process_noise =
        (abs_i32(innovation) >= GYRO_KALMAN_MANEUVER_THRESHOLD_MDPS)
        ? GYRO_KALMAN_MANEUVER_NOISE : GYRO_KALMAN_PROCESS_NOISE;
    predicted_covariance = s_gyro_kalman_covariance + process_noise;
    if (predicted_covariance > GYRO_KALMAN_COVARIANCE_MAX) {
        predicted_covariance = GYRO_KALMAN_COVARIANCE_MAX;
    }
    gain_numerator = ((uint64_t)predicted_covariance << 15U);
    gain_q15 = (uint32_t)(gain_numerator /
        ((uint64_t)predicted_covariance +
         GYRO_KALMAN_MEASUREMENT_NOISE));
    s_gyro_kalman_state_mdps += (int32_t)(
        ((int64_t)gain_q15 * innovation) >> 15U);
    covariance_numerator =
        (uint64_t)(32768U - gain_q15) * predicted_covariance;
    s_gyro_kalman_covariance =
        (uint32_t)(covariance_numerator >> 15U);
    return s_gyro_kalman_state_mdps;
}

static void update_speed_filter(encoder_delta_t delta,
                                int32_t *left_speed_q8,
                                int32_t *right_speed_q8)
{
    s_left_history_sum -= s_left_history[s_speed_history_index];
    s_right_history_sum -= s_right_history[s_speed_history_index];
    s_left_history[s_speed_history_index] = delta.left_delta;
    s_right_history[s_speed_history_index] = delta.right_delta;
    s_left_history_sum += delta.left_delta;
    s_right_history_sum += delta.right_delta;
    s_speed_history_index++;
    if (s_speed_history_index >= ENCODER_FILTER_WINDOW_TICKS) {
        s_speed_history_index = 0U;
    }
    if (s_speed_history_count < ENCODER_FILTER_WINDOW_TICKS) {
        s_speed_history_count++;
    }
    *left_speed_q8 = (s_left_history_sum * SPEED_Q_ONE) /
                     (int32_t)s_speed_history_count;
    *right_speed_q8 = (s_right_history_sum * SPEED_Q_ONE) /
                      (int32_t)s_speed_history_count;
}

static void publish_snapshot(const line_observation_t *observation,
                             const line_control_output_t *line_output,
                             int32_t left_speed, int32_t right_speed,
                             bool gyro_fresh)
{
    s_snapshot_sequence++;
    s_snapshot.raw_sensor_mask = observation->raw_black_mask;
    s_snapshot.filtered_sensor_mask = observation->filtered_black_mask;
    s_snapshot.active_count = observation->active_count;
    s_snapshot.line_error =
        ((s_mode == ROBOT_MODE_LINE_FOLLOW) &&
         motion_controller_is_running())
        ? line_controller_get_observed_error()
        : observation->position_error;
    s_snapshot.line_rate = line_controller_get_observed_rate();
    s_snapshot.line_correction = line_output->correction;
    s_snapshot.gyro_z_mdps = s_gyro_z_mdps;
    s_snapshot.gyro_correction =
        line_controller_get_applied_gyro_correction();
    s_snapshot.turn_angle_mdeg = line_controller_get_turn_angle_mdeg();
    s_snapshot.gyro_divisor = s_gyro_divisor;
    s_snapshot.left_target = line_output->left_target;
    s_snapshot.right_target = line_output->right_target;
    s_snapshot.left_speed = left_speed;
    s_snapshot.right_speed = right_speed;
    s_snapshot.left_pwm = motor_driver_get_left_pwm();
    s_snapshot.right_pwm = motor_driver_get_right_pwm();
    s_snapshot.left_total = encoder_get_left_total();
    s_snapshot.right_total = encoder_get_right_total();
    s_snapshot.line_state = line_output->state;
    s_snapshot.mode = s_mode;
    s_snapshot.fault = fault_manager_get();
    s_snapshot.running = motion_controller_is_running() ? 1U : 0U;
    s_snapshot.gyro_enabled = s_gyro_enabled ? 1U : 0U;
    s_snapshot.gyro_fresh = gyro_fresh ? 1U : 0U;
    s_snapshot.completed_laps = line_controller_get_completed_laps();
    s_snapshot.target_laps = line_controller_get_target_laps();
    s_snapshot.line_speed_level = line_controller_get_speed_level();
    s_snapshot.corner_count = line_controller_get_corner_count();
    s_snapshot.total_corner_count =
        line_controller_get_total_corner_count();
    s_snapshot.run_time_ms = line_controller_get_run_time_ms();
    s_snapshot.last_lap_ms = line_controller_get_last_lap_ms();
    s_snapshot_sequence++;
}

static int32_t get_gyro_correction(bool *fresh)
{
    int32_t correction = 0;
    uint32_t age = s_tick_count - s_gyro_last_update_tick;

    *fresh = s_gyro_sample_valid && s_gyro_calibrated &&
             (age <= GYRO_STALE_TIMEOUT_TICKS);
    if (s_gyro_enabled && *fresh) {
        correction = s_gyro_z_mdps / s_gyro_divisor;
        correction = clamp_i32(correction, -GYRO_MAX_CORRECTION_Q8,
                               GYRO_MAX_CORRECTION_Q8);
    }
    return correction;
}

static void check_encoder_response(int32_t left_target, int32_t right_target,
                                   int32_t left_speed, int32_t right_speed)
{
#if (ENABLE_ENCODER_RESPONSE_FAULT != 0)
    s_left_no_response_ticks =
        ((left_target >= ENCODER_RESPONSE_TARGET_THRESHOLD_Q8) && (left_speed == 0))
        ? (s_left_no_response_ticks + 1U) : 0U;
    s_right_no_response_ticks =
        ((right_target >= ENCODER_RESPONSE_TARGET_THRESHOLD_Q8) && (right_speed == 0))
        ? (s_right_no_response_ticks + 1U) : 0U;
    if (s_left_no_response_ticks > ENCODER_NO_RESPONSE_TICKS) {
        fault_manager_raise(ROBOT_FAULT_ENCODER_LEFT_NO_RESPONSE);
    }
    if (s_right_no_response_ticks > ENCODER_NO_RESPONSE_TICKS) {
        fault_manager_raise(ROBOT_FAULT_ENCODER_RIGHT_NO_RESPONSE);
    }
#else
    (void)left_target;
    (void)right_target;
    (void)left_speed;
    (void)right_speed;
#endif
}

void control_loop_init(void)
{
    set_corner_alert(false);
    line_sensor_init();
    line_controller_init();
    motion_controller_init();
    reset_speed_filter();
    s_mode = ROBOT_MODE_SENSOR_TEST;
    s_open_left_pwm = 0;
    s_open_right_pwm = 0;
    s_speed_left_target = 0;
    s_speed_right_target = 0;
    s_in_progress = false;
    s_debug_due = false;
    s_imu_sample_due = false;
    s_car_link_due = false;
    s_snapshot_sequence = 0U;
    s_tick_count = 0U;
    s_gyro_z_mdps = 0;
    s_gyro_divisor = GYRO_DAMPING_DIVISOR_DEFAULT;
    s_gyro_last_update_tick = 0U;
    s_gyro_sample_valid = false;
    s_gyro_calibrated = false;
    s_gyro_enabled = (GYRO_FEEDBACK_DEFAULT_ENABLE != 0);
    s_gyro_kalman_state_mdps = 0;
    s_gyro_kalman_covariance = GYRO_KALMAN_MEASUREMENT_NOISE;
    s_gyro_kalman_initialized = false;
    s_left_no_response_ticks = 0U;
    s_right_no_response_ticks = 0U;
    NVIC_ClearPendingIRQ(CONTROL_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

void control_loop_isr(void)
{
    encoder_delta_t delta;
    line_observation_t observation;
    line_control_output_t line_output = {0, 0, 0, LINE_STATE_STOPPED, ROBOT_FAULT_NONE};
    int32_t left_speed;
    int32_t right_speed;
    int32_t gyro_correction;
    bool gyro_fresh;

    if (s_in_progress) {
        fault_manager_raise(ROBOT_FAULT_CONTROL_OVERRUN);
        motor_driver_emergency_stop();
        set_corner_alert(false);
        return;
    }
    s_in_progress = true;

    delta = encoder_get_and_reset_delta();
    update_speed_filter(delta, &left_speed, &right_speed);
    observation = line_sensor_update();
    gyro_correction = get_gyro_correction(&gyro_fresh);

    if (fault_manager_has_fault()) {
        motion_controller_stop();
        line_output.state = LINE_STATE_FAULT;
    } else if (!motion_controller_is_running()) {
        line_output.state = LINE_STATE_STOPPED;
    } else {
        switch (s_mode) {
            case ROBOT_MODE_MOTOR_OPEN_LOOP:
                motion_controller_set_open_loop(s_open_left_pwm, s_open_right_pwm);
                line_output.left_target = s_open_left_pwm;
                line_output.right_target = s_open_right_pwm;
                break;
            case ROBOT_MODE_SPEED_CLOSED_LOOP:
                line_output.left_target = s_speed_left_target;
                line_output.right_target = s_speed_right_target;
                motion_controller_update(line_output.left_target, line_output.right_target,
                                         left_speed, right_speed);
                check_encoder_response(line_output.left_target, line_output.right_target,
                                       left_speed, right_speed);
                break;
            case ROBOT_MODE_LINE_FOLLOW:
                line_output = line_controller_update(
                    &observation, gyro_correction, s_gyro_z_mdps,
                    s_gyro_enabled && gyro_fresh,
                    encoder_get_left_total(), encoder_get_right_total());
                if (line_output.fault != ROBOT_FAULT_NONE) {
                    fault_manager_raise(line_output.fault);
                    motion_controller_stop();
                } else if (line_output.state == LINE_STATE_COMPLETE) {
                    motion_controller_stop();
                } else {
                    motion_controller_update(line_output.left_target,
                                             line_output.right_target,
                                             left_speed, right_speed);
                    check_encoder_response(line_output.left_target,
                                           line_output.right_target,
                                           left_speed, right_speed);
                }
                break;
            case ROBOT_MODE_SENSOR_TEST:
            default:
                motion_controller_stop();
                break;
        }
    }

    set_corner_alert((line_output.state == LINE_STATE_HARD_LEFT) ||
                     (line_output.state == LINE_STATE_HARD_RIGHT));

    publish_snapshot(&observation, &line_output, left_speed, right_speed,
                     gyro_fresh);
    s_tick_count++;
    if ((s_tick_count & 1U) == 0U) {
        s_car_link_due = true;
    }
    if ((s_tick_count % GYRO_SAMPLE_PERIOD_TICKS) == 0U) {
        s_imu_sample_due = true;
    }
    if ((s_tick_count % DEBUG_OUTPUT_PERIOD_TICKS) == 0U) {
        s_debug_due = true;
    }
    s_in_progress = false;
}

bool control_loop_start(void)
{
    bool result = false;
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    if (!fault_manager_has_fault() && (s_mode != ROBOT_MODE_SENSOR_TEST)) {
        reset_speed_filter();
        line_controller_set_running(s_mode == ROBOT_MODE_LINE_FOLLOW);
        motion_controller_start();
        result = true;
    }
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    return result;
}

void control_loop_stop(void)
{
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    s_open_left_pwm = 0;
    s_open_right_pwm = 0;
    s_speed_left_target = 0;
    s_speed_right_target = 0;
    line_controller_set_running(false);
    motion_controller_stop();
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

void control_loop_set_mode(robot_mode_t mode)
{
    control_loop_stop();
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    s_mode = mode;
    line_controller_reset();
    reset_speed_filter();
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

robot_mode_t control_loop_get_mode(void)
{
    return s_mode;
}

void control_loop_set_open_loop_pwm(int32_t left_pwm, int32_t right_pwm)
{
    s_open_left_pwm = left_pwm;
    s_open_right_pwm = right_pwm;
}

void control_loop_set_speed_targets(int32_t left_target_q8, int32_t right_target_q8)
{
    s_speed_left_target = left_target_q8;
    s_speed_right_target = right_target_q8;
}

void control_loop_set_gyro_sample(int32_t gyro_z_mdps, bool calibrated)
{
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    if (!s_gyro_sample_valid ||
        ((s_tick_count - s_gyro_last_update_tick) >
         GYRO_STALE_TIMEOUT_TICKS) ||
        (calibrated && !s_gyro_calibrated)) {
        s_gyro_kalman_initialized = false;
    }
    s_gyro_z_mdps = filter_gyro_rate_kalman(gyro_z_mdps);
    s_gyro_calibrated = calibrated;
    s_gyro_sample_valid = true;
    s_gyro_last_update_tick = s_tick_count;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

void control_loop_invalidate_gyro_sample(void)
{
    s_gyro_sample_valid = false;
    s_gyro_kalman_initialized = false;
}

void control_loop_set_gyro_enabled(bool enabled)
{
    s_gyro_enabled = enabled;
}

bool control_loop_get_gyro_enabled(void)
{
    return s_gyro_enabled;
}

bool control_loop_set_gyro_divisor(int32_t divisor)
{
    if ((divisor < GYRO_DAMPING_DIVISOR_MIN) ||
        (divisor > GYRO_DAMPING_DIVISOR_MAX)) {
        return false;
    }
    s_gyro_divisor = divisor;
    return true;
}

int32_t control_loop_get_gyro_divisor(void)
{
    return s_gyro_divisor;
}

bool control_loop_set_target_laps(uint8_t laps)
{
    return line_controller_set_target_laps(laps);
}

uint8_t control_loop_get_target_laps(void)
{
    return line_controller_get_target_laps();
}

uint8_t control_loop_get_completed_laps(void)
{
    return line_controller_get_completed_laps();
}

bool control_loop_set_line_speed_level(uint8_t level)
{
    return line_controller_set_speed_level(level);
}

uint8_t control_loop_get_line_speed_level(void)
{
    return line_controller_get_speed_level();
}

bool control_loop_get_snapshot(control_debug_snapshot_t *snapshot)
{
    uint32_t before;
    uint32_t after;
    do {
        before = s_snapshot_sequence;
        if ((before & 1U) != 0U) {
            continue;
        }
        *snapshot = s_snapshot;
        after = s_snapshot_sequence;
    } while ((before != after) || ((after & 1U) != 0U));
    return true;
}

bool control_loop_take_debug_due(void)
{
    bool due = s_debug_due;
    s_debug_due = false;
    return due;
}

bool control_loop_take_imu_sample_due(void)
{
    bool due = s_imu_sample_due;
    s_imu_sample_due = false;
    return due;
}

bool control_loop_take_car_link_due(void)
{
    bool due;
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    due = s_car_link_due;
    s_car_link_due = false;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    return due;
}
