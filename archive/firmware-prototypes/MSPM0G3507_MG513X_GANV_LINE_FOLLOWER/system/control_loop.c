#include <system/control_loop.h>

#include <common/math_utils.h>
#include <config/robot_config.h>
#include <control/line_controller.h>
#include <control/motion_controller.h>
#include <control/yaw_controller.h>
#include <drivers/encoder.h>
#include <drivers/ganv_line_sensor.h>
#include <drivers/jy61p.h>
#include <drivers/motor_driver.h>
#include <ti_msp_dl_config.h>

#define PI_SCALED_100000 314159L

typedef enum {
    REMOTE_REQUEST_NONE = 0,
    REMOTE_REQUEST_START = 1,
    REMOTE_REQUEST_STOP = 2
} remote_request_t;

static volatile line_follower_status_t s_status;
static volatile bool s_telemetry_due;
static uint16_t s_direction_check_ticks;
static uint8_t s_left_mismatch_ticks;
static uint8_t s_right_mismatch_ticks;
static uint8_t s_button_ticks;
static bool s_button_latched;
static volatile remote_request_t s_remote_request;

static int32_t wheel_mm_s_to_q8(int32_t speed_mm_s)
{
    int64_t numerator = (int64_t)speed_mm_s *
        FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV * CONTROL_PERIOD_US *
        SPEED_Q_ONE;
    int64_t denominator = (int64_t)PI_SCALED_100000 *
        FOLLOWER_WHEEL_DIAMETER_MM * 10L;
    int32_t result = (int32_t)(numerator / denominator);
    return clamp_i32(result, -FOLLOWER_TARGET_MAX_Q8,
                     FOLLOWER_TARGET_MAX_Q8);
}

static void command_to_targets(int32_t linear_mm_s, int32_t angular_mrad_s,
                               int32_t yaw_correction_mm_s,
                               int32_t *left_q8, int32_t *right_q8)
{
    int32_t half_difference = (int32_t)(
        ((int64_t)angular_mrad_s * FOLLOWER_TRACK_WIDTH_MM) / 2000LL);
    int32_t left_mm_s =
        linear_mm_s - half_difference - yaw_correction_mm_s;
    int32_t right_mm_s =
        linear_mm_s + half_difference + yaw_correction_mm_s;
    *left_q8 = wheel_mm_s_to_q8(left_mm_s);
    *right_q8 = wheel_mm_s_to_q8(right_mm_s);
}

static void begin_direction_check(void)
{
    s_direction_check_ticks = 0U;
    s_left_mismatch_ticks = 0U;
    s_right_mismatch_ticks = 0U;
    s_status.direction_check_active = true;
}

static bool update_mismatch_counter(int32_t target_q8, int32_t measured_q8,
                                    uint8_t *counter)
{
    bool mismatch =
        ((target_q8 >= DIRECTION_TARGET_THRESHOLD_Q8) &&
         (measured_q8 <= -DIRECTION_MEASURED_THRESHOLD_Q8)) ||
        ((target_q8 <= -DIRECTION_TARGET_THRESHOLD_Q8) &&
         (measured_q8 >= DIRECTION_MEASURED_THRESHOLD_Q8));

    if (mismatch) {
        if (*counter < DIRECTION_MISMATCH_LIMIT_TICKS) {
            (*counter)++;
        }
    } else {
        *counter = 0U;
    }
    return *counter >= DIRECTION_MISMATCH_LIMIT_TICKS;
}

static bool direction_feedback_failed(void)
{
    if (!s_status.direction_check_active) {
        return s_status.left_direction_fault ||
               s_status.right_direction_fault;
    }
    if (update_mismatch_counter(s_status.left_target_q8,
                                s_status.left_measured_q8,
                                &s_left_mismatch_ticks)) {
        s_status.left_direction_fault = true;
    }
    if (update_mismatch_counter(s_status.right_target_q8,
                                s_status.right_measured_q8,
                                &s_right_mismatch_ticks)) {
        s_status.right_direction_fault = true;
    }
    s_direction_check_ticks++;
    if (s_direction_check_ticks >= DIRECTION_CHECK_WINDOW_TICKS) {
        s_status.direction_check_active = false;
    }
    return s_status.left_direction_fault ||
           s_status.right_direction_fault;
}

static void stop_vehicle(bool safety_stop)
{
    s_status.running = false;
    s_status.safety_stop = safety_stop;
    s_status.line_mode = safety_stop ?
        LINE_MODE_LOST_STOP : LINE_MODE_STOP;
    s_status.command_linear_mm_s = 0;
    s_status.command_angular_mrad_s = 0;
    s_status.left_target_q8 = 0;
    s_status.right_target_q8 = 0;
    s_status.left_pwm = 0;
    s_status.right_pwm = 0;
    s_status.imu_used = false;
    s_status.direction_check_active = false;
    motion_controller_stop();
    line_controller_stop();
    yaw_controller_reset(0, false);
}

static void start_vehicle(const jy61p_sample_t *imu, bool have_imu)
{
    s_status.safety_stop = false;
    s_status.left_direction_fault = false;
    s_status.right_direction_fault = false;
    s_status.left_measured_q8 = 0;
    s_status.right_measured_q8 = 0;
    encoder_reset();
    motion_controller_start();
    line_controller_start(have_imu ? imu->yaw_mrad : 0,
                          have_imu && imu->angle_valid);
    yaw_controller_reset(have_imu ? imu->yaw_mrad : 0,
                         have_imu && imu->angle_valid);
    begin_direction_check();
    s_status.running = true;
}

static bool start_button_pressed_event(void)
{
    bool pressed =
        (DL_GPIO_readPins(START_KEY_PORT, START_KEY_BUTTON_PIN) == 0U);

    if (pressed) {
        if (s_button_ticks < START_BUTTON_DEBOUNCE_TICKS) {
            s_button_ticks++;
        }
        if ((s_button_ticks >= START_BUTTON_DEBOUNCE_TICKS) &&
            !s_button_latched) {
            s_button_latched = true;
            return true;
        }
    } else {
        s_button_ticks = 0U;
        s_button_latched = false;
    }
    return false;
}

void control_loop_init(void)
{
    s_status.running = false;
    s_status.safety_stop = false;
    s_status.direction_check_active = false;
    s_status.left_direction_fault = false;
    s_status.right_direction_fault = false;
    s_status.imu_fresh = false;
    s_status.imu_bias_ready = false;
    s_status.imu_used = false;
    s_status.sensor_high_mask = 0xFFU;
    s_status.sensor_black_mask = 0U;
    s_status.sensor_active_count = 0U;
    s_status.line_mode = LINE_MODE_STOP;
    s_status.line_position = 0;
    s_status.line_error = 0;
    s_status.line_derivative = 0;
    s_status.command_linear_mm_s = 0;
    s_status.command_angular_mrad_s = 0;
    s_status.left_target_q8 = 0;
    s_status.right_target_q8 = 0;
    s_status.left_measured_q8 = 0;
    s_status.right_measured_q8 = 0;
    s_status.left_pwm = 0;
    s_status.right_pwm = 0;
    s_status.desired_yaw_rate_mrad_s = 0;
    s_status.measured_yaw_rate_mrad_s = 0;
    s_status.heading_error_mrad = 0;
    s_status.yaw_correction_mm_s = 0;
    s_status.yaw_mrad = 0;
    s_status.corner_yaw_mrad = 0;
    s_status.line_lost_ticks = 0U;
    s_status.imu_read_errors = 0U;
    s_status.control_ticks = 0U;
    s_telemetry_due = false;
    s_direction_check_ticks = 0U;
    s_left_mismatch_ticks = 0U;
    s_right_mismatch_ticks = 0U;
    s_button_ticks = 0U;
    s_button_latched = false;
    s_remote_request = REMOTE_REQUEST_NONE;
    line_controller_init();
    yaw_controller_init();

    NVIC_SetPriority(CONTROL_TIMER_INST_INT_IRQN, 2U);
    NVIC_ClearPendingIRQ(CONTROL_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

void control_loop_isr(void)
{
    encoder_delta_t delta = encoder_get_and_reset_delta();
    ganv_line_sample_t line = ganv_line_sensor_read();
    jy61p_sample_t imu;
    yaw_control_status_t yaw_status;
    line_command_t line_command;
    bool have_imu;
    int32_t left_raw_q8 = delta.left_delta * SPEED_Q_ONE;
    int32_t right_raw_q8 = delta.right_delta * SPEED_Q_ONE;

    s_status.control_ticks++;
    if ((s_status.control_ticks % LINE_TELEMETRY_PERIOD_TICKS) == 0U) {
        s_telemetry_due = true;
    }

    jy61p_process();
    jy61p_control_tick();
    have_imu = jy61p_get_sample(&imu) && jy61p_is_fresh();
    s_status.imu_fresh = have_imu;
    if (have_imu) {
        s_status.imu_bias_ready = imu.bias_ready;
        s_status.yaw_mrad = imu.yaw_mrad;
        s_status.imu_read_errors = imu.read_errors;
    }

    s_status.sensor_high_mask = line.high_mask;
    s_status.sensor_black_mask = line.black_mask;
    s_status.sensor_active_count = line.active_count;
    s_status.line_position = line.position;
    s_status.left_measured_q8 +=
        (left_raw_q8 - s_status.left_measured_q8) /
        (int32_t)ENCODER_FILTER_WINDOW_TICKS;
    s_status.right_measured_q8 +=
        (right_raw_q8 - s_status.right_measured_q8) /
        (int32_t)ENCODER_FILTER_WINDOW_TICKS;

    {
        remote_request_t remote_request = s_remote_request;
        s_remote_request = REMOTE_REQUEST_NONE;

        if (remote_request == REMOTE_REQUEST_STOP) {
            stop_vehicle(false);
        } else if (remote_request == REMOTE_REQUEST_START) {
            if (!s_status.running && line.line_valid && !line.junction) {
                start_vehicle(&imu, have_imu);
            } else if (!s_status.running) {
                s_status.safety_stop = true;
                s_status.line_mode = LINE_MODE_LOST_STOP;
            }
        } else if (start_button_pressed_event()) {
            if (s_status.running) {
                stop_vehicle(false);
            } else if (line.line_valid && !line.junction) {
                start_vehicle(&imu, have_imu);
            } else {
                /* Refuse to launch when wiring/calibration cannot see line. */
                s_status.safety_stop = true;
                s_status.line_mode = LINE_MODE_LOST_STOP;
            }
        }
    }
    if (!s_status.running) {
        return;
    }

    line_controller_update(&line,
                           have_imu ? imu.yaw_mrad : 0,
                           have_imu && imu.angle_valid,
                           encoder_get_left_total(),
                           encoder_get_right_total(),
                           &line_command);
    s_status.line_mode = line_command.mode;
    s_status.line_error = line_command.filtered_error;
    s_status.line_derivative = line_command.derivative;
    s_status.command_linear_mm_s = line_command.linear_mm_s;
    s_status.command_angular_mrad_s = line_command.angular_mrad_s;
    s_status.corner_yaw_mrad = line_command.corner_yaw_mrad;
    s_status.line_lost_ticks = line_command.lost_ticks;
    if (line_command.safety_stop) {
        s_status.line_mode = LINE_MODE_LOST_STOP;
        stop_vehicle(true);
        s_status.line_mode = LINE_MODE_LOST_STOP;
        return;
    }

    {
        bool allow_imu =
            have_imu && imu.bias_ready &&
            !s_status.direction_check_active;
        int32_t left_target_q8;
        int32_t right_target_q8;
        int32_t yaw_correction = yaw_controller_update(
            line_command.angular_mrad_s,
            allow_imu ? imu.yaw_rate_mrad_s : 0,
            allow_imu ? imu.yaw_mrad : 0,
            allow_imu && imu.angle_valid,
            allow_imu);

        command_to_targets(line_command.linear_mm_s,
                           line_command.angular_mrad_s,
                           yaw_correction,
                           &left_target_q8,
                           &right_target_q8);
        s_status.left_target_q8 = left_target_q8;
        s_status.right_target_q8 = right_target_q8;
        if (direction_feedback_failed()) {
            stop_vehicle(true);
            return;
        }
        yaw_controller_get_status(&yaw_status);
        s_status.imu_used = yaw_status.imu_used;
        s_status.desired_yaw_rate_mrad_s =
            yaw_status.desired_rate_mrad_s;
        s_status.measured_yaw_rate_mrad_s =
            yaw_status.measured_rate_mrad_s;
        s_status.heading_error_mrad = yaw_status.heading_error_mrad;
        s_status.yaw_correction_mm_s = yaw_status.correction_mm_s;
    }

    motion_controller_update(s_status.left_target_q8,
                             s_status.right_target_q8,
                             s_status.left_measured_q8,
                             s_status.right_measured_q8);
    s_status.left_pwm = motor_driver_get_left_pwm();
    s_status.right_pwm = motor_driver_get_right_pwm();
}

void control_loop_get_status(line_follower_status_t *status)
{
    if (status == 0) {
        return;
    }
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    *status = s_status;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

bool control_loop_take_telemetry_due(void)
{
    bool due;
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    due = s_telemetry_due;
    s_telemetry_due = false;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    return due;
}

void control_loop_request_start(void)
{
    s_remote_request = REMOTE_REQUEST_START;
}

void control_loop_request_stop(void)
{
    s_remote_request = REMOTE_REQUEST_STOP;
}
