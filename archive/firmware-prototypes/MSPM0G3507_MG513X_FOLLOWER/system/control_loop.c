#include <system/control_loop.h>

#include <common/math_utils.h>
#include <config/robot_config.h>
#include <control/motion_controller.h>
#include <control/yaw_controller.h>
#include <drivers/car_link.h>
#include <drivers/encoder.h>
#include <drivers/jy61p.h>
#include <drivers/motor_driver.h>
#include <ti_msp_dl_config.h>

#define PI_SCALED_100000 314159L

static volatile follower_status_t s_status;
static volatile bool s_telemetry_due;
static uint8_t s_link_divider;
static int32_t s_command_linear_mm_s;
static int32_t s_command_angular_mrad_s;
static uint16_t s_direction_check_ticks;
static uint8_t s_left_mismatch_ticks;
static uint8_t s_right_mismatch_ticks;
static bool s_playback_started;
static uint8_t s_playback_hold_frames;

static void stop_follower(void)
{
    s_command_linear_mm_s = 0;
    s_command_angular_mrad_s = 0;
    s_status.left_target_q8 = 0;
    s_status.right_target_q8 = 0;
    s_status.running = false;
    s_status.imu_used = false;
    s_status.direction_check_active = false;
    s_status.left_pwm = 0;
    s_status.right_pwm = 0;
    motion_controller_stop();
    yaw_controller_reset(0, false);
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
    bool left_failed;
    bool right_failed;

    if (!s_status.direction_check_active) {
        return s_status.left_direction_fault ||
               s_status.right_direction_fault;
    }
    left_failed = update_mismatch_counter(
        s_status.left_target_q8, s_status.left_measured_q8,
        &s_left_mismatch_ticks);
    right_failed = update_mismatch_counter(
        s_status.right_target_q8, s_status.right_measured_q8,
        &s_right_mismatch_ticks);
    if (left_failed) {
        s_status.left_direction_fault = true;
    }
    if (right_failed) {
        s_status.right_direction_fault = true;
    }
    s_direction_check_ticks++;
    if (s_direction_check_ticks >= DIRECTION_CHECK_WINDOW_TICKS) {
        s_status.direction_check_active = false;
    }
    return s_status.left_direction_fault ||
           s_status.right_direction_fault;
}

static int32_t smooth_command(int32_t current, int32_t target,
                              int32_t divisor, int32_t maximum_step)
{
    int32_t delta = target - current;
    int32_t step;

    if (divisor < 1) {
        divisor = 1;
    }
    step = delta / divisor;
    if (step == 0) {
        return target;
    }
    step = clamp_i32(step, -maximum_step, maximum_step);
    return current + step;
}

static int32_t filter_linear_command(int32_t target_mm_s)
{
    return smooth_command(s_command_linear_mm_s, target_mm_s,
                          CAR_LINK_LINEAR_FILTER_DIVISOR,
                          CAR_LINK_LINEAR_MAX_STEP_MM_S);
}

static int32_t filter_angular_command(int32_t target_mrad_s)
{
    if ((target_mrad_s >= -CAR_LINK_ANGULAR_DEADBAND_MRAD_S) &&
        (target_mrad_s <= CAR_LINK_ANGULAR_DEADBAND_MRAD_S)) {
        target_mrad_s = 0;
    }
    return smooth_command(s_command_angular_mrad_s, target_mrad_s,
                          CAR_LINK_ANGULAR_FILTER_DIVISOR,
                          CAR_LINK_ANGULAR_MAX_STEP_MRAD_S);
}

static int32_t scale_replay_command(int32_t value, int32_t numerator,
                                    int32_t denominator, int32_t limit)
{
    int64_t scaled;

    if (denominator <= 0) {
        return 0;
    }
    scaled = (int64_t)value * numerator;
    if (scaled >= 0) {
        scaled += denominator / 2;
    } else {
        scaled -= denominator / 2;
    }
    scaled /= denominator;
    if (scaled > limit) {
        return limit;
    }
    if (scaled < -limit) {
        return -limit;
    }
    return (int32_t)scaled;
}

static int32_t wheel_mm_s_to_q8(int32_t speed_mm_s)
{
    int64_t numerator = (int64_t)speed_mm_s *
        FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV * CONTROL_PERIOD_US * SPEED_Q_ONE;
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
    int32_t left_mm_s = linear_mm_s - half_difference - yaw_correction_mm_s;
    int32_t right_mm_s = linear_mm_s + half_difference + yaw_correction_mm_s;
    *left_q8 = wheel_mm_s_to_q8(left_mm_s);
    *right_q8 = wheel_mm_s_to_q8(right_mm_s);
}

void control_loop_init(void)
{
    s_status.running = false;
    s_status.link_fresh = false;
    s_status.buffering = false;
    s_status.emergency_stop = false;
    s_status.direction_check_active = false;
    s_status.left_direction_fault = false;
    s_status.right_direction_fault = false;
    s_status.imu_fresh = false;
    s_status.imu_bias_ready = false;
    s_status.imu_used = false;
    s_status.imu_sign = 0;
    s_status.left_target_q8 = 0;
    s_status.right_target_q8 = 0;
    s_status.left_measured_q8 = 0;
    s_status.right_measured_q8 = 0;
    s_status.received_linear_mm_s = 0;
    s_status.received_angular_mrad_s = 0;
    s_status.command_linear_mm_s = 0;
    s_status.command_angular_mrad_s = 0;
    s_status.left_pwm = 0;
    s_status.right_pwm = 0;
    s_status.desired_yaw_rate_mrad_s = 0;
    s_status.measured_yaw_rate_mrad_s = 0;
    s_status.heading_error_mrad = 0;
    s_status.yaw_correction_mm_s = 0;
    s_status.imu_bias_mrad_s = 0;
    s_status.imu_read_errors = 0U;
    s_status.valid_frames = 0U;
    s_status.crc_errors = 0U;
    s_status.sequence_gaps = 0U;
    s_status.rx_overflows = 0U;
    s_status.queued_frames = 0U;
    s_status.control_ticks = 0U;
    s_telemetry_due = false;
    s_link_divider = 0U;
    s_command_linear_mm_s = 0;
    s_command_angular_mrad_s = 0;
    s_direction_check_ticks = 0U;
    s_left_mismatch_ticks = 0U;
    s_right_mismatch_ticks = 0U;
    s_playback_started = false;
    s_playback_hold_frames = 0U;
    yaw_controller_init();

    /*
     * SysConfig enables the timer peripheral interrupt, but it does not
     * enable the Cortex-M0+ NVIC line. Without these calls the follower
     * control ISR never runs, so UART frames are never parsed and STBY can
     * never be enabled.
     *
     * Encoder edges have priority 0 and UART RX has priority 1. Keep the
     * 5 ms control loop at priority 2 so neither source loses pulses/bytes
     * while JY61P and control calculations are executing.
     */
    NVIC_SetPriority(CONTROL_TIMER_INST_INT_IRQN, 2U);
    NVIC_ClearPendingIRQ(CONTROL_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

void control_loop_isr(void)
{
    encoder_delta_t delta = encoder_get_and_reset_delta();
    car_link_sample_t sample;
    car_link_sample_t latest_sample;
    jy61p_sample_t imu_sample;
    yaw_control_status_t yaw_status;
    car_link_stats_t link_stats;
    bool have_imu;
    bool have_latest;
    bool allow_imu_correction;
    int32_t left_raw_q8 = delta.left_delta * SPEED_Q_ONE;
    int32_t right_raw_q8 = delta.right_delta * SPEED_Q_ONE;

    s_status.control_ticks++;
    if ((s_status.control_ticks % FOLLOWER_TELEMETRY_PERIOD_TICKS) == 0U) {
        s_telemetry_due = true;
    }
    car_link_process();
    car_link_control_tick();
    jy61p_process();
    jy61p_control_tick();
    s_status.link_fresh = car_link_is_fresh();
    car_link_get_stats(&link_stats);
    s_status.valid_frames = link_stats.valid_frames;
    s_status.crc_errors = link_stats.crc_errors;
    s_status.sequence_gaps = link_stats.sequence_gaps;
    s_status.rx_overflows = link_stats.rx_overflows;
    s_status.queued_frames = link_stats.queued_frames;
    have_imu = jy61p_get_sample(&imu_sample) && jy61p_is_fresh();
    s_status.imu_fresh = have_imu;
    if (have_imu) {
        s_status.imu_bias_ready = imu_sample.bias_ready;
        s_status.imu_bias_mrad_s = imu_sample.gyro_bias_mrad_s;
        s_status.imu_read_errors = imu_sample.read_errors;
    }

    s_status.left_measured_q8 +=
        (left_raw_q8 - s_status.left_measured_q8) /
        (int32_t)ENCODER_FILTER_WINDOW_TICKS;
    s_status.right_measured_q8 +=
        (right_raw_q8 - s_status.right_measured_q8) /
        (int32_t)ENCODER_FILTER_WINDOW_TICKS;

    if (!s_status.link_fresh) {
        s_status.buffering = false;
        s_status.emergency_stop = false;
        s_playback_started = false;
        s_playback_hold_frames = 0U;
        stop_follower();
        car_link_flush();
        return;
    }

    if (s_status.left_direction_fault || s_status.right_direction_fault) {
        s_playback_started = false;
        s_playback_hold_frames = 0U;
        stop_follower();
        return;
    }

    /* Emergency stop is never delayed with the trajectory queue. */
    have_latest = car_link_get_latest(&latest_sample);
    if (have_latest &&
        ((latest_sample.flags & CAR_LINK_FLAG_ESTOP) != 0U)) {
        s_status.buffering = false;
        s_status.emergency_stop = true;
        s_playback_started = false;
        s_playback_hold_frames = 0U;
        stop_follower();
        car_link_flush();
        return;
    }
    s_status.emergency_stop = false;

    s_link_divider++;
    if (s_link_divider >= CAR_LINK_FRAME_PERIOD_CONTROL_TICKS) {
        s_link_divider = 0U;
        bool have_sample = car_link_pop_delayed(&sample);
        if (!have_sample) {
            /*
             * On the 1 m course the two cars must start close together.
             * During history prefill, copy only the leader's linear speed
             * and force angular speed to zero.  Thus the follower starts
             * immediately instead of losing 0.3--0.4 m, but it cannot copy
             * a corner early.  When the queue reaches its full delay the
             * normal recorded trajectory takes over without a speed jump.
             *
             * Once playback has started, a single missed radio frame must
             * not stop and restart the motors. Hold the previous command for
             * at most 50 ms while car_link fills the missing sequence slots.
             */
            if (s_playback_started &&
                (s_playback_hold_frames < CAR_LINK_PLAYBACK_HOLD_FRAMES)) {
                s_playback_hold_frames++;
                s_status.buffering = false;
#if (FOLLOWER_PREFILL_STRAIGHT_ENABLE != 0)
            } else if (have_latest &&
                       ((latest_sample.flags & CAR_LINK_FLAG_RUN) != 0U)) {
                int32_t prefill_linear_mm_s = scale_replay_command(
                    latest_sample.linear_mm_s,
                    FOLLOWER_REPLAY_LINEAR_SCALE_NUM,
                    FOLLOWER_REPLAY_LINEAR_SCALE_DEN,
                    FOLLOWER_REPLAY_LINEAR_LIMIT_MM_S);
                s_playback_hold_frames = 0U;
                s_status.buffering = true;
                s_status.received_linear_mm_s = latest_sample.linear_mm_s;
                s_status.received_angular_mrad_s =
                    latest_sample.angular_mrad_s;
                s_command_linear_mm_s =
                    filter_linear_command(prefill_linear_mm_s);
                s_command_angular_mrad_s = filter_angular_command(0);
                if (!motion_controller_is_running()) {
                    motion_controller_start();
                    begin_direction_check();
                    yaw_controller_reset(
                        have_imu ? imu_sample.yaw_mrad : 0,
                        have_imu && imu_sample.angle_valid);
                }
                s_status.running = true;
#endif
            } else {
                s_playback_started = false;
                s_playback_hold_frames = 0U;
                s_status.buffering = true;
                stop_follower();
                return;
            }
        } else {
            s_playback_hold_frames = 0U;
            s_status.buffering = false;
            s_status.received_linear_mm_s = sample.linear_mm_s;
            s_status.received_angular_mrad_s = sample.angular_mrad_s;
            if ((sample.flags & CAR_LINK_FLAG_ESTOP) != 0U) {
                s_status.emergency_stop = true;
                s_playback_started = false;
                stop_follower();
                car_link_flush();
                return;
            }
            if ((sample.flags & CAR_LINK_FLAG_RUN) != 0U) {
                int32_t replay_linear_mm_s = scale_replay_command(
                    sample.linear_mm_s,
                    FOLLOWER_REPLAY_LINEAR_SCALE_NUM,
                    FOLLOWER_REPLAY_LINEAR_SCALE_DEN,
                    FOLLOWER_REPLAY_LINEAR_LIMIT_MM_S);
                int32_t replay_angular_mrad_s = scale_replay_command(
                    sample.angular_mrad_s,
                    FOLLOWER_REPLAY_ANGULAR_SCALE_NUM,
                    FOLLOWER_REPLAY_ANGULAR_SCALE_DEN,
                    FOLLOWER_REPLAY_ANGULAR_LIMIT_MRAD_S);
                s_playback_started = true;
                s_command_linear_mm_s =
                    filter_linear_command(replay_linear_mm_s);
                s_command_angular_mrad_s =
                    filter_angular_command(replay_angular_mrad_s);
                if (!motion_controller_is_running()) {
                    motion_controller_start();
                    begin_direction_check();
                    yaw_controller_reset(have_imu ? imu_sample.yaw_mrad : 0,
                                         have_imu && imu_sample.angle_valid);
                }
                s_status.running = true;
            } else {
                s_playback_started = false;
                stop_follower();
            }
        }
    }

    if (s_status.running) {
        /*
         * Validate both motor/encoder directions before closing the JY61P
         * yaw loop. This prevents a mounting-sign mistake or startup gyro
         * transient from turning a straight launch into a hard pivot.
         */
        allow_imu_correction =
            have_imu && imu_sample.bias_ready &&
            !s_status.direction_check_active;
        int32_t yaw_correction = yaw_controller_update(
            s_command_angular_mrad_s,
            allow_imu_correction ? imu_sample.yaw_rate_mrad_s : 0,
            allow_imu_correction ? imu_sample.yaw_mrad : 0,
            allow_imu_correction && imu_sample.angle_valid,
            allow_imu_correction);
        int32_t left_target_q8;
        int32_t right_target_q8;
        command_to_targets(s_command_linear_mm_s,
                           s_command_angular_mrad_s,
                           yaw_correction,
                           &left_target_q8, &right_target_q8);
        s_status.left_target_q8 = left_target_q8;
        s_status.right_target_q8 = right_target_q8;
        s_status.command_linear_mm_s = s_command_linear_mm_s;
        s_status.command_angular_mrad_s = s_command_angular_mrad_s;
        if (direction_feedback_failed()) {
            stop_follower();
            return;
        }
        yaw_controller_get_status(&yaw_status);
        s_status.imu_used = yaw_status.imu_used;
        s_status.desired_yaw_rate_mrad_s = yaw_status.desired_rate_mrad_s;
        s_status.measured_yaw_rate_mrad_s = yaw_status.measured_rate_mrad_s;
        s_status.heading_error_mrad = yaw_status.heading_error_mrad;
        s_status.yaw_correction_mm_s = yaw_status.correction_mm_s;
        s_status.imu_sign = yaw_status.gyro_sign;
        motion_controller_update(s_status.left_target_q8,
            s_status.right_target_q8, s_status.left_measured_q8,
            s_status.right_measured_q8);
        s_status.left_pwm = motor_driver_get_left_pwm();
        s_status.right_pwm = motor_driver_get_right_pwm();
    }
}

void control_loop_get_status(follower_status_t *status)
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
