#include "control/line_controller.h"

#include "common/math_utils.h"
#include "config/robot_config.h"

typedef struct {
    bool running;
    bool lap_pending;
    bool final_stop_pending;
    bool corner_armed;
    line_state_t state;
    int32_t last_error;
    int32_t error_integral;
    int32_t observer_position;
    int32_t observer_rate;
    int32_t last_correction;
    int32_t applied_gyro_correction;
    bool observer_valid;
    uint32_t state_ticks;
    uint32_t left_confirm_ticks;
    uint32_t right_confirm_ticks;
    uint32_t recovery_ticks;
    uint32_t final_align_ticks;
    uint32_t final_center_ticks;
    uint32_t intersection_count;
    uint32_t straight_rearm_ticks;
    uint32_t run_ticks;
    uint32_t lap_ticks;
    uint32_t last_lap_ms;
    uint32_t total_corner_count;
    int32_t last_left_target;
    int32_t last_right_target;
    int32_t turn_angle_mdeg;
    int32_t turn_left_encoder_start;
    int32_t turn_right_encoder_start;
    bool turn_angle_valid;
    bool turn_drive_started;
    uint8_t corner_count;
    uint8_t completed_laps;
} line_controller_context_t;

static line_controller_context_t s_context;
static uint8_t s_target_laps = TRACK_DEFAULT_LAPS;
static uint8_t s_speed_level = LINE_SPEED_LEVEL_DEFAULT;

static int32_t configured_base_target(void)
{
    int32_t target = (int32_t)s_speed_level * SPEED_Q_ONE;
    if (s_speed_level == 4U) {
        target += LINE_SPEED_LEVEL_4_FINE_BOOST_Q8;
    }
    return target;
}

static line_control_output_t stopped_output(line_state_t state)
{
    line_control_output_t output = {0, 0, 0, state, ROBOT_FAULT_NONE};
    return output;
}

static int32_t shape_error(int32_t error)
{
    int32_t magnitude = abs_i32(error);
    if (magnitude <= LINE_ERROR_DEADBAND) {
        return 0;
    }
    magnitude -= LINE_ERROR_OFFSET;
    return (error < 0) ? -magnitude : magnitude;
}

static void reset_line_observer(int32_t raw_error)
{
    s_context.observer_position = clamp_i32(
        raw_error, -LINE_OBSERVER_POSITION_LIMIT,
        LINE_OBSERVER_POSITION_LIMIT);
    s_context.observer_rate = 0;
    s_context.observer_valid = true;
}

static void update_line_observer(int32_t raw_error)
{
    int32_t prediction;
    int32_t residual;
    int32_t position_delta;
    int32_t rate_delta;

    if (!s_context.observer_valid) {
        reset_line_observer(raw_error);
        return;
    }

    s_context.observer_rate =
        (s_context.observer_rate * LINE_OBSERVER_RATE_DAMP_NUM) /
        LINE_OBSERVER_RATE_DAMP_DEN;
    prediction = clamp_i32(
        s_context.observer_position + s_context.observer_rate,
        -LINE_OBSERVER_POSITION_LIMIT, LINE_OBSERVER_POSITION_LIMIT);
    residual = raw_error - prediction;
    if (abs_i32(residual) >= LINE_OBSERVER_FAST_RESIDUAL) {
        position_delta = (residual * LINE_OBSERVER_FAST_ALPHA_NUM) /
                         LINE_OBSERVER_FAST_ALPHA_DEN;
        rate_delta = (residual * LINE_OBSERVER_FAST_BETA_NUM) /
                     LINE_OBSERVER_FAST_BETA_DEN;
    } else {
        position_delta = (residual * LINE_OBSERVER_SLOW_ALPHA_NUM) /
                         LINE_OBSERVER_SLOW_ALPHA_DEN;
        rate_delta = (residual * LINE_OBSERVER_SLOW_BETA_NUM) /
                     LINE_OBSERVER_SLOW_BETA_DEN;
    }
    s_context.observer_position = clamp_i32(
        prediction + position_delta, -LINE_OBSERVER_POSITION_LIMIT,
        LINE_OBSERVER_POSITION_LIMIT);
    s_context.observer_rate = clamp_i32(
        s_context.observer_rate + rate_delta,
        -LINE_OBSERVER_RATE_LIMIT, LINE_OBSERVER_RATE_LIMIT);
}

static void prepare_normal_reentry(int32_t raw_error)
{
    reset_line_observer(raw_error);
    s_context.error_integral = 0;
    s_context.last_correction = 0;
    s_context.applied_gyro_correction = 0;
    s_context.state = LINE_STATE_NORMAL;
    s_context.state_ticks = 0U;
    s_context.recovery_ticks = 0U;
}

static line_control_output_t normal_output(int32_t raw_error,
                                           int32_t gyro_correction)
{
    line_control_output_t output;
    int32_t error;
    int32_t derivative;
    int32_t base_target;
    int32_t correction;
    int32_t candidate_correction;
    int32_t candidate_integral;
    int32_t dynamic_limit;
    int32_t curvature_for_speed;
    int32_t kp;
    int32_t kd;
    int32_t slew_limit;
    int32_t applied_gyro = 0;
    int64_t pid_numerator;
    int64_t reduction;

    update_line_observer(raw_error);
    error = shape_error(s_context.observer_position);
    derivative = (error == 0) ? 0 : clamp_i32(
        s_context.observer_rate, -LINE_DERIVATIVE_LIMIT,
        LINE_DERIVATIVE_LIMIT);

    curvature_for_speed = abs_i32(error) +
        (LINE_SPEED_CURVATURE_D_WEIGHT * abs_i32(derivative));
    if (curvature_for_speed > LINE_SPEED_CURVATURE_FULL_SCALE) {
        curvature_for_speed = LINE_SPEED_CURVATURE_FULL_SCALE;
    }
    if (curvature_for_speed <= LINE_GAIN_STRAIGHT_CURVATURE) {
        kp = LINE_KP_STRAIGHT;
        kd = LINE_KD_STRAIGHT;
    } else if (curvature_for_speed >= LINE_GAIN_CURVE_CURVATURE) {
        kp = LINE_KP_CURVE;
        kd = LINE_KD_CURVE;
    } else {
        kp = LINE_KP_NORMAL;
        kd = LINE_KD_NORMAL;
    }

    base_target = configured_base_target();
    reduction = ((int64_t)(base_target - LINE_MIN_TARGET_Q8) *
                 curvature_for_speed) / LINE_SPEED_CURVATURE_FULL_SCALE;
    base_target -= (int32_t)reduction;
    base_target = clamp_i32(base_target, LINE_MIN_TARGET_Q8,
                            configured_base_target());
    dynamic_limit = base_target - LINE_NORMAL_INNER_MIN_Q8;
    if (dynamic_limit > LINE_MAX_CORRECTION_Q8) {
        dynamic_limit = LINE_MAX_CORRECTION_Q8;
    }

    if ((abs_i32(error) <= GYRO_STRAIGHT_MAX_LINE_ERROR) &&
        (abs_i32(derivative) <= GYRO_STRAIGHT_MAX_LINE_RATE)) {
        applied_gyro = gyro_correction;
    }
    s_context.applied_gyro_correction = applied_gyro;

    candidate_integral = s_context.error_integral;
    /*
     * Keep useful steering bias on a sustained-radius curve, but discard
     * most of the old bias immediately when an S-bend reverses direction.
     * This gives long arcs enough authority without carrying the previous
     * curve's integral into the next one.
     */
    if (((candidate_integral > 0) &&
         (error < -LINE_INTEGRAL_REVERSAL_ERROR)) ||
        ((candidate_integral < 0) &&
         (error > LINE_INTEGRAL_REVERSAL_ERROR))) {
        candidate_integral =
            (candidate_integral * LINE_INTEGRAL_REVERSAL_RETAIN_NUM) /
            LINE_INTEGRAL_REVERSAL_RETAIN_DEN;
    }
    if (error == 0) {
        candidate_integral = (candidate_integral * 7L) / 8L;
    } else if (abs_i32(error) <= LINE_INTEGRAL_ACTIVE_ERROR) {
        candidate_integral = clamp_i32(
            candidate_integral + error,
            -LINE_INTEGRAL_LIMIT, LINE_INTEGRAL_LIMIT);
    } else {
        candidate_integral = (candidate_integral * 3L) / 4L;
    }
    pid_numerator = ((int64_t)kp * error) +
                    ((int64_t)LINE_KI * candidate_integral) +
                    ((int64_t)kd * derivative);
    candidate_correction = (int32_t)(pid_numerator / LINE_OUTPUT_DIVISOR) +
                           applied_gyro;
    if (((candidate_correction > dynamic_limit) && (error > 0)) ||
        ((candidate_correction < -dynamic_limit) && (error < 0))) {
        candidate_integral = s_context.error_integral;
        pid_numerator = ((int64_t)kp * error) +
                        ((int64_t)LINE_KI * candidate_integral) +
                        ((int64_t)kd * derivative);
        candidate_correction =
            (int32_t)(pid_numerator / LINE_OUTPUT_DIVISOR) + applied_gyro;
    }
    s_context.error_integral = candidate_integral;

    slew_limit = (curvature_for_speed >= LINE_GAIN_CURVE_CURVATURE)
        ? LINE_CORRECTION_SLEW_CURVE_Q8
        : LINE_CORRECTION_SLEW_STRAIGHT_Q8;
    correction = candidate_correction;
    correction = clamp_i32(correction,
        s_context.last_correction - slew_limit,
        s_context.last_correction + slew_limit);
    correction = clamp_i32(correction, -dynamic_limit, dynamic_limit);
    s_context.last_correction = correction;

    output.left_target = base_target + correction;
    output.right_target = base_target - correction;
    output.correction = correction;
    output.state = LINE_STATE_NORMAL;
    output.fault = ROBOT_FAULT_NONE;
    s_context.last_left_target = output.left_target;
    s_context.last_right_target = output.right_target;
    return output;
}

static bool center_reacquired(const line_observation_t *observation)
{
    /*
     * The 3-frame digital filter can retain an edge bit for 10-15 ms after
     * the new side of a square has already reached the center sensors.  The
     * old hard-left/right rejection therefore missed the center crossing and
     * kept pivoting. The encoder-distance gate in the caller rejects the old
     * line, so accept a compact center pattern even with a stale edge bit.
     */
    return ((observation->filtered_black_mask & 0x18U) != 0U) &&
           (abs_i32(observation->position_error) <=
            HARD_TURN_REACQUIRE_MAX_ERROR) &&
           (observation->active_count <= HARD_TURN_REACQUIRE_MAX_ACTIVE);
}

static void integrate_turn_angle(int32_t gyro_z_mdps,
                                 bool gyro_angle_available)
{
#if (GYRO_TURN_ENABLE != 0)
    int32_t rate;
    int32_t increment;
    if (!gyro_angle_available) {
        return;
    }

    rate = abs_i32(gyro_z_mdps);
    if (rate <= GYRO_TURN_RATE_DEADBAND_MDPS) {
        return;
    }
    rate -= GYRO_TURN_RATE_DEADBAND_MDPS;
    increment = rate / (int32_t)CONTROL_FREQUENCY_HZ;
    if (increment < 1L) {
        increment = 1L;
    }
    s_context.turn_angle_mdeg = clamp_i32(
        s_context.turn_angle_mdeg + increment, 0,
        GYRO_TURN_MAX_ANGLE_MDEG);
    s_context.turn_angle_valid = true;
#else
    (void)gyro_z_mdps;
    (void)gyro_angle_available;
#endif
}

static uint32_t encoder_distance(int32_t current, int32_t start)
{
    return (uint32_t)abs_i32(current - start);
}

static uint32_t average_encoder_distance(int32_t left_total,
                                         int32_t right_total)
{
    uint32_t left = encoder_distance(left_total,
                                     s_context.turn_left_encoder_start);
    uint32_t right = encoder_distance(right_total,
                                      s_context.turn_right_encoder_start);
    return (left + right) / 2U;
}

static uint32_t outer_encoder_distance(bool left_turn,
                                       int32_t left_total,
                                       int32_t right_total)
{
    if (left_turn) {
        return encoder_distance(right_total,
                                s_context.turn_right_encoder_start);
    }
    return encoder_distance(left_total, s_context.turn_left_encoder_start);
}

static line_control_output_t hard_turn_output(bool left_turn)
{
    line_control_output_t output;

    if (!s_context.turn_drive_started) {
        /* Move the sensor axle by a measured distance, independent of load. */
        output.left_target = HARD_TURN_FORWARD_Q8;
        output.right_target = HARD_TURN_FORWARD_Q8;
    } else {
        /*
         * Sharp corner: hold the inner wheel at zero speed and drive only
         * the outer wheel. This puts the turn centre on the inner tyre,
         * instead of the centre-pivot used by V8.2.
         */
        output.left_target = left_turn ? HARD_TURN_INNER_BRAKE_Q8
                                      : HARD_TURN_OUTER_DRIVE_Q8;
        output.right_target = left_turn ? HARD_TURN_OUTER_DRIVE_Q8
                                       : HARD_TURN_INNER_BRAKE_Q8;
    }
    output.correction = (output.left_target - output.right_target) / 2L;
    output.state = s_context.state;
    output.fault = ROBOT_FAULT_NONE;
    return output;
}

static void enter_hard_turn(bool left_turn,
                            int32_t left_encoder_total,
                            int32_t right_encoder_total)
{
    s_context.state = left_turn ? LINE_STATE_HARD_LEFT : LINE_STATE_HARD_RIGHT;
    s_context.state_ticks = 1U;
    s_context.recovery_ticks = 0U;
    s_context.left_confirm_ticks = 0U;
    s_context.right_confirm_ticks = 0U;
    s_context.corner_armed = false;
    s_context.straight_rearm_ticks = 0U;
    s_context.turn_angle_mdeg = 0;
    s_context.turn_angle_valid = false;
    s_context.turn_drive_started = false;
    s_context.turn_left_encoder_start = left_encoder_total;
    s_context.turn_right_encoder_start = right_encoder_total;
    s_context.error_integral = 0;
    s_context.total_corner_count++;
#if (TRACK_AUTO_LAP_FROM_CORNERS != 0)
    s_context.corner_count++;
    if (s_context.corner_count >= TRACK_CORNERS_PER_LAP) {
        s_context.corner_count = 0U;
        s_context.lap_pending = true;
    }
#else
    if (s_context.corner_count < UINT8_MAX) {
        s_context.corner_count++;
    }
#endif
}

static bool finish_pending_lap(void)
{
    if (!s_context.lap_pending) {
        return false;
    }
    s_context.lap_pending = false;
    if (s_context.completed_laps < TRACK_MAX_LAPS) {
        s_context.completed_laps++;
    }
    s_context.last_lap_ms = s_context.lap_ticks *
                            (CONTROL_PERIOD_US / 1000U);
    s_context.lap_ticks = 0U;
    return s_context.completed_laps >= s_target_laps;
}

static bool pending_lap_is_final(void)
{
    return s_context.lap_pending &&
           (((uint32_t)s_context.completed_laps + 1U) >=
            (uint32_t)s_target_laps);
}

static bool prefer_left_search(void)
{
    return s_context.last_error < 0;
}

static line_control_output_t lost_output(bool left_search)
{
    line_control_output_t output;
    if (s_context.state_ticks <= LOST_LINE_HOLD_TICKS) {
        /*
         * At speed level 4 the log showed many isolated 0x00 samples. Keep
         * the last steering direction briefly instead of immediately
         * braking into the fixed search arc. The 25% reduction still leaves
         * margin if the line loss is real.
         */
        s_context.state = LINE_STATE_LOST_GRACE;
        output.left_target =
            (s_context.last_left_target * LOST_LINE_HOLD_NUMERATOR) /
            LOST_LINE_HOLD_DENOMINATOR;
        output.right_target =
            (s_context.last_right_target * LOST_LINE_HOLD_NUMERATOR) /
            LOST_LINE_HOLD_DENOMINATOR;
        output.correction =
            (output.left_target - output.right_target) / 2L;
    } else if (s_context.state_ticks <= LOST_LINE_GRACE_TICKS) {
        s_context.state = LINE_STATE_LOST_GRACE;
        output.left_target = left_search ? LOST_LINE_ARC_INNER_Q8
                                         : LOST_LINE_ARC_OUTER_Q8;
        output.right_target = left_search ? LOST_LINE_ARC_OUTER_Q8
                                          : LOST_LINE_ARC_INNER_Q8;
        output.correction = left_search ? -LOST_LINE_ARC_INNER_Q8
                                        : LOST_LINE_ARC_INNER_Q8;
    } else if (left_search) {
        s_context.state = LINE_STATE_LOST_SEARCH_LEFT;
        output.left_target = -LOST_LINE_PIVOT_Q8;
        output.right_target = LOST_LINE_PIVOT_Q8;
        output.correction = -LOST_LINE_PIVOT_Q8;
    } else {
        s_context.state = LINE_STATE_LOST_SEARCH_RIGHT;
        output.left_target = LOST_LINE_PIVOT_Q8;
        output.right_target = -LOST_LINE_PIVOT_Q8;
        output.correction = LOST_LINE_PIVOT_Q8;
    }
    output.state = s_context.state;
    output.fault = ROBOT_FAULT_NONE;
    return output;
}

void line_controller_init(void)
{
    s_target_laps = TRACK_DEFAULT_LAPS;
    s_speed_level = LINE_SPEED_LEVEL_DEFAULT;
    line_controller_reset();
}

void line_controller_reset(void)
{
    s_context.running = false;
    s_context.lap_pending = false;
    s_context.final_stop_pending = false;
    s_context.corner_armed = true;
    s_context.state = LINE_STATE_STOPPED;
    s_context.last_error = 0;
    s_context.error_integral = 0;
    s_context.observer_position = 0;
    s_context.observer_rate = 0;
    s_context.last_correction = 0;
    s_context.applied_gyro_correction = 0;
    s_context.observer_valid = false;
    s_context.state_ticks = 0U;
    s_context.left_confirm_ticks = 0U;
    s_context.right_confirm_ticks = 0U;
    s_context.recovery_ticks = 0U;
    s_context.final_align_ticks = 0U;
    s_context.final_center_ticks = 0U;
    s_context.intersection_count = 0U;
    s_context.straight_rearm_ticks = 0U;
    s_context.run_ticks = 0U;
    s_context.lap_ticks = 0U;
    s_context.last_lap_ms = 0U;
    s_context.total_corner_count = 0U;
    s_context.last_left_target = configured_base_target();
    s_context.last_right_target = configured_base_target();
    s_context.turn_angle_mdeg = 0;
    s_context.turn_left_encoder_start = 0;
    s_context.turn_right_encoder_start = 0;
    s_context.turn_angle_valid = false;
    s_context.turn_drive_started = false;
    s_context.corner_count = 0U;
    s_context.completed_laps = 0U;
}

void line_controller_set_running(bool running)
{
    if (!running) {
        s_context.running = false;
        s_context.state = LINE_STATE_STOPPED;
        s_context.state_ticks = 0U;
        s_context.recovery_ticks = 0U;
        return;
    }

    line_controller_reset();
    s_context.running = true;
    s_context.state = LINE_STATE_NORMAL;
}

line_control_output_t line_controller_update(const line_observation_t *observation,
                                             int32_t gyro_correction,
                                             int32_t gyro_z_mdps,
                                             bool gyro_angle_available,
                                             int32_t left_encoder_total,
                                             int32_t right_encoder_total)
{
    line_control_output_t output;
    bool left_evidence;
    bool right_evidence;
    bool broad_corner_signature;
    bool fast_left_approach;
    bool fast_right_approach;

    if (!s_context.running) {
        return stopped_output(LINE_STATE_STOPPED);
    }

    s_context.run_ticks++;
    s_context.lap_ticks++;
    s_context.state_ticks++;
    s_context.applied_gyro_correction = 0;
    if (observation->line_detected) {
        s_context.last_error = observation->position_error;
    }

    if ((s_context.state == LINE_STATE_HARD_LEFT) ||
        (s_context.state == LINE_STATE_HARD_RIGHT)) {
        bool is_left = (s_context.state == LINE_STATE_HARD_LEFT);
        uint32_t outer_distance;
        bool encoder_gate;

        if (!s_context.turn_drive_started &&
            ((average_encoder_distance(left_encoder_total,
                                       right_encoder_total) >=
              HARD_TURN_ENTRY_ENCODER_COUNTS) ||
             (s_context.state_ticks >= HARD_TURN_ENTRY_TIMEOUT_TICKS))) {
            s_context.turn_drive_started = true;
            s_context.turn_left_encoder_start = left_encoder_total;
            s_context.turn_right_encoder_start = right_encoder_total;
            s_context.recovery_ticks = 0U;
        }

        integrate_turn_angle(gyro_z_mdps, gyro_angle_available);
        outer_distance = outer_encoder_distance(is_left,
                                                left_encoder_total,
                                                right_encoder_total);
        encoder_gate = s_context.turn_drive_started &&
                       (outer_distance >=
                        HARD_TURN_MIN_OUTER_ENCODER_COUNTS);
        if (encoder_gate && center_reacquired(observation)) {
            s_context.recovery_ticks++;
        } else {
            s_context.recovery_ticks = 0U;
        }
        if (s_context.recovery_ticks >= HARD_TURN_RECOVERY_CONFIRM_TICKS) {
            bool defer_final_stop = pending_lap_is_final();
            prepare_normal_reentry(observation->raw_position_error);
            if (defer_final_stop) {
                /*
                 * Do not stop on the first center hit of the last corner.
                 * That hit occurs while the chassis is still roughly halfway
                 * through the turn.  Normal line following finishes the turn,
                 * then the stable-center gate below completes the race.
                 */
                s_context.final_stop_pending = true;
                s_context.final_align_ticks = 0U;
                s_context.final_center_ticks = 0U;
            } else if (finish_pending_lap()) {
                s_context.running = false;
                return stopped_output(LINE_STATE_COMPLETE);
            }
            return normal_output(observation->raw_position_error,
                                 gyro_correction);
        }
        if (s_context.turn_drive_started &&
            (outer_distance > HARD_TURN_MAX_OUTER_ENCODER_COUNTS)) {
            output = stopped_output(LINE_STATE_FAULT);
            output.fault = ROBOT_FAULT_HARD_TURN_TIMEOUT;
            return output;
        }
        if (s_context.state_ticks > HARD_TURN_TIMEOUT_TICKS) {
            output = stopped_output(LINE_STATE_FAULT);
            output.fault = ROBOT_FAULT_HARD_TURN_TIMEOUT;
            return output;
        }
        return hard_turn_output(is_left);
    }

    if ((s_context.state == LINE_STATE_LOST_GRACE) ||
        (s_context.state == LINE_STATE_LOST_SEARCH_LEFT) ||
        (s_context.state == LINE_STATE_LOST_SEARCH_RIGHT)) {
        if (observation->line_detected) {
            s_context.recovery_ticks++;
            if (s_context.recovery_ticks >= LOST_LINE_RECOVERY_CONFIRM_TICKS) {
                prepare_normal_reentry(observation->raw_position_error);
                return normal_output(observation->raw_position_error,
                                     gyro_correction);
            }
        } else {
            s_context.recovery_ticks = 0U;
        }
        if (s_context.state_ticks > LOST_LINE_STOP_TICKS) {
            output = stopped_output(LINE_STATE_FAULT);
            output.fault = ROBOT_FAULT_LINE_LOST_TIMEOUT;
            return output;
        }
        return lost_output(prefer_left_search());
    }

    if (!observation->line_detected) {
        s_context.state = LINE_STATE_LOST_GRACE;
        s_context.state_ticks = 1U;
        s_context.recovery_ticks = 0U;
        return lost_output(prefer_left_search());
    }

    if (s_context.final_stop_pending) {
        if (s_context.final_align_ticks < UINT32_MAX) {
            s_context.final_align_ticks++;
        }
        if ((s_context.final_align_ticks >= FINAL_LAP_ALIGN_MIN_TICKS) &&
            center_reacquired(observation) &&
            (abs_i32(observation->position_error) <=
             FINAL_LAP_ALIGN_MAX_ERROR)) {
            if (s_context.final_center_ticks < UINT32_MAX) {
                s_context.final_center_ticks++;
            }
        } else {
            s_context.final_center_ticks = 0U;
        }

        if (s_context.final_center_ticks >= FINAL_LAP_ALIGN_CONFIRM_TICKS) {
            s_context.final_stop_pending = false;
            if (finish_pending_lap()) {
                s_context.running = false;
                return stopped_output(LINE_STATE_COMPLETE);
            }
        }
    }

    /*
     * A sharp corner often crosses the center sensors and then touches the
     * left sensors again while the chassis is still settling.  Do not count
     * that as a second corner.  A new corner is armed only after a sustained
     * straight segment with small position error.
     */
    if (!s_context.corner_armed) {
        if (!observation->hard_left_detected &&
            !observation->hard_right_detected &&
            !observation->intersection_detected &&
            (abs_i32(observation->position_error) <=
             HARD_TURN_REARM_MAX_ERROR)) {
            s_context.straight_rearm_ticks++;
            if (s_context.straight_rearm_ticks >=
                HARD_TURN_REARM_STRAIGHT_TICKS) {
                s_context.corner_armed = true;
                s_context.straight_rearm_ticks = 0U;
            }
        } else {
            s_context.straight_rearm_ticks = 0U;
        }
    }

    /*
     * Two adjacent outer sensors are also the normal signature of a smooth
     * curve. The previous implementation treated that as a square corner,
     * stopped the inner wheel and then remained locked in HARD_LEFT/RIGHT.
     *
     * A real right-angle corner either sweeps rapidly toward the outer edge
     * or presents a wider black region. Slow two-sensor edge motion stays
     * in the continuous centroid/PID path; if the line really disappears,
     * the direction-aware lost-line recovery still handles it safely.
     */
    broad_corner_signature =
        (observation->active_count >= HARD_TURN_BROAD_MIN_ACTIVE) &&
        !observation->intersection_detected;
    fast_left_approach =
        s_context.observer_valid &&
        (s_context.observer_rate <= -HARD_TURN_MIN_APPROACH_RATE);
    fast_right_approach =
        s_context.observer_valid &&
        (s_context.observer_rate >= HARD_TURN_MIN_APPROACH_RATE);

    left_evidence = s_context.corner_armed &&
                    observation->hard_left_detected &&
                    (observation->position_error <=
                     -HARD_TURN_MIN_ABS_ERROR) &&
                    (fast_left_approach || broad_corner_signature);
    right_evidence = s_context.corner_armed &&
                     observation->hard_right_detected &&
                     (observation->position_error >=
                      HARD_TURN_MIN_ABS_ERROR) &&
                     (fast_right_approach || broad_corner_signature);
    if (left_evidence) {
        s_context.left_confirm_ticks++;
    } else {
        s_context.left_confirm_ticks = 0U;
    }
    if (right_evidence) {
        s_context.right_confirm_ticks++;
    } else {
        s_context.right_confirm_ticks = 0U;
    }

    if (s_context.left_confirm_ticks >= HARD_TURN_CONFIRM_TICKS) {
        enter_hard_turn(true, left_encoder_total, right_encoder_total);
        return hard_turn_output(true);
    }
    if (s_context.right_confirm_ticks >= HARD_TURN_CONFIRM_TICKS) {
        enter_hard_turn(false, left_encoder_total, right_encoder_total);
        return hard_turn_output(false);
    }

    if (observation->intersection_detected) {
        if (s_context.state != LINE_STATE_INTERSECTION) {
            s_context.intersection_count++;
        }
        s_context.state = LINE_STATE_INTERSECTION;
        output.left_target = INTERSECTION_TARGET_Q8;
        output.right_target = INTERSECTION_TARGET_Q8;
        output.correction = 0;
        output.state = LINE_STATE_INTERSECTION;
        output.fault = ROBOT_FAULT_NONE;
        s_context.last_left_target = output.left_target;
        s_context.last_right_target = output.right_target;
        s_context.observer_valid = false;
        s_context.observer_position = 0;
        s_context.observer_rate = 0;
        s_context.error_integral = 0;
        s_context.last_correction = 0;
        return output;
    }

    s_context.state = LINE_STATE_NORMAL;
    return normal_output(observation->raw_position_error, gyro_correction);
}

bool line_controller_set_target_laps(uint8_t laps)
{
    if ((laps < 1U) || (laps > TRACK_MAX_LAPS) || s_context.running) {
        return false;
    }
    s_target_laps = laps;
    s_context.completed_laps = 0U;
    s_context.corner_count = 0U;
    s_context.total_corner_count = 0U;
    s_context.lap_pending = false;
    s_context.final_stop_pending = false;
    s_context.final_align_ticks = 0U;
    s_context.final_center_ticks = 0U;
    s_context.run_ticks = 0U;
    s_context.lap_ticks = 0U;
    s_context.last_lap_ms = 0U;
    return true;
}

uint8_t line_controller_get_target_laps(void)
{
    return s_target_laps;
}

uint8_t line_controller_get_completed_laps(void)
{
    return s_context.completed_laps;
}

bool line_controller_set_speed_level(uint8_t level)
{
    if ((level < LINE_SPEED_LEVEL_MIN) ||
        (level > LINE_SPEED_LEVEL_MAX) || s_context.running) {
        return false;
    }
    s_speed_level = level;
    return true;
}

uint8_t line_controller_get_speed_level(void)
{
    return s_speed_level;
}

uint8_t line_controller_get_corner_count(void)
{
    return s_context.corner_count;
}

uint32_t line_controller_get_total_corner_count(void)
{
    return s_context.total_corner_count;
}

uint32_t line_controller_get_intersection_count(void)
{
    return s_context.intersection_count;
}

uint32_t line_controller_get_run_time_ms(void)
{
    return s_context.run_ticks * (CONTROL_PERIOD_US / 1000U);
}

uint32_t line_controller_get_last_lap_ms(void)
{
    return s_context.last_lap_ms;
}

int32_t line_controller_get_turn_angle_mdeg(void)
{
    return s_context.turn_angle_mdeg;
}

int32_t line_controller_get_observed_error(void)
{
    return s_context.observer_valid ? s_context.observer_position : 0;
}

int32_t line_controller_get_observed_rate(void)
{
    return s_context.observer_valid ? s_context.observer_rate : 0;
}

int32_t line_controller_get_applied_gyro_correction(void)
{
    return s_context.applied_gyro_correction;
}
