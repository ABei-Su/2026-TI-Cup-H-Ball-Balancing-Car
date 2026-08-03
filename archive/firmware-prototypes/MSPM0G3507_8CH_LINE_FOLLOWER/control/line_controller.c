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
    int32_t previous_error;
    int32_t derivative_filtered;
    int32_t last_correction;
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
    bool turn_angle_valid;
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

static void prepare_normal_reentry(int32_t raw_error)
{
    s_context.previous_error = shape_error(raw_error);
    s_context.derivative_filtered = 0;
    s_context.last_correction = 0;
    s_context.state = LINE_STATE_NORMAL;
    s_context.state_ticks = 0U;
    s_context.recovery_ticks = 0U;
}

static line_control_output_t normal_output(int32_t raw_error,
                                           int32_t gyro_correction)
{
    line_control_output_t output;
    int32_t error = shape_error(raw_error);
    int32_t derivative_raw = clamp_i32(error - s_context.previous_error,
                                       -LINE_DERIVATIVE_LIMIT,
                                       LINE_DERIVATIVE_LIMIT);
    int32_t derivative;
    int32_t base_target;
    int32_t correction;
    int32_t dynamic_limit;
    int32_t error_for_speed = abs_i32(error);
    int64_t pd_numerator;
    int64_t reduction;

    s_context.previous_error = error;
    s_context.derivative_filtered +=
        (derivative_raw - s_context.derivative_filtered) /
        LINE_DERIVATIVE_FILTER_DIVISOR;
    derivative = clamp_i32(s_context.derivative_filtered,
                           -LINE_DERIVATIVE_LIMIT,
                           LINE_DERIVATIVE_LIMIT);
    pd_numerator = ((int64_t)LINE_KP * error) +
                   ((int64_t)LINE_KD * derivative);
    correction = (int32_t)(pd_numerator / LINE_OUTPUT_DIVISOR);
    correction += gyro_correction;

    if (error_for_speed > LINE_SPEED_ERROR_FULL_SCALE) {
        error_for_speed = LINE_SPEED_ERROR_FULL_SCALE;
    }
    base_target = configured_base_target();
    reduction = ((int64_t)(base_target - LINE_MIN_TARGET_Q8) *
                 error_for_speed) / LINE_SPEED_ERROR_FULL_SCALE;
    base_target -= (int32_t)reduction;
    base_target = clamp_i32(base_target, LINE_MIN_TARGET_Q8,
                            configured_base_target());

    /* Normal tracking never reverses a wheel; pivoting is corner-only. */
    dynamic_limit = base_target - LINE_NORMAL_INNER_MIN_Q8;
    if (dynamic_limit > LINE_MAX_CORRECTION_Q8) {
        dynamic_limit = LINE_MAX_CORRECTION_Q8;
    }
    correction = clamp_i32(correction,
        s_context.last_correction - LINE_CORRECTION_SLEW_Q8,
        s_context.last_correction + LINE_CORRECTION_SLEW_Q8);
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
     * kept pivoting.  The gyro angle gate in the caller already rejects the
     * old line, so accept a compact center pattern even with a stale edge bit.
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

static line_control_output_t hard_turn_output(bool left_turn)
{
    line_control_output_t output;

    if (s_context.state_ticks <= HARD_TURN_FORWARD_TICKS) {
        /* Move the sensor axle just past the square corner before steering. */
        output.left_target = HARD_TURN_FORWARD_Q8;
        output.right_target = HARD_TURN_FORWARD_Q8;
    } else {
        /*
         * Square corner: hold the inner wheel at zero speed and drive only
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

static void enter_hard_turn(bool left_turn)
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
    s_context.total_corner_count++;
    s_context.corner_count++;
    if (s_context.corner_count >= TRACK_CORNERS_PER_LAP) {
        s_context.corner_count = 0U;
        s_context.lap_pending = true;
    }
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
#if (TRACK_COUNTERCLOCKWISE != 0)
    /* Only strong right-edge evidence may override the known left-turn map. */
    return s_context.last_error <= LOST_LINE_RIGHT_BIAS_ERROR;
#else
    return s_context.last_error < 0;
#endif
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
    s_context.previous_error = 0;
    s_context.derivative_filtered = 0;
    s_context.last_correction = 0;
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
    s_context.turn_angle_valid = false;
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
                                             bool gyro_angle_available)
{
    line_control_output_t output;
    bool left_evidence;

    if (!s_context.running) {
        return stopped_output(LINE_STATE_STOPPED);
    }

    s_context.run_ticks++;
    s_context.lap_ticks++;
    s_context.state_ticks++;
    if (observation->line_detected) {
        s_context.last_error = observation->position_error;
    }

    if ((s_context.state == LINE_STATE_HARD_LEFT) ||
        (s_context.state == LINE_STATE_HARD_RIGHT)) {
        bool is_left = (s_context.state == LINE_STATE_HARD_LEFT);
        bool angle_gate;
        integrate_turn_angle(gyro_z_mdps, gyro_angle_available);
        angle_gate = !gyro_angle_available ||
            !s_context.turn_angle_valid ||
            (s_context.turn_angle_mdeg >= GYRO_TURN_MIN_REACQUIRE_MDEG);
        if ((s_context.state_ticks > HARD_TURN_FORWARD_TICKS) &&
            angle_gate && center_reacquired(observation)) {
            s_context.recovery_ticks++;
        } else {
            s_context.recovery_ticks = 0U;
        }
        if (s_context.recovery_ticks >= HARD_TURN_RECOVERY_CONFIRM_TICKS) {
            bool defer_final_stop = pending_lap_is_final();
            prepare_normal_reentry(observation->position_error);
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
            return normal_output(observation->position_error, gyro_correction);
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
                prepare_normal_reentry(observation->position_error);
                return normal_output(observation->position_error,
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
     * A square corner often crosses the center sensors and then touches the
     * left sensors again while the chassis is still settling.  Do not count
     * that as a second corner.  A new corner is armed only after a sustained
     * straight segment with small position error.
     */
    if (!s_context.corner_armed) {
        if (!observation->hard_left_detected &&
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

    left_evidence = s_context.corner_armed &&
                    observation->hard_left_detected;
#if (TRACK_COUNTERCLOCKWISE != 0)
    left_evidence = left_evidence ||
        (s_context.corner_armed && observation->intersection_detected);
#endif
    if (left_evidence) {
        s_context.left_confirm_ticks++;
    } else {
        s_context.left_confirm_ticks = 0U;
    }
    if (observation->hard_right_detected) {
        s_context.right_confirm_ticks++;
    } else {
        s_context.right_confirm_ticks = 0U;
    }

    if (s_context.left_confirm_ticks >= HARD_TURN_CONFIRM_TICKS) {
        enter_hard_turn(true);
        return hard_turn_output(true);
    }
#if (TRACK_COUNTERCLOCKWISE == 0)
    if (s_context.right_confirm_ticks >= HARD_TURN_CONFIRM_TICKS) {
        enter_hard_turn(false);
        return hard_turn_output(false);
    }
#endif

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
        s_context.previous_error = 0;
        s_context.derivative_filtered = 0;
        s_context.last_correction = 0;
        return output;
    }

    s_context.state = LINE_STATE_NORMAL;
    return normal_output(observation->position_error, gyro_correction);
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
