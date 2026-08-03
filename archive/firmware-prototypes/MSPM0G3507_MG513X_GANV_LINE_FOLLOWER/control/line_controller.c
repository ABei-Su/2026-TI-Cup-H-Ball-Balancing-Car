#include <control/line_controller.h>

#include <common/math_utils.h>
#include <config/robot_config.h>

#define PI_MRAD 3142L
#define TWO_PI_MRAD 6283L
#define PI_SCALED_100000 314159L

static line_mode_t s_mode;
static int32_t s_filtered_error;
static int32_t s_previous_error;
static int32_t s_last_angular;
static int32_t s_corner_start_yaw;
static int32_t s_approach_left_start;
static int32_t s_approach_right_start;
static int32_t s_corner_left_start;
static int32_t s_corner_right_start;
static int8_t s_corner_sign;
static int8_t s_last_line_sign;
static uint16_t s_corner_ticks;
static uint16_t s_approach_ticks;
static uint16_t s_corner_settle_ticks;
static uint16_t s_corner_cooldown;
static uint16_t s_lost_ticks;
static uint8_t s_left_corner_ticks;
static uint8_t s_right_corner_ticks;
static uint8_t s_corner_exit_ticks;
static bool s_corner_have_yaw;
static bool s_running;

static int32_t wrap_delta(int32_t delta)
{
    while (delta > PI_MRAD) {
        delta -= TWO_PI_MRAD;
    }
    while (delta < -PI_MRAD) {
        delta += TWO_PI_MRAD;
    }
    return delta;
}

static uint32_t encoder_distance(int32_t current, int32_t start)
{
    int32_t delta = current - start;
    return (uint32_t)abs_i32(delta);
}

static uint32_t approach_encoder_distance(int32_t left_total,
                                          int32_t right_total)
{
    uint32_t left =
        encoder_distance(left_total, s_approach_left_start);
    uint32_t right =
        encoder_distance(right_total, s_approach_right_start);
    return (left + right) / 2U;
}

static int32_t corner_encoder_yaw_travelled(int32_t left_total,
                                             int32_t right_total)
{
    int64_t left_delta = (int64_t)left_total - s_corner_left_start;
    int64_t right_delta = (int64_t)right_total - s_corner_right_start;
    int64_t turn_counts = right_delta - left_delta;
    int64_t travelled =
        turn_counts * PI_SCALED_100000 * FOLLOWER_WHEEL_DIAMETER_MM;

    travelled /= (100LL * FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV *
                   FOLLOWER_TRACK_WIDTH_MM);
    travelled *= s_corner_sign;
    if (travelled < 0) {
        travelled = 0;
    } else if (travelled > TWO_PI_MRAD) {
        travelled = TWO_PI_MRAD;
    }
    return (int32_t)travelled;
}

static int32_t corner_yaw_travelled(int32_t yaw_mrad, bool yaw_valid,
                                    int32_t left_total,
                                    int32_t right_total)
{
    int32_t travelled;

    if (yaw_valid && s_corner_have_yaw) {
        travelled = wrap_delta(yaw_mrad - s_corner_start_yaw);
#if (JY61P_GYRO_Z_REVERSED != 0)
        travelled = -travelled;
#endif
        travelled *= s_corner_sign;
        if (travelled < 0) {
            travelled = 0;
        }
        return travelled;
    }
    return corner_encoder_yaw_travelled(left_total, right_total);
}

static void begin_corner_turn(int32_t yaw_mrad, bool yaw_valid,
                              int32_t left_encoder_total,
                              int32_t right_encoder_total)
{
    s_corner_start_yaw = yaw_mrad;
    s_corner_left_start = left_encoder_total;
    s_corner_right_start = right_encoder_total;
    s_corner_ticks = 0U;
    s_corner_exit_ticks = 0U;
    s_corner_settle_ticks = 0U;
    s_corner_have_yaw = yaw_valid;
    s_mode = (s_corner_sign > 0) ? LINE_MODE_CORNER_LEFT :
                                   LINE_MODE_CORNER_RIGHT;
}

static void enter_corner_approach(int8_t sign,
                                  int32_t left_encoder_total,
                                  int32_t right_encoder_total)
{
    s_corner_sign = sign;
    s_approach_left_start = left_encoder_total;
    s_approach_right_start = right_encoder_total;
    s_approach_ticks = 0U;
    s_mode = (sign > 0) ? LINE_MODE_APPROACH_LEFT :
                          LINE_MODE_APPROACH_RIGHT;
}

void line_controller_init(void)
{
    s_running = false;
    s_mode = LINE_MODE_STOP;
    s_filtered_error = 0;
    s_previous_error = 0;
    s_last_angular = 0;
    s_corner_start_yaw = 0;
    s_approach_left_start = 0;
    s_approach_right_start = 0;
    s_corner_left_start = 0;
    s_corner_right_start = 0;
    s_corner_sign = 1;
    s_last_line_sign = 1;
    s_corner_ticks = 0U;
    s_approach_ticks = 0U;
    s_corner_settle_ticks = 0U;
    s_corner_cooldown = 0U;
    s_lost_ticks = 0U;
    s_left_corner_ticks = 0U;
    s_right_corner_ticks = 0U;
    s_corner_exit_ticks = 0U;
    s_corner_have_yaw = false;
}

void line_controller_start(int32_t yaw_mrad, bool yaw_valid)
{
    s_running = true;
    s_mode = LINE_MODE_TRACK;
    s_filtered_error = 0;
    s_previous_error = 0;
    s_last_angular = 0;
    s_corner_start_yaw = yaw_mrad;
    s_corner_ticks = 0U;
    s_approach_ticks = 0U;
    s_corner_settle_ticks = 0U;
    s_corner_cooldown = 0U;
    s_lost_ticks = 0U;
    s_left_corner_ticks = 0U;
    s_right_corner_ticks = 0U;
    s_corner_exit_ticks = 0U;
    s_corner_have_yaw = yaw_valid;
}

void line_controller_stop(void)
{
    s_running = false;
    s_mode = LINE_MODE_STOP;
    s_last_angular = 0;
}

void line_controller_update(const ganv_line_sample_t *sample,
                            int32_t yaw_mrad, bool yaw_valid,
                            int32_t left_encoder_total,
                            int32_t right_encoder_total,
                            line_command_t *command)
{
    int32_t derivative = 0;
    int32_t angular = 0;
    int32_t linear = 0;
    int32_t travelled = 0;
    bool safety_stop = false;

    if ((sample == 0) || (command == 0)) {
        return;
    }
    if (!s_running) {
        command->mode = LINE_MODE_STOP;
        command->linear_mm_s = 0;
        command->angular_mrad_s = 0;
        command->filtered_error = s_filtered_error;
        command->derivative = 0;
        command->corner_yaw_mrad = 0;
        command->lost_ticks = s_lost_ticks;
        command->safety_stop = false;
        return;
    }

    if (s_corner_cooldown > 0U) {
        s_corner_cooldown--;
    }

    if ((s_mode == LINE_MODE_APPROACH_LEFT) ||
        (s_mode == LINE_MODE_APPROACH_RIGHT)) {
        uint32_t distance;

        s_approach_ticks++;
        distance = approach_encoder_distance(left_encoder_total,
                                             right_encoder_total);
        if ((distance >= CORNER_APPROACH_ENCODER_COUNTS) ||
            (s_approach_ticks >= CORNER_APPROACH_TIMEOUT_TICKS)) {
            begin_corner_turn(yaw_mrad, yaw_valid,
                              left_encoder_total, right_encoder_total);
        } else {
            s_last_angular = 0;
            command->mode = s_mode;
            command->linear_mm_s = CORNER_APPROACH_SPEED_MM_S;
            command->angular_mrad_s = 0;
            command->filtered_error = s_filtered_error;
            command->derivative = 0;
            command->corner_yaw_mrad = 0;
            command->lost_ticks = 0U;
            command->safety_stop = false;
            return;
        }
    }

    if ((s_mode == LINE_MODE_SETTLE_LEFT) ||
        (s_mode == LINE_MODE_SETTLE_RIGHT)) {
        s_corner_settle_ticks++;
        s_last_angular = 0;
        command->mode = s_mode;
        command->linear_mm_s = 0;
        command->angular_mrad_s = 0;
        command->filtered_error = s_filtered_error;
        command->derivative = 0;
        command->corner_yaw_mrad = corner_yaw_travelled(
            yaw_mrad, yaw_valid, left_encoder_total, right_encoder_total);
        command->lost_ticks = 0U;
        command->safety_stop = false;
        if (s_corner_settle_ticks < CORNER_SETTLE_TICKS) {
            return;
        }
        s_mode = LINE_MODE_TRACK;
        s_corner_cooldown = CORNER_COOLDOWN_TICKS;
        s_left_corner_ticks = 0U;
        s_right_corner_ticks = 0U;
        s_filtered_error = sample->line_valid ?
            sample->position : (s_last_line_sign * LINE_POSITION_MAX);
        s_previous_error = s_filtered_error;
    }

    if ((s_mode == LINE_MODE_CORNER_LEFT) ||
        (s_mode == LINE_MODE_CORNER_RIGHT)) {
        int32_t remaining;
        int32_t rate;

        s_corner_ticks++;
        travelled = corner_yaw_travelled(
            yaw_mrad, yaw_valid, left_encoder_total, right_encoder_total);
        if (travelled >= CORNER_TARGET_YAW_MRAD) {
            if (s_corner_exit_ticks < CORNER_EXIT_CONFIRM_TICKS) {
                s_corner_exit_ticks++;
            }
        } else {
            s_corner_exit_ticks = 0U;
        }

        if ((s_corner_exit_ticks >= CORNER_EXIT_CONFIRM_TICKS) ||
            (travelled >= CORNER_FORCE_EXIT_YAW_MRAD)) {
            s_mode = (s_corner_sign > 0) ? LINE_MODE_SETTLE_LEFT :
                                           LINE_MODE_SETTLE_RIGHT;
            s_corner_settle_ticks = 0U;
            s_last_angular = 0;
            command->mode = s_mode;
            command->linear_mm_s = 0;
            command->angular_mrad_s = 0;
            command->filtered_error = s_filtered_error;
            command->derivative = 0;
            command->corner_yaw_mrad = travelled;
            command->lost_ticks = 0U;
            command->safety_stop = false;
            return;
        } else if (s_corner_ticks >= CORNER_TIMEOUT_TICKS) {
            command->mode = LINE_MODE_LOST_STOP;
            command->linear_mm_s = 0;
            command->angular_mrad_s = 0;
            command->filtered_error = s_filtered_error;
            command->derivative = 0;
            command->corner_yaw_mrad = travelled;
            command->lost_ticks = s_lost_ticks;
            command->safety_stop = true;
            return;
        } else {
            remaining = CORNER_TARGET_YAW_MRAD - travelled;
            if (remaining < 0) {
                remaining = 0;
            }
            rate = (remaining * CORNER_RATE_KP_NUM) /
                   CORNER_RATE_KP_DEN;
            rate = clamp_i32(rate, CORNER_MIN_RATE_MRAD_S,
                             CORNER_MAX_RATE_MRAD_S);
            angular = s_corner_sign * rate;
            linear = CORNER_SPEED_MM_S;
            s_last_angular = angular;
            command->mode = s_mode;
            command->linear_mm_s = linear;
            command->angular_mrad_s = angular;
            command->filtered_error = s_filtered_error;
            command->derivative = 0;
            command->corner_yaw_mrad = travelled;
            command->lost_ticks = s_lost_ticks;
            command->safety_stop = false;
            return;
        }
    }

    /*
     * A square corner can appear as a wide outer-edge mask for only a few
     * milliseconds and then become 0x00 when the sensor passes the vertex.
     * Preserve that evidence and enter the straight approach immediately;
     * otherwise the generic lost-line search rotates the car before the
     * axle reaches the corner (observed as about 23 degrees of early turn).
     */
    if (!sample->line_valid && (s_corner_cooldown == 0U) &&
        (s_mode == LINE_MODE_TRACK) &&
        ((s_left_corner_ticks > 0U) || (s_right_corner_ticks > 0U))) {
        int8_t sign = (s_left_corner_ticks >= s_right_corner_ticks) ? 1 : -1;

        enter_corner_approach(sign, left_encoder_total,
                              right_encoder_total);
        s_last_angular = 0;
        command->mode = s_mode;
        command->linear_mm_s = CORNER_APPROACH_SPEED_MM_S;
        command->angular_mrad_s = 0;
        command->filtered_error = s_filtered_error;
        command->derivative = 0;
        command->corner_yaw_mrad = 0;
        command->lost_ticks = 0U;
        command->safety_stop = false;
        return;
    }

    if (!sample->line_valid) {
        if (s_lost_ticks < UINT16_MAX) {
            s_lost_ticks++;
        }
        s_mode = LINE_MODE_SEARCH;
        if (s_lost_ticks <= LINE_LOST_GRACE_TICKS) {
            linear = LINE_MIN_TRACK_SPEED_MM_S;
            angular = clamp_i32(s_last_angular,
                                -LINE_SEARCH_RATE_MRAD_S,
                                LINE_SEARCH_RATE_MRAD_S);
        } else if (s_lost_ticks < LINE_LOST_STOP_TICKS) {
            linear = LINE_SEARCH_SPEED_MM_S;
            angular = s_last_line_sign * LINE_SEARCH_RATE_MRAD_S;
        } else {
            linear = 0;
            angular = 0;
            safety_stop = true;
            s_mode = LINE_MODE_LOST_STOP;
        }
    } else {
        int32_t absolute_error;
        int32_t error_reduction;
        int32_t steer_reduction;
        bool left_evidence =
            ((sample->black_mask & LINE_LEFT_OUTER_MASK) != 0U) &&
            (sample->active_count >= CORNER_DETECT_MIN_CHANNELS) &&
            (sample->position <= -CORNER_DETECT_ERROR);
        bool right_evidence =
            ((sample->black_mask & LINE_RIGHT_OUTER_MASK) != 0U) &&
            (sample->active_count >= CORNER_DETECT_MIN_CHANNELS) &&
            (sample->position >= CORNER_DETECT_ERROR);

        s_lost_ticks = 0U;
        if (sample->position < -250) {
            s_last_line_sign = 1;  /* line left -> command left turn */
        } else if (sample->position > 250) {
            s_last_line_sign = -1; /* line right -> command right turn */
        }

        if ((s_corner_cooldown == 0U) && !sample->junction) {
            s_left_corner_ticks = left_evidence ?
                (uint8_t)(s_left_corner_ticks + 1U) : 0U;
            s_right_corner_ticks = right_evidence ?
                (uint8_t)(s_right_corner_ticks + 1U) : 0U;
            if (s_left_corner_ticks >= CORNER_DETECT_TICKS) {
                enter_corner_approach(1, left_encoder_total,
                                      right_encoder_total);
            } else if (s_right_corner_ticks >= CORNER_DETECT_TICKS) {
                enter_corner_approach(-1, left_encoder_total,
                                      right_encoder_total);
            }
            if ((s_mode == LINE_MODE_APPROACH_LEFT) ||
                (s_mode == LINE_MODE_APPROACH_RIGHT)) {
                angular = 0;
                linear = CORNER_APPROACH_SPEED_MM_S;
                s_last_angular = 0;
                command->mode = s_mode;
                command->linear_mm_s = linear;
                command->angular_mrad_s = angular;
                command->filtered_error = s_filtered_error;
                command->derivative = 0;
                command->corner_yaw_mrad = 0;
                command->lost_ticks = 0U;
                command->safety_stop = false;
                return;
            }
        } else {
            s_left_corner_ticks = 0U;
            s_right_corner_ticks = 0U;
        }

        s_mode = LINE_MODE_TRACK;
        if (!sample->junction) {
            s_filtered_error +=
                (sample->position - s_filtered_error) /
                LINE_ERROR_FILTER_DIVISOR;
            derivative = s_filtered_error - s_previous_error;
            s_previous_error = s_filtered_error;
            angular = -(
                (s_filtered_error * LINE_KP_NUM) / LINE_KP_DEN +
                (derivative * LINE_KD_NUM) / LINE_KD_DEN);
            angular = clamp_i32(angular, -LINE_MAX_STEER_MRAD_S,
                                LINE_MAX_STEER_MRAD_S);
        } else {
            /* Cross a wide black patch without inventing a new direction. */
            angular = clamp_i32(s_last_angular,
                                -LINE_SEARCH_RATE_MRAD_S,
                                LINE_SEARCH_RATE_MRAD_S);
        }
        absolute_error = abs_i32(s_filtered_error);
        error_reduction =
            (absolute_error * LINE_SPEED_REDUCTION_MAX_MM_S) /
            LINE_POSITION_MAX;
        steer_reduction =
            (abs_i32(angular) *
             LINE_STEER_SPEED_REDUCTION_MAX_MM_S) /
            LINE_MAX_STEER_MRAD_S;
        linear = LINE_CRUISE_SPEED_MM_S -
                 error_reduction - steer_reduction;
        linear = clamp_i32(linear, LINE_MIN_TRACK_SPEED_MM_S,
                           LINE_CRUISE_SPEED_MM_S);
    }

    s_last_angular = angular;
    command->mode = s_mode;
    command->linear_mm_s = linear;
    command->angular_mrad_s = angular;
    command->filtered_error = s_filtered_error;
    command->derivative = derivative;
    command->corner_yaw_mrad = travelled;
    command->lost_ticks = s_lost_ticks;
    command->safety_stop = safety_stop;
}
