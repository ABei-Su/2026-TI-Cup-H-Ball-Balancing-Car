#include <control/yaw_controller.h>

#include <common/math_utils.h>
#include <config/robot_config.h>

#define PI_MRAD 3142L
#define TWO_PI_MRAD 6283L

static int32_t s_filtered_rate;
static int32_t s_expected_heading;
/*
 * Accumulate desired heading before division.  Dividing every 5 ms used to
 * truncate e.g. 500 mrad/s to 2 mrad/tick instead of 2.5 mrad/tick, losing
 * 20 percent of a slow turn and making differently shaped corners disagree.
 */
static int64_t s_expected_heading_numerator;
static int32_t s_measured_heading;
static int32_t s_last_yaw;
static int32_t s_filtered_correction;
static int32_t s_sign_score;
static int8_t s_gyro_sign;
static bool s_have_angle;
static yaw_control_status_t s_status;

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

void yaw_controller_init(void)
{
#if (JY61P_AUTO_SIGN_ENABLED != 0)
    s_gyro_sign = 0;
#else
    s_gyro_sign = (JY61P_GYRO_Z_REVERSED != 0) ? -1 : 1;
#endif
    s_sign_score = 0;
    yaw_controller_reset(0, false);
}

void yaw_controller_reset(int32_t measured_yaw_mrad, bool angle_valid)
{
    s_filtered_rate = 0;
    s_expected_heading = 0;
    s_expected_heading_numerator = 0;
    s_measured_heading = 0;
    s_last_yaw = measured_yaw_mrad;
    s_filtered_correction = 0;
    s_have_angle = angle_valid;
    s_status.desired_rate_mrad_s = 0;
    s_status.measured_rate_mrad_s = 0;
    s_status.heading_error_mrad = 0;
    s_status.correction_mm_s = 0;
    s_status.gyro_sign = s_gyro_sign;
    s_status.imu_used = false;
}

int32_t yaw_controller_update(int32_t desired_rate_mrad_s,
                              int32_t measured_rate_mrad_s,
                              int32_t measured_yaw_mrad,
                              bool angle_valid,
                              bool imu_fresh)
{
    int32_t heading_error = 0;
    int32_t rate_error;
    int32_t correction_rate;
    int32_t correction_mm_s;

    s_status.desired_rate_mrad_s = desired_rate_mrad_s;
    if (!imu_fresh) {
        s_status.measured_rate_mrad_s = 0;
        s_status.heading_error_mrad = 0;
        s_status.correction_mm_s = 0;
        s_status.gyro_sign = s_gyro_sign;
        s_status.imu_used = false;
        s_filtered_correction = 0;
        s_have_angle = false;
        return 0;
    }

#if (JY61P_AUTO_SIGN_ENABLED != 0)
    if ((s_gyro_sign == 0) &&
        ((desired_rate_mrad_s >= JY61P_SIGN_COMMAND_THRESHOLD_MRAD_S) ||
         (desired_rate_mrad_s <= -JY61P_SIGN_COMMAND_THRESHOLD_MRAD_S)) &&
        ((measured_rate_mrad_s >= JY61P_SIGN_RATE_THRESHOLD_MRAD_S) ||
         (measured_rate_mrad_s <= -JY61P_SIGN_RATE_THRESHOLD_MRAD_S))) {
        bool same_sign =
            (desired_rate_mrad_s > 0) == (measured_rate_mrad_s > 0);
        s_sign_score += same_sign ? 1 : -1;
        s_sign_score = clamp_i32(s_sign_score,
                                 -JY61P_SIGN_LOCK_SCORE,
                                 JY61P_SIGN_LOCK_SCORE);
        if (s_sign_score >= JY61P_SIGN_LOCK_SCORE) {
            s_gyro_sign = 1;
        } else if (s_sign_score <= -JY61P_SIGN_LOCK_SCORE) {
            s_gyro_sign = -1;
        }
    }
    if (s_gyro_sign == 0) {
        s_status.measured_rate_mrad_s = measured_rate_mrad_s;
        s_status.heading_error_mrad = 0;
        s_status.correction_mm_s = 0;
        s_status.gyro_sign = 0;
        s_status.imu_used = false;
        s_filtered_rate = 0;
        s_filtered_correction = 0;
        s_have_angle = false;
        return 0;
    }
#endif
    measured_rate_mrad_s *= s_gyro_sign;
    measured_yaw_mrad *= s_gyro_sign;

    s_filtered_rate += (measured_rate_mrad_s - s_filtered_rate) /
                       (int32_t)JY61P_RATE_FILTER_TICKS;
    s_expected_heading_numerator +=
        (int64_t)desired_rate_mrad_s * (int64_t)CONTROL_PERIOD_US;
    s_expected_heading = (int32_t)(
        s_expected_heading_numerator / 1000000LL);

    if (angle_valid) {
        if (!s_have_angle) {
            s_last_yaw = measured_yaw_mrad;
            s_measured_heading = s_expected_heading;
            s_have_angle = true;
        } else {
            s_measured_heading += wrap_delta(measured_yaw_mrad - s_last_yaw);
            s_last_yaw = measured_yaw_mrad;
        }
        heading_error = clamp_i32(s_expected_heading - s_measured_heading,
                                  -YAW_HEADING_ERROR_LIMIT_MRAD,
                                  YAW_HEADING_ERROR_LIMIT_MRAD);
    }

    rate_error = desired_rate_mrad_s - s_filtered_rate;
    correction_rate =
        (rate_error * YAW_RATE_KP_Q10) / 1024L +
        (heading_error * YAW_HEADING_KP_Q10) / 1024L;
    correction_mm_s = (int32_t)(
        ((int64_t)correction_rate * FOLLOWER_TRACK_WIDTH_MM) / 2000LL);
    correction_mm_s = clamp_i32(correction_mm_s,
                                -YAW_CORRECTION_MAX_MM_S,
                                YAW_CORRECTION_MAX_MM_S);
    {
        int32_t correction_delta = correction_mm_s - s_filtered_correction;
        int32_t correction_step = correction_delta /
                                  (int32_t)YAW_CORRECTION_FILTER_TICKS;
        if (correction_step == 0) {
            s_filtered_correction = correction_mm_s;
        } else {
            s_filtered_correction += correction_step;
        }
        correction_mm_s = s_filtered_correction;
    }

    s_status.measured_rate_mrad_s = s_filtered_rate;
    s_status.heading_error_mrad = heading_error;
    s_status.correction_mm_s = correction_mm_s;
    s_status.gyro_sign = s_gyro_sign;
    s_status.imu_used = true;
    return correction_mm_s;
}

void yaw_controller_get_status(yaw_control_status_t *status)
{
    if (status != 0) {
        *status = s_status;
    }
}
