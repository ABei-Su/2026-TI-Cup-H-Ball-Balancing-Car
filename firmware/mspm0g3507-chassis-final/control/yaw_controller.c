#include <control/yaw_controller.h>

#include <common/math_utils.h>
#include <config/robot_config.h>

static int32_t s_filtered_rate;
static int64_t s_expected_heading_numerator;
static int64_t s_measured_heading_numerator;
static int32_t s_filtered_correction;
static int32_t s_sign_score;
static int8_t s_gyro_sign;
static yaw_control_status_t s_status;

void yaw_controller_init(void)
{
#if (ICM42688_AUTO_SIGN_ENABLED != 0)
    s_gyro_sign = 0;
#else
    s_gyro_sign = (ICM42688_GYRO_Z_REVERSED != 0) ? -1 : 1;
#endif
    s_sign_score = 0;
    yaw_controller_reset();
}

void yaw_controller_reset(void)
{
    s_filtered_rate = 0;
    s_expected_heading_numerator = 0;
    s_measured_heading_numerator = 0;
    s_filtered_correction = 0;
    s_status.desired_rate_mrad_s = 0;
    s_status.gyro_rate_mrad_s = 0;
    s_status.encoder_rate_mrad_s = 0;
    s_status.measured_rate_mrad_s = 0;
    s_status.heading_error_mrad = 0;
    s_status.correction_mm_s = 0;
    s_status.gyro_sign = s_gyro_sign;
    s_status.imu_used = false;
}

static void learn_gyro_sign(int32_t desired_rate_mrad_s,
                            int32_t gyro_rate_mrad_s)
{
#if (ICM42688_AUTO_SIGN_ENABLED != 0)
    if ((s_gyro_sign == 0) &&
        (abs_i32(desired_rate_mrad_s) >=
         ICM42688_SIGN_COMMAND_THRESHOLD_MRAD_S) &&
        (abs_i32(gyro_rate_mrad_s) >=
         ICM42688_SIGN_RATE_THRESHOLD_MRAD_S)) {
        bool same_sign =
            (desired_rate_mrad_s > 0) == (gyro_rate_mrad_s > 0);
        s_sign_score += same_sign ? 1 : -1;
        s_sign_score = clamp_i32(s_sign_score,
                                 -ICM42688_SIGN_LOCK_SCORE,
                                 ICM42688_SIGN_LOCK_SCORE);
        if (s_sign_score >= ICM42688_SIGN_LOCK_SCORE) {
            s_gyro_sign = 1;
        } else if (s_sign_score <= -ICM42688_SIGN_LOCK_SCORE) {
            s_gyro_sign = -1;
        }
    }
#else
    (void)desired_rate_mrad_s;
    (void)gyro_rate_mrad_s;
#endif
}

int32_t yaw_controller_update(int32_t desired_rate_mrad_s,
                              int32_t gyro_rate_mrad_s,
                              int32_t encoder_rate_mrad_s,
                              bool imu_fresh)
{
    int32_t fused_rate = encoder_rate_mrad_s;
    int32_t heading_error;
    int32_t rate_error;
    int32_t correction_rate;
    int32_t correction_mm_s;
    bool use_gyro = false;

    if (imu_fresh) {
        learn_gyro_sign(desired_rate_mrad_s, gyro_rate_mrad_s);
        if (s_gyro_sign != 0) {
            int32_t signed_gyro_rate = gyro_rate_mrad_s * s_gyro_sign;
            fused_rate = (int32_t)(
                ((int64_t)signed_gyro_rate * YAW_GYRO_WEIGHT_Q10 +
                 (int64_t)encoder_rate_mrad_s *
                    (1024L - YAW_GYRO_WEIGHT_Q10)) / 1024LL);
            gyro_rate_mrad_s = signed_gyro_rate;
            use_gyro = true;
        }
    }

    s_filtered_rate += (fused_rate - s_filtered_rate) /
                       (int32_t)ICM42688_RATE_FILTER_TICKS;
    s_expected_heading_numerator +=
        (int64_t)desired_rate_mrad_s * CONTROL_PERIOD_US;
    s_measured_heading_numerator +=
        (int64_t)s_filtered_rate * CONTROL_PERIOD_US;
    heading_error = (int32_t)(
        (s_expected_heading_numerator - s_measured_heading_numerator) /
        1000000LL);
    heading_error = clamp_i32(heading_error,
                              -YAW_HEADING_ERROR_LIMIT_MRAD,
                              YAW_HEADING_ERROR_LIMIT_MRAD);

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
        int32_t delta = correction_mm_s - s_filtered_correction;
        int32_t step = delta / (int32_t)YAW_CORRECTION_FILTER_TICKS;
        s_filtered_correction += (step == 0) ? delta : step;
    }

    s_status.desired_rate_mrad_s = desired_rate_mrad_s;
    s_status.gyro_rate_mrad_s = gyro_rate_mrad_s;
    s_status.encoder_rate_mrad_s = encoder_rate_mrad_s;
    s_status.measured_rate_mrad_s = s_filtered_rate;
    s_status.heading_error_mrad = heading_error;
    s_status.correction_mm_s = s_filtered_correction;
    s_status.gyro_sign = s_gyro_sign;
    s_status.imu_used = use_gyro;
    return s_filtered_correction;
}

void yaw_controller_get_status(yaw_control_status_t *status)
{
    if (status != 0) {
        *status = s_status;
    }
}
