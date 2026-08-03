#ifndef YAW_CONTROLLER_H
#define YAW_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t desired_rate_mrad_s;
    int32_t measured_rate_mrad_s;
    int32_t heading_error_mrad;
    int32_t correction_mm_s;
    int8_t gyro_sign;
    bool imu_used;
} yaw_control_status_t;

void yaw_controller_init(void);
void yaw_controller_reset(int32_t measured_yaw_mrad, bool angle_valid);
int32_t yaw_controller_update(int32_t desired_rate_mrad_s,
                              int32_t measured_rate_mrad_s,
                              int32_t measured_yaw_mrad,
                              bool angle_valid,
                              bool imu_fresh);
void yaw_controller_get_status(yaw_control_status_t *status);

#endif
