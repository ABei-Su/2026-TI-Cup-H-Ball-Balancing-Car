#ifndef ICM42688_H
#define ICM42688_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ICM42688_ERROR_NONE = 0,
    ICM42688_ERROR_NO_RESPONSE,
    ICM42688_ERROR_BAD_ID,
    ICM42688_ERROR_CONFIGURATION,
    ICM42688_ERROR_DATA_READ,
    ICM42688_ERROR_ARGUMENT
} icm42688_error_t;

typedef struct {
    int16_t accel_x_raw;
    int16_t accel_y_raw;
    int16_t accel_z_raw;
    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;
    int16_t temperature_raw;
    int32_t accel_x_mg;
    int32_t accel_y_mg;
    int32_t accel_z_mg;
    int32_t gyro_x_mdps;
    int32_t gyro_y_mdps;
    int32_t gyro_z_mdps;
    int32_t temperature_c_x100;
    uint32_t timestamp_ms;
    bool valid;
} icm42688_sample_t;

bool icm42688_init(void);
bool icm42688_read_who_am_i(uint8_t *address, uint8_t *who_am_i);
bool icm42688_read_sample(icm42688_sample_t *sample, uint32_t timestamp_ms);
bool icm42688_calibrate_gyro(uint16_t sample_count,
                            int32_t *bias_x_raw,
                            int32_t *bias_y_raw,
                            int32_t *bias_z_raw);
bool icm42688_is_ready(void);
uint8_t icm42688_address(void);
uint8_t icm42688_who_am_i(void);
icm42688_error_t icm42688_last_error(void);

#endif
