#ifndef ICM42688_H
#define ICM42688_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t accel_x_mg;
    int32_t accel_y_mg;
    int32_t accel_z_mg;
    int32_t gyro_x_mdps;
    int32_t gyro_y_mdps;
    int32_t gyro_z_mdps;
    int32_t temperature_mc;
    uint32_t sequence;
    uint8_t i2c_address;
    uint8_t who_am_i;
    bool calibrated;
} icm42688_sample_t;

typedef enum {
    ICM42688_ERROR_NONE = 0,
    ICM42688_ERROR_DISABLED,
    ICM42688_ERROR_NO_RESPONSE,
    ICM42688_ERROR_BAD_ID,
    ICM42688_ERROR_CONFIGURATION,
    ICM42688_ERROR_DATA_READ
} icm42688_error_t;

bool icm42688_init(void);
bool icm42688_probe(uint8_t *address, uint8_t *who_am_i);
bool icm42688_is_enabled(void);
bool icm42688_is_ready(void);
icm42688_error_t icm42688_get_last_error(void);
bool icm42688_service(void);
bool icm42688_service_gyro_z(void);
bool icm42688_take_sample(icm42688_sample_t *sample);
bool icm42688_get_sample(icm42688_sample_t *sample);
bool icm42688_calibrate_gyro(uint16_t sample_count);

#endif
