#ifndef TEST_CONFIG_H
#define TEST_CONFIG_H

#include <stdint.h>

#define TEST_CPU_CLOCK_HZ                  (32000000UL)
#define TEST_UART_BAUD_RATE                (115200UL)
#define TEST_SAMPLE_PERIOD_MS              (50UL)
#define TEST_SAMPLE_RATE_HZ                (20UL)
#define TEST_ERROR_REPORT_PERIOD_MS        (1000UL)
#define TEST_RECOVERY_PERIOD_MS            (1000UL)
#define TEST_MAX_CONSECUTIVE_FAILURES      (5UL)
#define TEST_UART_RX_BUFFER_SIZE           (128U)
#define TEST_UART_COMMAND_SIZE             (64U)

/* Verified in the read-only reference project. AD0 selects 0x68/0x69. */
#define ICM42688_I2C_ADDRESS_LOW           (0x68U)
#define ICM42688_I2C_ADDRESS_HIGH          (0x69U)
#define ICM42688_WHO_AM_I_EXPECTED         (0x47U)

/* Reference-project settings: +/-500 dps, +/-4 g, 200 Hz ODR. */
#define ICM42688_ACCEL_LSB_PER_G            (8192L)
#define ICM42688_GYRO_MDPS_NUMERATOR        (1000000LL)
#define ICM42688_GYRO_MDPS_DENOMINATOR      (65536LL)
#define ICM42688_TEMPERATURE_OFFSET_X100    (2500L)
#define ICM42688_TEMPERATURE_NUMERATOR      (10000LL)
#define ICM42688_TEMPERATURE_DENOMINATOR    (13248LL)

#define ICM42688_PROBE_ROUNDS              (3U)
#define ICM42688_IO_RETRIES                (3U)
#define ICM42688_CLOCK_STRETCH_TIMEOUT      (10000UL)
#define ICM42688_BIT_DELAY_CYCLES           (160UL)
#define ICM42688_POWER_UP_DELAY_MS          (100UL)
#define ICM42688_RESET_DELAY_MS             (3UL)
#define ICM42688_REGISTER_DELAY_MS          (1UL)
#define ICM42688_GYRO_START_DELAY_MS        (50UL)
#define ICM42688_PROBE_RETRY_DELAY_MS       (10UL)
#define ICM42688_CALIBRATION_SAMPLES        (200U)
#define ICM42688_CALIBRATION_INTERVAL_MS    (10UL)

#endif
