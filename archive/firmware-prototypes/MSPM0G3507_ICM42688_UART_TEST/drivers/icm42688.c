#include "drivers/icm42688.h"

#include <stddef.h>

#include "config/test_config.h"
#include "platform/delay.h"
#include "ti_msp_dl_config.h"

#define ICM42688_REG_DEVICE_CONFIG       (0x11U)
#define ICM42688_REG_TEMP_DATA1          (0x1DU)
#define ICM42688_REG_GYRO_DATA_X1        (0x25U)
#define ICM42688_REG_PWR_MGMT0           (0x4EU)
#define ICM42688_REG_GYRO_CONFIG0        (0x4FU)
#define ICM42688_REG_ACCEL_CONFIG0       (0x50U)
#define ICM42688_REG_GYRO_ACCEL_CONFIG0  (0x52U)
#define ICM42688_REG_WHO_AM_I            (0x75U)
#define ICM42688_REG_BANK_SEL            (0x76U)

#define ICM42688_SOFT_RESET              (0x01U)
#define ICM42688_SENSOR_OFF              (0x00U)
#define ICM42688_SENSOR_LOW_NOISE        (0x0FU)
/* Exact reference-project settings: +/-500 dps and 200 Hz ODR. */
#define ICM42688_GYRO_CONFIG_VALUE       (0x47U)
/* Exact reference-project settings: +/-4 g and 200 Hz ODR. */
#define ICM42688_ACCEL_CONFIG_VALUE      (0x47U)
/* Exact reference-project setting: 40 Hz gyro/accel UI low-pass filter. */
#define ICM42688_UI_FILTER_VALUE         (0x44U)

#define ICM42688_BB_PORT                 (GPIOA)
#define ICM42688_BB_SDA_PIN              (DL_GPIO_PIN_0)
#define ICM42688_BB_SCL_PIN              (DL_GPIO_PIN_1)

static bool s_ready;
static uint8_t s_address;
static uint8_t s_who_am_i;
static int32_t s_gyro_bias_x_raw;
static int32_t s_gyro_bias_y_raw;
static int32_t s_gyro_bias_z_raw;
static icm42688_error_t s_last_error;

static void bb_delay(void)
{
    delay_cycles(ICM42688_BIT_DELAY_CYCLES);
}

static void sda_low(void)
{
    DL_GPIO_clearPins(ICM42688_BB_PORT, ICM42688_BB_SDA_PIN);
    DL_GPIO_enableOutput(ICM42688_BB_PORT, ICM42688_BB_SDA_PIN);
}

static void sda_release(void)
{
    DL_GPIO_disableOutput(ICM42688_BB_PORT, ICM42688_BB_SDA_PIN);
}

static void scl_low(void)
{
    DL_GPIO_clearPins(ICM42688_BB_PORT, ICM42688_BB_SCL_PIN);
    DL_GPIO_enableOutput(ICM42688_BB_PORT, ICM42688_BB_SCL_PIN);
}

static void scl_release(void)
{
    DL_GPIO_disableOutput(ICM42688_BB_PORT, ICM42688_BB_SCL_PIN);
}

static bool sda_is_high(void)
{
    return DL_GPIO_readPins(ICM42688_BB_PORT, ICM42688_BB_SDA_PIN) != 0U;
}

static bool wait_scl_high(void)
{
    uint32_t timeout = ICM42688_CLOCK_STRETCH_TIMEOUT;

    scl_release();
    while (DL_GPIO_readPins(ICM42688_BB_PORT, ICM42688_BB_SCL_PIN) == 0U) {
        if (timeout == 0U) {
            return false;
        }
        timeout--;
    }
    return true;
}

static void bus_init(void)
{
    DL_I2C_disableController(ICM42688_I2C_INST);
    DL_GPIO_clearPins(ICM42688_BB_PORT,
                      ICM42688_BB_SDA_PIN | ICM42688_BB_SCL_PIN);
    DL_GPIO_initDigitalInputFeatures(GPIO_ICM42688_I2C_IOMUX_SDA,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(GPIO_ICM42688_I2C_IOMUX_SCL,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_disableOutput(ICM42688_BB_PORT,
                          ICM42688_BB_SDA_PIN | ICM42688_BB_SCL_PIN);
    bb_delay();
}

static void stop_condition(void)
{
    sda_low();
    bb_delay();
    (void)wait_scl_high();
    bb_delay();
    sda_release();
    bb_delay();
}

static bool start_condition(void)
{
    sda_release();
    if (!wait_scl_high()) {
        return false;
    }
    bb_delay();
    if (!sda_is_high()) {
        return false;
    }
    sda_low();
    bb_delay();
    scl_low();
    bb_delay();
    return true;
}

static bool write_byte(uint8_t value)
{
    uint8_t bit;

    for (bit = 0U; bit < 8U; bit++) {
        if ((value & 0x80U) != 0U) {
            sda_release();
        } else {
            sda_low();
        }
        bb_delay();
        if (!wait_scl_high()) {
            return false;
        }
        bb_delay();
        scl_low();
        bb_delay();
        value <<= 1U;
    }

    sda_release();
    bb_delay();
    if (!wait_scl_high()) {
        return false;
    }
    bb_delay();
    if (sda_is_high()) {
        scl_low();
        return false;
    }
    scl_low();
    bb_delay();
    return true;
}

static bool read_byte(uint8_t *value, bool acknowledge)
{
    uint8_t bit;
    uint8_t result = 0U;

    if (value == NULL) {
        return false;
    }
    sda_release();
    for (bit = 0U; bit < 8U; bit++) {
        result <<= 1U;
        bb_delay();
        if (!wait_scl_high()) {
            return false;
        }
        bb_delay();
        if (sda_is_high()) {
            result |= 1U;
        }
        scl_low();
        bb_delay();
    }

    if (acknowledge) {
        sda_low();
    } else {
        sda_release();
    }
    bb_delay();
    if (!wait_scl_high()) {
        return false;
    }
    bb_delay();
    scl_low();
    sda_release();
    bb_delay();
    *value = result;
    return true;
}

static void recover_bus(void)
{
    uint8_t pulse;

    bus_init();
    sda_release();
    for (pulse = 0U; (pulse < 9U) && !sda_is_high(); pulse++) {
        scl_low();
        bb_delay();
        (void)wait_scl_high();
        bb_delay();
    }
    stop_condition();
}

static bool write_register(uint8_t address, uint8_t reg, uint8_t value)
{
    bool ok = start_condition() &&
              write_byte((uint8_t)(address << 1U)) &&
              write_byte(reg) && write_byte(value);
    stop_condition();
    return ok;
}

static bool read_registers(uint8_t address, uint8_t reg,
                           uint8_t *data, uint16_t length)
{
    uint16_t index;
    bool ok;

    if ((data == NULL) || (length == 0U)) {
        return false;
    }
    ok = start_condition() &&
         write_byte((uint8_t)(address << 1U)) &&
         write_byte(reg) && start_condition() &&
         write_byte((uint8_t)((address << 1U) | 1U));
    for (index = 0U; ok && (index < length); index++) {
        ok = read_byte(&data[index], (index + 1U) < length);
    }
    stop_condition();
    return ok;
}

static bool read_registers_retry(uint8_t address, uint8_t reg,
                                 uint8_t *data, uint16_t length)
{
    uint8_t attempt;

    for (attempt = 0U; attempt < ICM42688_IO_RETRIES; attempt++) {
        if (read_registers(address, reg, data, length)) {
            return true;
        }
        recover_bus();
    }
    return false;
}

static bool probe_address(uint8_t address, uint8_t *who_am_i)
{
    uint8_t value = 0U;

    recover_bus();
    if (!read_registers_retry(address, ICM42688_REG_WHO_AM_I, &value, 1U)) {
        return false;
    }
    if (who_am_i != NULL) {
        *who_am_i = value;
    }
    return true;
}

static bool verify_register(uint8_t reg, uint8_t expected)
{
    uint8_t value = 0U;
    return read_registers_retry(s_address, reg, &value, 1U) &&
           (value == expected);
}

static int16_t make_i16_be(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8U) | data[1]);
}

static int32_t accel_raw_to_mg(int16_t raw)
{
    return ((int32_t)raw * 1000L) / ICM42688_ACCEL_LSB_PER_G;
}

static int32_t gyro_raw_to_mdps(int32_t raw)
{
    return (int32_t)(((int64_t)raw * ICM42688_GYRO_MDPS_NUMERATOR) /
                     ICM42688_GYRO_MDPS_DENOMINATOR);
}

static int32_t temperature_raw_to_c_x100(int16_t raw)
{
    return ICM42688_TEMPERATURE_OFFSET_X100 +
        (int32_t)(((int64_t)raw * ICM42688_TEMPERATURE_NUMERATOR) /
                  ICM42688_TEMPERATURE_DENOMINATOR);
}

bool icm42688_read_who_am_i(uint8_t *address, uint8_t *who_am_i)
{
    uint8_t value = 0U;
    uint8_t found_address = 0U;

    if ((address == NULL) || (who_am_i == NULL)) {
        s_last_error = ICM42688_ERROR_ARGUMENT;
        return false;
    }
    if ((s_address != 0U) && probe_address(s_address, &value)) {
        found_address = s_address;
    } else if (probe_address(ICM42688_I2C_ADDRESS_HIGH, &value)) {
        found_address = ICM42688_I2C_ADDRESS_HIGH;
    } else if (probe_address(ICM42688_I2C_ADDRESS_LOW, &value)) {
        found_address = ICM42688_I2C_ADDRESS_LOW;
    } else {
        *address = 0U;
        *who_am_i = 0xFFU;
        s_last_error = ICM42688_ERROR_NO_RESPONSE;
        return false;
    }
    *address = found_address;
    *who_am_i = value;
    s_address = found_address;
    s_who_am_i = value;
    s_last_error = (value == ICM42688_WHO_AM_I_EXPECTED) ?
        ICM42688_ERROR_NONE : ICM42688_ERROR_BAD_ID;
    return true;
}

bool icm42688_init(void)
{
    uint8_t round;

    s_ready = false;
    s_address = 0U;
    s_who_am_i = 0xFFU;
    s_gyro_bias_x_raw = 0;
    s_gyro_bias_y_raw = 0;
    s_gyro_bias_z_raw = 0;
    s_last_error = ICM42688_ERROR_NONE;
    delay_ms(ICM42688_POWER_UP_DELAY_MS);

    for (round = 0U; round < ICM42688_PROBE_ROUNDS; round++) {
        if (icm42688_read_who_am_i(&s_address, &s_who_am_i)) {
            break;
        }
        delay_ms(ICM42688_PROBE_RETRY_DELAY_MS);
    }
    if (s_address == 0U) {
        s_last_error = ICM42688_ERROR_NO_RESPONSE;
        return false;
    }
    if (s_who_am_i != ICM42688_WHO_AM_I_EXPECTED) {
        s_last_error = ICM42688_ERROR_BAD_ID;
        return false;
    }
    if (!write_register(s_address, ICM42688_REG_DEVICE_CONFIG,
                        ICM42688_SOFT_RESET)) {
        s_last_error = ICM42688_ERROR_CONFIGURATION;
        return false;
    }
    delay_ms(ICM42688_RESET_DELAY_MS);
    if (!read_registers_retry(s_address, ICM42688_REG_WHO_AM_I,
                              &s_who_am_i, 1U) ||
        (s_who_am_i != ICM42688_WHO_AM_I_EXPECTED) ||
        !write_register(s_address, ICM42688_REG_BANK_SEL, 0x00U) ||
        !write_register(s_address, ICM42688_REG_PWR_MGMT0,
                        ICM42688_SENSOR_OFF)) {
        s_last_error = ICM42688_ERROR_CONFIGURATION;
        return false;
    }
    delay_ms(ICM42688_REGISTER_DELAY_MS);
    if (!write_register(s_address, ICM42688_REG_GYRO_CONFIG0,
                        ICM42688_GYRO_CONFIG_VALUE) ||
        !write_register(s_address, ICM42688_REG_ACCEL_CONFIG0,
                        ICM42688_ACCEL_CONFIG_VALUE) ||
        !write_register(s_address, ICM42688_REG_GYRO_ACCEL_CONFIG0,
                        ICM42688_UI_FILTER_VALUE) ||
        !write_register(s_address, ICM42688_REG_PWR_MGMT0,
                        ICM42688_SENSOR_LOW_NOISE)) {
        s_last_error = ICM42688_ERROR_CONFIGURATION;
        return false;
    }
    delay_ms(ICM42688_GYRO_START_DELAY_MS);
    if (!verify_register(ICM42688_REG_WHO_AM_I,
                         ICM42688_WHO_AM_I_EXPECTED) ||
        !verify_register(ICM42688_REG_GYRO_CONFIG0,
                         ICM42688_GYRO_CONFIG_VALUE) ||
        !verify_register(ICM42688_REG_ACCEL_CONFIG0,
                         ICM42688_ACCEL_CONFIG_VALUE) ||
        !verify_register(ICM42688_REG_GYRO_ACCEL_CONFIG0,
                         ICM42688_UI_FILTER_VALUE) ||
        !verify_register(ICM42688_REG_PWR_MGMT0,
                         ICM42688_SENSOR_LOW_NOISE)) {
        s_last_error = ICM42688_ERROR_CONFIGURATION;
        return false;
    }
    s_ready = true;
    s_last_error = ICM42688_ERROR_NONE;
    return true;
}

bool icm42688_read_sample(icm42688_sample_t *sample, uint32_t timestamp_ms)
{
    uint8_t data[14];

    if (sample == NULL) {
        s_last_error = ICM42688_ERROR_ARGUMENT;
        return false;
    }
    sample->valid = false;
    if (!s_ready || !read_registers_retry(s_address,
            ICM42688_REG_TEMP_DATA1, data, (uint16_t)sizeof(data))) {
        s_last_error = ICM42688_ERROR_DATA_READ;
        return false;
    }
    sample->temperature_raw = make_i16_be(&data[0]);
    sample->accel_x_raw = make_i16_be(&data[2]);
    sample->accel_y_raw = make_i16_be(&data[4]);
    sample->accel_z_raw = make_i16_be(&data[6]);
    sample->gyro_x_raw = make_i16_be(&data[8]);
    sample->gyro_y_raw = make_i16_be(&data[10]);
    sample->gyro_z_raw = make_i16_be(&data[12]);
    sample->accel_x_mg = accel_raw_to_mg(sample->accel_x_raw);
    sample->accel_y_mg = accel_raw_to_mg(sample->accel_y_raw);
    sample->accel_z_mg = accel_raw_to_mg(sample->accel_z_raw);
    sample->gyro_x_mdps = gyro_raw_to_mdps(
        (int32_t)sample->gyro_x_raw - s_gyro_bias_x_raw);
    sample->gyro_y_mdps = gyro_raw_to_mdps(
        (int32_t)sample->gyro_y_raw - s_gyro_bias_y_raw);
    sample->gyro_z_mdps = gyro_raw_to_mdps(
        (int32_t)sample->gyro_z_raw - s_gyro_bias_z_raw);
    sample->temperature_c_x100 =
        temperature_raw_to_c_x100(sample->temperature_raw);
    sample->timestamp_ms = timestamp_ms;
    sample->valid = true;
    s_last_error = ICM42688_ERROR_NONE;
    return true;
}

bool icm42688_calibrate_gyro(uint16_t sample_count,
                            int32_t *bias_x_raw,
                            int32_t *bias_y_raw,
                            int32_t *bias_z_raw)
{
    uint16_t collected;
    int64_t sum_x = 0;
    int64_t sum_y = 0;
    int64_t sum_z = 0;

    if (!s_ready || (sample_count == 0U) || (bias_x_raw == NULL) ||
        (bias_y_raw == NULL) || (bias_z_raw == NULL)) {
        s_last_error = ICM42688_ERROR_ARGUMENT;
        return false;
    }
    for (collected = 0U; collected < sample_count; collected++) {
        uint8_t data[6];
        if (!read_registers_retry(s_address, ICM42688_REG_GYRO_DATA_X1,
                                  data, (uint16_t)sizeof(data))) {
            s_last_error = ICM42688_ERROR_DATA_READ;
            return false;
        }
        sum_x += make_i16_be(&data[0]);
        sum_y += make_i16_be(&data[2]);
        sum_z += make_i16_be(&data[4]);
        delay_ms(ICM42688_CALIBRATION_INTERVAL_MS);
    }
    s_gyro_bias_x_raw = (int32_t)(sum_x / sample_count);
    s_gyro_bias_y_raw = (int32_t)(sum_y / sample_count);
    s_gyro_bias_z_raw = (int32_t)(sum_z / sample_count);
    *bias_x_raw = s_gyro_bias_x_raw;
    *bias_y_raw = s_gyro_bias_y_raw;
    *bias_z_raw = s_gyro_bias_z_raw;
    s_last_error = ICM42688_ERROR_NONE;
    return true;
}

bool icm42688_is_ready(void)
{
    return s_ready;
}

uint8_t icm42688_address(void)
{
    return s_address;
}

uint8_t icm42688_who_am_i(void)
{
    return s_who_am_i;
}

icm42688_error_t icm42688_last_error(void)
{
    return s_last_error;
}
