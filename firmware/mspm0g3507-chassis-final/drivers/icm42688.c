#include "drivers/icm42688.h"

#include <stddef.h>

#include "config/robot_config.h"
#include "ti_msp_dl_config.h"

#define ICM42688_REG_DEVICE_CONFIG       0x11U
#define ICM42688_REG_TEMP_DATA1          0x1DU
#define ICM42688_REG_GYRO_DATA_X1        0x25U
#define ICM42688_REG_GYRO_DATA_Z1        0x29U
#define ICM42688_REG_PWR_MGMT0           0x4EU
#define ICM42688_REG_GYRO_CONFIG0        0x4FU
#define ICM42688_REG_ACCEL_CONFIG0       0x50U
#define ICM42688_REG_GYRO_ACCEL_CONFIG0  0x52U
#define ICM42688_REG_WHO_AM_I            0x75U
#define ICM42688_REG_BANK_SEL            0x76U

#define ICM42688_WHO_AM_I_VALUE          0x47U
#define ICM42688_SOFT_RESET              0x01U
#define ICM42688_SENSOR_OFF              0x00U
#define ICM42688_SENSOR_LOW_NOISE        0x0FU
/* +/-500 dps, 200 Hz; +/-4 g, 200 Hz. */
#define ICM42688_GYRO_CONFIG_VALUE       0x47U
#define ICM42688_ACCEL_CONFIG_VALUE      0x47U
/* 40 Hz gyro/accel UI low-pass at 200 Hz ODR; suppresses chassis vibration
 * before the 100 Hz software-I2C sampling and yaw fusion stages. */
#define ICM42688_UI_FILTER_VALUE          0x44U

#define ICM42688_POWERUP_DELAY_CYCLES    3200000U
#define ICM42688_RESET_DELAY_CYCLES      96000U
#define ICM42688_WRITE_DELAY_CYCLES      32000U
#define ICM42688_GYRO_START_CYCLES       1600000U
#define ICM42688_CAL_DELAY_CYCLES        320000U
#define ICM42688_PROBE_RETRY_CYCLES      320000U
#define ICM42688_PROBE_ROUNDS            3U
#define ICM42688_MAX_READ_ERRORS         5U
#define ICM42688_SERVICE_RETRIES         3U
#define ICM42688_BB_HALF_CYCLES          160U
#define ICM42688_BB_STRETCH_TIMEOUT      10000U

static bool s_ready;
static bool s_calibrated;
static bool s_sample_valid;
static bool s_sample_pending;
static uint8_t s_address;
static uint8_t s_who_am_i;
static uint8_t s_read_errors;
static uint32_t s_sequence;
static int32_t s_accel_x_mg;
static int32_t s_accel_y_mg;
static int32_t s_accel_z_mg;
static int32_t s_gyro_x_mdps;
static int32_t s_gyro_y_mdps;
static int32_t s_gyro_z_mdps;
static int32_t s_temperature_mc;
static int32_t s_gyro_bias_x_raw;
static int32_t s_gyro_bias_y_raw;
static int32_t s_gyro_bias_z_raw;
static icm42688_error_t s_last_error;

#if (ENABLE_ICM42688 != 0)
#define ICM42688_BB_PORT       GPIOA
#define ICM42688_BB_SDA_PIN    DL_GPIO_PIN_0
#define ICM42688_BB_SCL_PIN    DL_GPIO_PIN_1

static void bb_delay(void)
{
    delay_cycles(ICM42688_BB_HALF_CYCLES);
}

static void bb_sda_low(void)
{
    DL_GPIO_clearPins(ICM42688_BB_PORT, ICM42688_BB_SDA_PIN);
    DL_GPIO_enableOutput(ICM42688_BB_PORT, ICM42688_BB_SDA_PIN);
}

static void bb_sda_release(void)
{
    DL_GPIO_disableOutput(ICM42688_BB_PORT, ICM42688_BB_SDA_PIN);
}

static void bb_scl_low(void)
{
    DL_GPIO_clearPins(ICM42688_BB_PORT, ICM42688_BB_SCL_PIN);
    DL_GPIO_enableOutput(ICM42688_BB_PORT, ICM42688_BB_SCL_PIN);
}

static void bb_scl_release(void)
{
    DL_GPIO_disableOutput(ICM42688_BB_PORT, ICM42688_BB_SCL_PIN);
}

static bool bb_sda_high(void)
{
    return (DL_GPIO_readPins(ICM42688_BB_PORT, ICM42688_BB_SDA_PIN) != 0U);
}

static bool bb_wait_scl_high(void)
{
    uint32_t timeout = ICM42688_BB_STRETCH_TIMEOUT;
    bb_scl_release();
    while (DL_GPIO_readPins(ICM42688_BB_PORT, ICM42688_BB_SCL_PIN) == 0U) {
        if (timeout-- == 0U) {
            return false;
        }
    }
    return true;
}

static void bb_init_pins(void)
{
    DL_I2C_disableController(ICM42688_I2C_INST);
    DL_GPIO_clearPins(
        ICM42688_BB_PORT, ICM42688_BB_SDA_PIN | ICM42688_BB_SCL_PIN);
    DL_GPIO_initDigitalInputFeatures(GPIO_ICM42688_I2C_IOMUX_SDA,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(GPIO_ICM42688_I2C_IOMUX_SCL,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_disableOutput(
        ICM42688_BB_PORT, ICM42688_BB_SDA_PIN | ICM42688_BB_SCL_PIN);
    bb_delay();
}

static void bb_stop(void)
{
    bb_sda_low();
    bb_delay();
    (void)bb_wait_scl_high();
    bb_delay();
    bb_sda_release();
    bb_delay();
}

static bool bb_start(void)
{
    bb_sda_release();
    if (!bb_wait_scl_high()) {
        return false;
    }
    bb_delay();
    if (!bb_sda_high()) {
        return false;
    }
    bb_sda_low();
    bb_delay();
    bb_scl_low();
    bb_delay();
    return true;
}

static bool bb_write_byte(uint8_t value)
{
    uint8_t bit;
    for (bit = 0U; bit < 8U; bit++) {
        if ((value & 0x80U) != 0U) {
            bb_sda_release();
        } else {
            bb_sda_low();
        }
        bb_delay();
        if (!bb_wait_scl_high()) {
            return false;
        }
        bb_delay();
        bb_scl_low();
        bb_delay();
        value <<= 1U;
    }

    bb_sda_release();
    bb_delay();
    if (!bb_wait_scl_high()) {
        return false;
    }
    bb_delay();
    if (bb_sda_high()) {
        bb_scl_low();
        return false;
    }
    bb_scl_low();
    bb_delay();
    return true;
}

static bool bb_read_byte(uint8_t *value, bool acknowledge)
{
    uint8_t bit;
    uint8_t result = 0U;
    if (value == NULL) {
        return false;
    }

    bb_sda_release();
    for (bit = 0U; bit < 8U; bit++) {
        result <<= 1U;
        bb_delay();
        if (!bb_wait_scl_high()) {
            return false;
        }
        bb_delay();
        if (bb_sda_high()) {
            result |= 1U;
        }
        bb_scl_low();
        bb_delay();
    }

    if (acknowledge) {
        bb_sda_low();
    } else {
        bb_sda_release();
    }
    bb_delay();
    if (!bb_wait_scl_high()) {
        return false;
    }
    bb_delay();
    bb_scl_low();
    bb_sda_release();
    bb_delay();
    *value = result;
    return true;
}

static void recover_controller(void)
{
    uint8_t pulse;
    bb_init_pins();
    bb_sda_release();
    for (pulse = 0U; (pulse < 9U) && !bb_sda_high(); pulse++) {
        bb_scl_low();
        bb_delay();
        (void)bb_wait_scl_high();
        bb_delay();
    }
    bb_stop();
}

static bool write_register(uint8_t address, uint8_t reg, uint8_t value)
{
    bool ok = bb_start() &&
        bb_write_byte((uint8_t)(address << 1U)) &&
        bb_write_byte(reg) && bb_write_byte(value);
    bb_stop();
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

    ok = bb_start() &&
        bb_write_byte((uint8_t)(address << 1U)) &&
        bb_write_byte(reg) && bb_start() &&
        bb_write_byte((uint8_t)((address << 1U) | 1U));
    for (index = 0U; ok && (index < length); index++) {
        ok = bb_read_byte(&data[index], (index + 1U) < length);
    }
    bb_stop();
    return ok;
}

static int16_t make_i16_be(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8U) | data[1]);
}

static int32_t accel_raw_to_mg(int16_t raw)
{
    return ((int32_t)raw * 1000L) / 8192L;
}

static int32_t gyro_raw_to_mdps(int32_t raw)
{
    return (int32_t)(((int64_t)raw * 1000000LL) / 65536LL);
}

static int32_t temperature_raw_to_mc(int16_t raw)
{
    return 25000L +
        (int32_t)(((int64_t)raw * 100000LL) / 13248LL);
}

static bool probe_address(uint8_t address, uint8_t *who_am_i)
{
    uint8_t value = 0U;
    recover_controller();
    if (!read_registers(address, ICM42688_REG_WHO_AM_I, &value, 1U)) {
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
    return read_registers(s_address, reg, &value, 1U) &&
        (value == expected);
}

static void fill_sample(icm42688_sample_t *sample)
{
    sample->accel_x_mg = s_accel_x_mg;
    sample->accel_y_mg = s_accel_y_mg;
    sample->accel_z_mg = s_accel_z_mg;
    sample->gyro_x_mdps = s_gyro_x_mdps;
    sample->gyro_y_mdps = s_gyro_y_mdps;
    sample->gyro_z_mdps = s_gyro_z_mdps;
    sample->temperature_mc = s_temperature_mc;
    sample->sequence = s_sequence;
    sample->i2c_address = s_address;
    sample->who_am_i = s_who_am_i;
    sample->calibrated = s_calibrated;
}
#endif

bool icm42688_init(void)
{
    s_ready = false;
    s_calibrated = false;
    s_sample_valid = false;
    s_sample_pending = false;
    s_address = 0U;
    s_who_am_i = 0U;
    s_read_errors = 0U;
    s_sequence = 0U;
    s_gyro_bias_x_raw = 0;
    s_gyro_bias_y_raw = 0;
    s_gyro_bias_z_raw = 0;
    s_last_error = ICM42688_ERROR_NONE;

#if (ENABLE_ICM42688 != 0)
    uint8_t round;
    delay_cycles(ICM42688_POWERUP_DELAY_CYCLES);
    for (round = 0U; round < ICM42688_PROBE_ROUNDS; round++) {
        if (probe_address(ICM42688_I2C_ADDRESS_HIGH, &s_who_am_i)) {
            s_address = ICM42688_I2C_ADDRESS_HIGH;
            break;
        }
        if (probe_address(ICM42688_I2C_ADDRESS_LOW, &s_who_am_i)) {
            s_address = ICM42688_I2C_ADDRESS_LOW;
            break;
        }
        delay_cycles(ICM42688_PROBE_RETRY_CYCLES);
    }
    if (s_address == 0U) {
        s_last_error = ICM42688_ERROR_NO_RESPONSE;
        return false;
    }
    if (s_who_am_i != ICM42688_WHO_AM_I_VALUE) {
        s_last_error = ICM42688_ERROR_BAD_ID;
        return false;
    }

    if (!write_register(s_address, ICM42688_REG_DEVICE_CONFIG,
                        ICM42688_SOFT_RESET)) {
        s_last_error = ICM42688_ERROR_CONFIGURATION;
        return false;
    }
    delay_cycles(ICM42688_RESET_DELAY_CYCLES);
    if (!read_registers(s_address, ICM42688_REG_WHO_AM_I,
                        &s_who_am_i, 1U) ||
        (s_who_am_i != ICM42688_WHO_AM_I_VALUE) ||
        !write_register(s_address, ICM42688_REG_BANK_SEL, 0x00U) ||
        !write_register(s_address, ICM42688_REG_PWR_MGMT0,
                        ICM42688_SENSOR_OFF)) {
        s_last_error = ICM42688_ERROR_CONFIGURATION;
        return false;
    }
    delay_cycles(ICM42688_WRITE_DELAY_CYCLES);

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
    delay_cycles(ICM42688_GYRO_START_CYCLES);

    if (!verify_register(ICM42688_REG_WHO_AM_I,
                         ICM42688_WHO_AM_I_VALUE) ||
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
    if (!icm42688_service()) {
        s_ready = false;
        s_last_error = ICM42688_ERROR_DATA_READ;
        return false;
    }
    s_last_error = ICM42688_ERROR_NONE;
    return true;
#else
    s_last_error = ICM42688_ERROR_DISABLED;
    return false;
#endif
}

bool icm42688_probe(uint8_t *address, uint8_t *who_am_i)
{
    if (address != NULL) {
        *address = s_address;
    }
    if (who_am_i != NULL) {
        *who_am_i = s_who_am_i;
    }
    return s_ready;
}

bool icm42688_is_enabled(void)
{
    return ENABLE_ICM42688 != 0;
}

bool icm42688_is_ready(void)
{
    return s_ready;
}

icm42688_error_t icm42688_get_last_error(void)
{
    return s_last_error;
}

bool icm42688_service(void)
{
#if (ENABLE_ICM42688 != 0)
    uint8_t data[14];
    uint8_t attempt;
    int16_t temperature;
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    if (!s_ready) {
        return false;
    }
    for (attempt = 0U; attempt < ICM42688_SERVICE_RETRIES; attempt++) {
        if (read_registers(
                s_address, ICM42688_REG_TEMP_DATA1, data, sizeof(data))) {
            break;
        }
        recover_controller();
    }
    if (attempt >= ICM42688_SERVICE_RETRIES) {
        s_read_errors++;
        s_last_error = ICM42688_ERROR_DATA_READ;
        if (s_read_errors >= ICM42688_MAX_READ_ERRORS) {
            s_ready = false;
        }
        return false;
    }

    temperature = make_i16_be(&data[0]);
    accel_x = make_i16_be(&data[2]);
    accel_y = make_i16_be(&data[4]);
    accel_z = make_i16_be(&data[6]);
    gyro_x = make_i16_be(&data[8]);
    gyro_y = make_i16_be(&data[10]);
    gyro_z = make_i16_be(&data[12]);

    s_accel_x_mg = accel_raw_to_mg(accel_x);
    s_accel_y_mg = accel_raw_to_mg(accel_y);
    s_accel_z_mg = accel_raw_to_mg(accel_z);
    s_gyro_x_mdps = gyro_raw_to_mdps((int32_t)gyro_x - s_gyro_bias_x_raw);
    s_gyro_y_mdps = gyro_raw_to_mdps((int32_t)gyro_y - s_gyro_bias_y_raw);
    s_gyro_z_mdps = gyro_raw_to_mdps((int32_t)gyro_z - s_gyro_bias_z_raw);
    s_temperature_mc = temperature_raw_to_mc(temperature);
    s_sequence++;
    s_read_errors = 0U;
    s_sample_valid = true;
    s_sample_pending = true;
    s_last_error = ICM42688_ERROR_NONE;
    return true;
#else
    return false;
#endif
}

bool icm42688_service_gyro_z(void)
{
#if (ENABLE_ICM42688 != 0)
    uint8_t data[2];
    uint8_t attempt;
    int16_t gyro_z;

    if (!s_ready) {
        return false;
    }
    for (attempt = 0U; attempt < ICM42688_SERVICE_RETRIES; attempt++) {
        if (read_registers(s_address, ICM42688_REG_GYRO_DATA_Z1,
                           data, sizeof(data))) {
            break;
        }
        recover_controller();
    }
    if (attempt >= ICM42688_SERVICE_RETRIES) {
        s_read_errors++;
        s_last_error = ICM42688_ERROR_DATA_READ;
        if (s_read_errors >= ICM42688_MAX_READ_ERRORS) {
            s_ready = false;
        }
        return false;
    }

    gyro_z = make_i16_be(data);
    s_gyro_z_mdps = gyro_raw_to_mdps((int32_t)gyro_z -
                                     s_gyro_bias_z_raw);
    s_sequence++;
    s_read_errors = 0U;
    s_sample_valid = true;
    s_sample_pending = true;
    s_last_error = ICM42688_ERROR_NONE;
    return true;
#else
    return false;
#endif
}

bool icm42688_take_sample(icm42688_sample_t *sample)
{
#if (ENABLE_ICM42688 != 0)
    if ((sample == NULL) || !s_ready || !s_sample_valid ||
        !s_sample_pending) {
        return false;
    }
    fill_sample(sample);
    s_sample_pending = false;
    return true;
#else
    (void)sample;
    return false;
#endif
}

bool icm42688_get_sample(icm42688_sample_t *sample)
{
#if (ENABLE_ICM42688 != 0)
    if ((sample == NULL) || !s_ready || !s_sample_valid) {
        return false;
    }
    fill_sample(sample);
    return true;
#else
    (void)sample;
    return false;
#endif
}

bool icm42688_calibrate_gyro(uint16_t sample_count)
{
#if (ENABLE_ICM42688 != 0)
    uint16_t collected;
    int64_t sum_x = 0;
    int64_t sum_y = 0;
    int64_t sum_z = 0;
    if (!s_ready || (sample_count == 0U)) {
        return false;
    }

    s_calibrated = false;
    s_gyro_bias_x_raw = 0;
    s_gyro_bias_y_raw = 0;
    s_gyro_bias_z_raw = 0;
    for (collected = 0U; collected < sample_count; collected++) {
        uint8_t data[6];
        if (!read_registers(
                s_address, ICM42688_REG_GYRO_DATA_X1, data, sizeof(data))) {
            s_last_error = ICM42688_ERROR_DATA_READ;
            return false;
        }
        sum_x += make_i16_be(&data[0]);
        sum_y += make_i16_be(&data[2]);
        sum_z += make_i16_be(&data[4]);
        delay_cycles(ICM42688_CAL_DELAY_CYCLES);
    }

    s_gyro_bias_x_raw = (int32_t)(sum_x / sample_count);
    s_gyro_bias_y_raw = (int32_t)(sum_y / sample_count);
    s_gyro_bias_z_raw = (int32_t)(sum_z / sample_count);
    s_calibrated = true;
    if (!icm42688_service()) {
        return false;
    }
    return true;
#else
    (void)sample_count;
    return false;
#endif
}
