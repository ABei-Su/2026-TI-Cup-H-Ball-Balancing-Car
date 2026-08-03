#include <drivers/jy61p.h>

#include <stddef.h>

#include <config/robot_config.h>
#include <ti_msp_dl_config.h>

#define JY61P_REG_YAW 0x3FU
#define PI_MRAD 3142L
#define TWO_PI_MRAD 6283L

#define JY61P_I2C_PORT GPIOA
#define JY61P_I2C_SDA_PIN DL_GPIO_PIN_0
#define JY61P_I2C_SCL_PIN DL_GPIO_PIN_1

static volatile uint16_t s_age_ticks;
static uint8_t s_read_divider;
static uint8_t s_consecutive_errors;
static int32_t s_last_yaw_mrad;
static uint8_t s_rate_ready_count;
static bool s_have_last_yaw;
static jy61p_sample_t s_sample;

static int16_t read_i16_le(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int32_t wrap_yaw_delta(int32_t delta)
{
    while (delta > PI_MRAD) {
        delta -= TWO_PI_MRAD;
    }
    while (delta < -PI_MRAD) {
        delta += TWO_PI_MRAD;
    }
    return delta;
}

static void i2c_delay(void)
{
    delay_cycles(JY61P_I2C_HALF_CYCLES);
}

static void sda_low(void)
{
    DL_GPIO_clearPins(JY61P_I2C_PORT, JY61P_I2C_SDA_PIN);
    DL_GPIO_enableOutput(JY61P_I2C_PORT, JY61P_I2C_SDA_PIN);
}

static void sda_release(void)
{
    DL_GPIO_disableOutput(JY61P_I2C_PORT, JY61P_I2C_SDA_PIN);
}

static bool sda_high(void)
{
    return DL_GPIO_readPins(JY61P_I2C_PORT, JY61P_I2C_SDA_PIN) != 0U;
}

static void scl_low(void)
{
    DL_GPIO_clearPins(JY61P_I2C_PORT, JY61P_I2C_SCL_PIN);
    DL_GPIO_enableOutput(JY61P_I2C_PORT, JY61P_I2C_SCL_PIN);
}

static bool scl_release(void)
{
    uint32_t timeout = JY61P_I2C_STRETCH_TIMEOUT_LOOPS;
    DL_GPIO_disableOutput(JY61P_I2C_PORT, JY61P_I2C_SCL_PIN);
    while (DL_GPIO_readPins(JY61P_I2C_PORT, JY61P_I2C_SCL_PIN) == 0U) {
        if (timeout-- == 0U) {
            return false;
        }
    }
    return true;
}

static void i2c_gpio_init(void)
{
    DL_I2C_disableController(JY61P_I2C_INST);
    DL_GPIO_clearPins(JY61P_I2C_PORT,
                      JY61P_I2C_SDA_PIN | JY61P_I2C_SCL_PIN);
    DL_GPIO_initDigitalInputFeatures(GPIO_JY61P_I2C_IOMUX_SDA,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(GPIO_JY61P_I2C_IOMUX_SCL,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    sda_release();
    (void)scl_release();
    i2c_delay();
}

static bool i2c_start(void)
{
    sda_release();
    if (!scl_release()) {
        return false;
    }
    i2c_delay();
    if (!sda_high()) {
        return false;
    }
    sda_low();
    i2c_delay();
    scl_low();
    i2c_delay();
    return true;
}

static void i2c_stop(void)
{
    sda_low();
    i2c_delay();
    (void)scl_release();
    i2c_delay();
    sda_release();
    i2c_delay();
}

static bool i2c_write_byte(uint8_t value)
{
    uint8_t bit;

    for (bit = 0U; bit < 8U; ++bit) {
        if ((value & 0x80U) != 0U) {
            sda_release();
        } else {
            sda_low();
        }
        i2c_delay();
        if (!scl_release()) {
            return false;
        }
        i2c_delay();
        scl_low();
        i2c_delay();
        value <<= 1U;
    }

    sda_release();
    i2c_delay();
    if (!scl_release()) {
        return false;
    }
    i2c_delay();
    if (sda_high()) {
        scl_low();
        i2c_delay();
        return false;
    }
    scl_low();
    i2c_delay();
    return true;
}

static bool i2c_read_byte(uint8_t *value, bool acknowledge)
{
    uint8_t bit;
    uint8_t result = 0U;

    if (value == NULL) {
        return false;
    }
    sda_release();
    for (bit = 0U; bit < 8U; ++bit) {
        result <<= 1U;
        i2c_delay();
        if (!scl_release()) {
            return false;
        }
        i2c_delay();
        if (sda_high()) {
            result |= 1U;
        }
        scl_low();
        i2c_delay();
    }

    if (acknowledge) {
        sda_low();
    } else {
        sda_release();
    }
    i2c_delay();
    if (!scl_release()) {
        return false;
    }
    i2c_delay();
    scl_low();
    sda_release();
    i2c_delay();
    *value = result;
    return true;
}

static void recover_bus(void)
{
    uint8_t pulse;

    sda_release();
    (void)scl_release();
    i2c_delay();
    for (pulse = 0U; (pulse < 9U) && !sda_high(); ++pulse) {
        scl_low();
        i2c_delay();
        (void)scl_release();
        i2c_delay();
    }
    i2c_stop();
    s_sample.recoveries++;
}

static bool read_registers(uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t index;
    bool ok;

    if ((data == NULL) || (length == 0U)) {
        return false;
    }

    ok = i2c_start() &&
        i2c_write_byte((uint8_t)(JY61P_I2C_ADDRESS << 1U)) &&
        i2c_write_byte(reg) && i2c_start() &&
        i2c_write_byte((uint8_t)((JY61P_I2C_ADDRESS << 1U) | 1U));
    for (index = 0U; ok && (index < length); ++index) {
        ok = i2c_read_byte(&data[index], (index + 1U) < length);
    }
    i2c_stop();
    return ok;
}

static bool read_sample(void)
{
    uint8_t yaw_data[2];
    int16_t raw_yaw;
    int32_t yaw_mrad;
    uint16_t interval_ticks;

    if (!read_registers(JY61P_REG_YAW, yaw_data, sizeof(yaw_data))) {
        return false;
    }

    raw_yaw = read_i16_le(yaw_data);
    yaw_mrad = ((int32_t)raw_yaw * PI_MRAD) / 32768L;
    interval_ticks = s_age_ticks;
    if (interval_ticks == 0U) {
        interval_ticks = JY61P_I2C_READ_PERIOD_TICKS;
    }

    if (s_have_last_yaw) {
        int32_t delta_mrad = wrap_yaw_delta(yaw_mrad - s_last_yaw_mrad);
        int32_t interval_us =
            (int32_t)interval_ticks * (int32_t)CONTROL_PERIOD_US;
        s_sample.yaw_rate_mrad_s =
            (delta_mrad * 1000000L) / interval_us;
        s_sample.rate_valid = true;
        if (s_rate_ready_count < JY61P_RATE_READY_SAMPLES) {
            s_rate_ready_count++;
        }
        s_sample.bias_ready =
            s_rate_ready_count >= JY61P_RATE_READY_SAMPLES;
    } else {
        s_sample.yaw_rate_mrad_s = 0;
        s_sample.rate_valid = false;
        s_sample.bias_ready = false;
        s_have_last_yaw = true;
    }
    s_last_yaw_mrad = yaw_mrad;
    s_sample.yaw_mrad = yaw_mrad;
    s_sample.gyro_bias_mrad_s = 0;
    s_sample.angle_valid = true;
    s_sample.valid_samples++;
    s_age_ticks = 0U;
    return true;
}

void jy61p_init(void)
{
    s_age_ticks = JY61P_TIMEOUT_TICKS;
    s_read_divider = 0U;
    s_consecutive_errors = 0U;
    s_last_yaw_mrad = 0;
    s_rate_ready_count = 0U;
    s_have_last_yaw = false;
    s_sample.yaw_rate_mrad_s = 0;
    s_sample.yaw_mrad = 0;
    s_sample.valid_samples = 0U;
    s_sample.read_errors = 0U;
    s_sample.recoveries = 0U;
    s_sample.age_ticks = JY61P_TIMEOUT_TICKS;
    s_sample.gyro_bias_mrad_s = 0;
    s_sample.rate_valid = false;
    s_sample.angle_valid = false;
    s_sample.bias_ready = false;
    i2c_gpio_init();
    recover_bus();
    s_sample.recoveries = 0U;
}

void jy61p_process(void)
{
    s_read_divider++;
    if (s_read_divider < JY61P_I2C_READ_PERIOD_TICKS) {
        return;
    }
    s_read_divider = 0U;

    if (read_sample()) {
        s_consecutive_errors = 0U;
        return;
    }

    s_sample.read_errors++;
    if (s_consecutive_errors < 0xFFU) {
        s_consecutive_errors++;
    }
    if (s_consecutive_errors >= JY61P_I2C_RECOVERY_THRESHOLD) {
        recover_bus();
        s_consecutive_errors = 0U;
    }
}

void jy61p_control_tick(void)
{
    if (s_age_ticks < 0xFFFFU) {
        s_age_ticks++;
    }
}

bool jy61p_is_fresh(void)
{
    return s_sample.rate_valid && (s_age_ticks < JY61P_TIMEOUT_TICKS);
}

bool jy61p_get_sample(jy61p_sample_t *sample)
{
    if ((sample == NULL) || !s_sample.rate_valid) {
        return false;
    }
    *sample = s_sample;
    sample->age_ticks = s_age_ticks;
    return true;
}
