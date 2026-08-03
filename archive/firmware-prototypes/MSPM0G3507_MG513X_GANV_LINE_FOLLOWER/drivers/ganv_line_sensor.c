#include <drivers/ganv_line_sensor.h>

#include <config/robot_config.h>
#include <ti_msp_dl_config.h>

static uint8_t s_history[8];
static uint8_t s_stable_black;

#if (LINE_SENSOR_REVERSE_ORDER != 0)
static uint8_t reverse_bits(uint8_t value)
{
    value = (uint8_t)(((value & 0x55U) << 1U) |
                      ((value & 0xAAU) >> 1U));
    value = (uint8_t)(((value & 0x33U) << 2U) |
                      ((value & 0xCCU) >> 2U));
    return (uint8_t)((value << 4U) | (value >> 4U));
}
#endif

static uint8_t read_high_mask(void)
{
    uint32_t pins = DL_GPIO_readPins(
        LINE_SENSOR_PORT,
        LINE_SENSOR_S1_PIN | LINE_SENSOR_S2_PIN |
        LINE_SENSOR_S3_PIN | LINE_SENSOR_S4_PIN |
        LINE_SENSOR_S5_PIN | LINE_SENSOR_S6_PIN |
        LINE_SENSOR_S7_PIN | LINE_SENSOR_S8_PIN);
    uint8_t mask = 0U;

    if ((pins & LINE_SENSOR_S1_PIN) != 0U) mask |= 0x01U;
    if ((pins & LINE_SENSOR_S2_PIN) != 0U) mask |= 0x02U;
    if ((pins & LINE_SENSOR_S3_PIN) != 0U) mask |= 0x04U;
    if ((pins & LINE_SENSOR_S4_PIN) != 0U) mask |= 0x08U;
    if ((pins & LINE_SENSOR_S5_PIN) != 0U) mask |= 0x10U;
    if ((pins & LINE_SENSOR_S6_PIN) != 0U) mask |= 0x20U;
    if ((pins & LINE_SENSOR_S7_PIN) != 0U) mask |= 0x40U;
    if ((pins & LINE_SENSOR_S8_PIN) != 0U) mask |= 0x80U;
#if (LINE_SENSOR_REVERSE_ORDER != 0)
    mask = reverse_bits(mask);
#endif
    return mask;
}

static uint8_t count_bits(uint8_t value)
{
    uint8_t count = 0U;
    while (value != 0U) {
        count = (uint8_t)(count + (value & 1U));
        value >>= 1U;
    }
    return count;
}

void ganv_line_sensor_init(void)
{
    uint8_t black = (uint8_t)~read_high_mask();
    uint8_t full_history =
        (uint8_t)((1U << LINE_SENSOR_FILTER_SAMPLES) - 1U);
    uint8_t i;

    s_stable_black = black;
    for (i = 0U; i < 8U; ++i) {
        s_history[i] = ((black & (uint8_t)(1U << i)) != 0U) ?
            full_history : 0U;
    }
}

ganv_line_sample_t ganv_line_sensor_read(void)
{
    static const int16_t weights[8] = {
        -3500, -2500, -1500, -500, 500, 1500, 2500, 3500
    };
    const uint8_t history_mask =
        (uint8_t)((1U << LINE_SENSOR_FILTER_SAMPLES) - 1U);
    ganv_line_sample_t sample;
    uint8_t high = read_high_mask();
    uint8_t black = (uint8_t)~high;
    int32_t weighted_sum = 0;
    uint8_t i;

    for (i = 0U; i < 8U; ++i) {
        uint8_t bit = (uint8_t)(1U << i);
        s_history[i] = (uint8_t)(
            ((s_history[i] << 1U) |
             (((black & bit) != 0U) ? 1U : 0U)) & history_mask);
        if (s_history[i] == history_mask) {
            s_stable_black |= bit;
        } else if (s_history[i] == 0U) {
            s_stable_black &= (uint8_t)~bit;
        }
    }

    sample.high_mask = high;
    sample.black_mask = s_stable_black;
    sample.active_count = count_bits(sample.black_mask);
    for (i = 0U; i < 8U; ++i) {
        if ((sample.black_mask & (uint8_t)(1U << i)) != 0U) {
            weighted_sum += weights[i];
        }
    }
    sample.line_valid = sample.active_count != 0U;
    sample.junction =
        sample.active_count >= LINE_JUNCTION_MIN_CHANNELS;
    sample.position = sample.line_valid ?
        (weighted_sum / sample.active_count) : 0;
    return sample;
}
