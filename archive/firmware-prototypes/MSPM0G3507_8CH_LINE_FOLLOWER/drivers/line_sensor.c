#include "drivers/line_sensor.h"

#include <string.h>

#include "config/robot_config.h"
#include "ti_msp_dl_config.h"

#if (LINE_SENSOR_FILTER_FRAMES < 1U)
#error "LINE_SENSOR_FILTER_FRAMES must be at least 1"
#endif

#if (GRAY_ADC_SAMPLES_PER_CHANNEL < 1U)
#error "GRAY_ADC_SAMPLES_PER_CHANNEL must be at least 1"
#endif

#if (GRAY_ADC_AVERAGE_FRAMES < 1U)
#error "GRAY_ADC_AVERAGE_FRAMES must be at least 1"
#endif

/* Measured on this car at the final installed sensor height on 2026-07-23. */
static const uint16_t k_default_white[8] = {
    3144U, 3082U, 3069U, 3048U, 3068U, 2641U, 2571U, 3150U
};
static const uint16_t k_default_black[8] = {
    752U, 875U, 735U, 610U, 655U, 438U, 504U, 2426U
};

static uint8_t s_history[LINE_SENSOR_FILTER_FRAMES];
static uint8_t s_history_index;
static uint8_t s_history_count;
static uint8_t s_black_mask;
static uint16_t s_analog_history[GRAY_ADC_AVERAGE_FRAMES][8];
static uint32_t s_analog_sums[8];
static uint8_t s_analog_history_index;
static uint8_t s_analog_history_count;
static uint16_t s_analog[8];
static uint16_t s_normalized[8];
static uint16_t s_white[8];
static uint16_t s_black[8];
static uint16_t s_gray_white[8];
static uint16_t s_gray_black[8];
static uint32_t s_darkness_sum;
static int32_t s_centroid_error;
static bool s_centroid_filter_valid;
static bool s_white_captured;
static bool s_black_captured;
static bool s_adc_ok;

static uint8_t reverse_bits(uint8_t value)
{
    value = (uint8_t)(((value & 0x55U) << 1U) | ((value & 0xAAU) >> 1U));
    value = (uint8_t)(((value & 0x33U) << 2U) | ((value & 0xCCU) >> 2U));
    return (uint8_t)((value << 4U) | (value >> 4U));
}

static uint8_t count_bits(uint8_t value)
{
    uint8_t count = 0U;
    while (value != 0U) {
        value = (uint8_t)(value & (uint8_t)(value - 1U));
        count++;
    }
    return count;
}

static uint8_t filter_mask(uint8_t raw)
{
    uint8_t bit;
    uint8_t frame;
    uint8_t filtered = 0U;

    s_history[s_history_index] = raw;
    s_history_index++;
    if (s_history_index >= LINE_SENSOR_FILTER_FRAMES) {
        s_history_index = 0U;
    }
    if (s_history_count < LINE_SENSOR_FILTER_FRAMES) {
        s_history_count++;
    }

    for (bit = 0U; bit < 8U; bit++) {
        uint8_t votes = 0U;
        for (frame = 0U; frame < s_history_count; frame++) {
            if ((s_history[frame] & (uint8_t)(1U << bit)) != 0U) {
                votes++;
            }
        }
        if (votes > (uint8_t)(s_history_count / 2U)) {
            filtered |= (uint8_t)(1U << bit);
        }
    }
    return filtered;
}

static void select_channel(uint8_t channel)
{
    const uint32_t all = GRAY_ADDRESS_AD0_PIN |
                         GRAY_ADDRESS_AD1_PIN |
                         GRAY_ADDRESS_AD2_PIN;
    uint32_t selected = 0U;

    if ((channel & 0x01U) != 0U) {
        selected |= GRAY_ADDRESS_AD0_PIN;
    }
    if ((channel & 0x02U) != 0U) {
        selected |= GRAY_ADDRESS_AD1_PIN;
    }
    if ((channel & 0x04U) != 0U) {
        selected |= GRAY_ADDRESS_AD2_PIN;
    }
    DL_GPIO_clearPins(GRAY_ADDRESS_PORT, all);
    if (selected != 0U) {
        DL_GPIO_setPins(GRAY_ADDRESS_PORT, selected);
    }
    delay_cycles(GRAY_MUX_SETTLE_CYCLES);
}

static uint16_t read_adc_once(void)
{
    uint32_t timeout = GRAY_ADC_TIMEOUT_LOOPS;
    const uint32_t ready = DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED;

    DL_ADC12_clearInterruptStatus(GRAY_ADC_INST, ready);
    while ((DL_ADC12_getRawInterruptStatus(GRAY_ADC_INST, ready) == 0U) &&
           (timeout != 0U)) {
        timeout--;
    }
    if (timeout == 0U) {
        s_adc_ok = false;
        return 0U;
    }
    DL_ADC12_clearInterruptStatus(GRAY_ADC_INST, ready);
    return DL_ADC12_getMemResult(GRAY_ADC_INST, GRAY_ADC_ADCMEM_OUT);
}

static void scan_channels(uint16_t values[8])
{
    uint8_t channel;
    for (channel = 0U; channel < 8U; channel++) {
        uint8_t sample;
        uint32_t sum = 0U;
        select_channel(channel);
        (void)read_adc_once(); /* Discard the first result after mux switching. */
        for (sample = 0U; sample < GRAY_ADC_SAMPLES_PER_CHANNEL; sample++) {
            sum += read_adc_once();
        }
        values[channel] = (uint16_t)(sum / GRAY_ADC_SAMPLES_PER_CHANNEL);
    }
}

static void update_analog_average(const uint16_t frame_values[8])
{
    uint8_t channel;
    uint8_t divisor = s_analog_history_count;

    if (s_analog_history_count < GRAY_ADC_AVERAGE_FRAMES) {
        divisor++;
    }

    for (channel = 0U; channel < 8U; channel++) {
        if (s_analog_history_count >= GRAY_ADC_AVERAGE_FRAMES) {
            s_analog_sums[channel] -=
                s_analog_history[s_analog_history_index][channel];
        }
        s_analog_history[s_analog_history_index][channel] =
            frame_values[channel];
        s_analog_sums[channel] += frame_values[channel];
        s_analog[channel] =
            (uint16_t)(s_analog_sums[channel] / divisor);
    }

    s_analog_history_index++;
    if (s_analog_history_index >= GRAY_ADC_AVERAGE_FRAMES) {
        s_analog_history_index = 0U;
    }
    if (s_analog_history_count < GRAY_ADC_AVERAGE_FRAMES) {
        s_analog_history_count++;
    }
}

static bool apply_calibration(const uint16_t white[8],
                              const uint16_t black[8])
{
    uint8_t i;
    for (i = 0U; i < 8U; i++) {
        if (white[i] <= black[i] ||
            (uint16_t)(white[i] - black[i]) < GRAY_CALIBRATION_MIN_SPAN) {
            return false;
        }
    }
    for (i = 0U; i < 8U; i++) {
        s_white[i] = white[i];
        s_black[i] = black[i];
        s_gray_white[i] = (uint16_t)(((uint32_t)white[i] * 2U + black[i]) / 3U);
        s_gray_black[i] = (uint16_t)(((uint32_t)white[i] +
                                      (uint32_t)black[i] * 2U) / 3U);
    }

    s_centroid_filter_valid = false;
    return true;
}

static void update_normalized_and_mask(void)
{
    uint8_t i;
    for (i = 0U; i < 8U; i++) {
        uint32_t normalized;
        if (s_analog[i] <= s_black[i]) {
            normalized = 0U;
        } else if (s_analog[i] >= s_white[i]) {
            normalized = GRAY_NORMALIZED_MAX;
        } else {
            normalized = ((uint32_t)(s_analog[i] - s_black[i]) *
                          GRAY_NORMALIZED_MAX) /
                         (uint32_t)(s_white[i] - s_black[i]);
        }
        s_normalized[i] = (uint16_t)normalized;

        if (s_analog[i] > s_gray_white[i]) {
            s_black_mask &= (uint8_t)~(uint8_t)(1U << i);
        } else if (s_analog[i] < s_gray_black[i]) {
            s_black_mask |= (uint8_t)(1U << i);
        }
    }
}

static bool calculate_analog_centroid(int32_t *centroid_error)
{
    static const int32_t weights[8] = {
        -3500, -2500, -1500, -500, 500, 1500, 2500, 3500
    };
    int64_t weighted_sum = 0;
    uint32_t total = 0U;
    int32_t raw_error;
    uint8_t logical_index;

    for (logical_index = 0U; logical_index < 8U; logical_index++) {
        uint8_t sensor_index = (LINE_SENSOR_S1_IS_RIGHT != 0)
            ? (uint8_t)(7U - logical_index) : logical_index;
        uint32_t darkness = GRAY_NORMALIZED_MAX -
                            (uint32_t)s_normalized[sensor_index];
        if (darkness <= GRAY_CENTROID_DARKNESS_FLOOR) {
            darkness = 0U;
        } else {
            darkness -= GRAY_CENTROID_DARKNESS_FLOOR;
        }
        weighted_sum += (int64_t)darkness * weights[logical_index];
        total += darkness;
    }

    s_darkness_sum = total;
    if (total < GRAY_CENTROID_MIN_TOTAL_DARKNESS) {
        return false;
    }
    raw_error = (int32_t)(weighted_sum / (int64_t)total);
    if (!s_centroid_filter_valid) {
        s_centroid_error = raw_error;
        s_centroid_filter_valid = true;
    } else {
        int32_t delta = raw_error - s_centroid_error;
        int32_t divisor = ((delta >= GRAY_CENTROID_FAST_ERROR) ||
                           (delta <= -GRAY_CENTROID_FAST_ERROR))
            ? 2L : (1L << GRAY_CENTROID_FILTER_SHIFT);
        s_centroid_error += delta / divisor;
    }
    *centroid_error = s_centroid_error;
    return true;
}

static bool capture_surface(uint16_t destination[8])
{
    uint32_t sums[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    uint16_t frame_values[8];
    uint8_t frame;
    uint8_t i;

    s_adc_ok = true;
    for (frame = 0U; frame < GRAY_CALIBRATION_CAPTURE_FRAMES; frame++) {
        scan_channels(frame_values);
        if (!s_adc_ok) {
            return false;
        }
        for (i = 0U; i < 8U; i++) {
            sums[i] += frame_values[i];
        }
    }
    for (i = 0U; i < 8U; i++) {
        destination[i] = (uint16_t)(sums[i] /
                                    GRAY_CALIBRATION_CAPTURE_FRAMES);
    }
    return true;
}

void line_sensor_init(void)
{
    memset(s_history, 0, sizeof(s_history));
    memset(s_analog_history, 0, sizeof(s_analog_history));
    memset(s_analog_sums, 0, sizeof(s_analog_sums));
    memset(s_analog, 0, sizeof(s_analog));
    memset(s_normalized, 0, sizeof(s_normalized));
    s_history_index = 0U;
    s_history_count = 0U;
    s_analog_history_index = 0U;
    s_analog_history_count = 0U;
    s_black_mask = 0U;
    s_darkness_sum = 0U;
    s_centroid_error = 0;
    s_centroid_filter_valid = false;
    /* The compiled defaults are real per-channel measurements, not placeholders. */
    s_white_captured = true;
    s_black_captured = true;
    s_adc_ok = true;
    (void)apply_calibration(k_default_white, k_default_black);
    DL_ADC12_startConversion(GRAY_ADC_INST);
}

uint8_t line_sensor_read_raw_mask(void)
{
    uint16_t frame_values[8];
    scan_channels(frame_values);
    update_analog_average(frame_values);
    update_normalized_and_mask();
    return s_black_mask;
}

bool line_sensor_capture_white(void)
{
    uint16_t captured[8];
    if (!capture_surface(captured)) {
        return false;
    }
    if (!apply_calibration(captured, s_black)) {
        return false;
    }
    s_white_captured = true;
    return true;
}

bool line_sensor_capture_black(void)
{
    uint16_t captured[8];
    if (!capture_surface(captured)) {
        return false;
    }
    if (!apply_calibration(s_white, captured)) {
        return false;
    }
    s_black_captured = true;
    return true;
}

void line_sensor_reset_calibration(void)
{
    s_white_captured = true;
    s_black_captured = true;
    s_black_mask = 0U;
    (void)apply_calibration(k_default_white, k_default_black);
}

void line_sensor_get_diagnostics(line_sensor_diagnostics_t *diagnostics)
{
    if (diagnostics == NULL) {
        return;
    }
    memcpy(diagnostics->analog, s_analog, sizeof(s_analog));
    memcpy(diagnostics->normalized, s_normalized, sizeof(s_normalized));
    memcpy(diagnostics->white, s_white, sizeof(s_white));
    memcpy(diagnostics->black, s_black, sizeof(s_black));
    memcpy(diagnostics->gray_white, s_gray_white, sizeof(s_gray_white));
    memcpy(diagnostics->gray_black, s_gray_black, sizeof(s_gray_black));
    diagnostics->darkness_sum = s_darkness_sum;
    diagnostics->centroid_error = s_centroid_error;
    diagnostics->white_captured = s_white_captured;
    diagnostics->black_captured = s_black_captured;
    diagnostics->adc_ok = s_adc_ok;
}

line_observation_t line_sensor_update(void)
{
    static const int32_t weights[8] = {
        -3500, -2500, -1500, -500, 500, 1500, 2500, 3500
    };
    line_observation_t observation;
    int32_t binary_sum = 0;
    int32_t analog_error = 0;
    bool analog_valid;
    uint8_t i;
    uint8_t logical_mask;

    observation.raw_black_mask = line_sensor_read_raw_mask();
    logical_mask = (LINE_SENSOR_S1_IS_RIGHT != 0)
        ? reverse_bits(observation.raw_black_mask) : observation.raw_black_mask;
#if (ENABLE_LINE_FILTER != 0)
    logical_mask = filter_mask(logical_mask);
#endif
    observation.filtered_black_mask = logical_mask;
    observation.active_count = count_bits(logical_mask);
    observation.intersection_detected =
        (observation.active_count >= LINE_INTERSECTION_MIN_ACTIVE);

    analog_valid = calculate_analog_centroid(&analog_error);
    observation.line_detected =
        analog_valid || (observation.active_count != 0U);

    for (i = 0U; i < 8U; i++) {
        if ((logical_mask & (uint8_t)(1U << i)) != 0U) {
            binary_sum += weights[i];
        }
    }
    if (!observation.line_detected) {
        observation.position_error = 0;
        s_centroid_error = 0;
        s_centroid_filter_valid = false;
    } else if (analog_valid) {
        observation.position_error = analog_error;
    } else {
        observation.position_error =
            binary_sum / (int32_t)observation.active_count;
        s_centroid_filter_valid = false;
    }

    observation.hard_left_detected =
        (count_bits((uint8_t)(logical_mask & 0x07U)) >= 2U) &&
        ((logical_mask & 0xE0U) == 0U);
    observation.hard_right_detected =
        (count_bits((uint8_t)(logical_mask & 0xE0U)) >= 2U) &&
        ((logical_mask & 0x07U) == 0U);
    return observation;
}
