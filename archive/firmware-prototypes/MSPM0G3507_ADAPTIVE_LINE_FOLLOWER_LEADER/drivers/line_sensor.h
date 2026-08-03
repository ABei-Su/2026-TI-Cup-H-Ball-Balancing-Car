#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t raw_black_mask;
    uint8_t filtered_black_mask;
    uint8_t active_count;
    int32_t raw_position_error;
    int32_t position_error;
    uint32_t darkness_sum;
    bool line_detected;
    bool intersection_detected;
    bool hard_left_detected;
    bool hard_right_detected;
} line_observation_t;

typedef struct {
    uint16_t analog[8];
    uint16_t normalized[8];
    uint16_t white[8];
    uint16_t black[8];
    uint16_t gray_white[8];
    uint16_t gray_black[8];
    uint32_t darkness_sum;
    int32_t centroid_error;
    bool white_captured;
    bool black_captured;
    bool adc_ok;
} line_sensor_diagnostics_t;

void line_sensor_init(void);
uint8_t line_sensor_read_raw_mask(void);
line_observation_t line_sensor_update(void);
bool line_sensor_capture_white(void);
bool line_sensor_capture_black(void);
void line_sensor_reset_calibration(void);
void line_sensor_get_diagnostics(line_sensor_diagnostics_t *diagnostics);

#endif
