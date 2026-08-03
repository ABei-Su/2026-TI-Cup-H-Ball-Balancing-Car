#ifndef GANV_LINE_SENSOR_H
#define GANV_LINE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t high_mask;
    uint8_t black_mask;
    uint8_t active_count;
    int32_t position;
    bool line_valid;
    bool junction;
} ganv_line_sample_t;

void ganv_line_sensor_init(void);
ganv_line_sample_t ganv_line_sensor_read(void);

#endif
