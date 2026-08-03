#ifndef YAHBOOM_IR8_SENSOR_H
#define YAHBOOM_IR8_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t high_mask;
    uint8_t raw_black_mask;
    uint8_t raw_active_count;
    uint8_t black_mask;
    uint8_t active_count;
    int32_t raw_position;
    int32_t position;
    bool raw_line_valid;
    bool line_valid;
    bool junction;
    bool communication_ok;
    bool new_frame;
    uint32_t frame_count;
    uint32_t frame_error_count;
} yahboom_ir8_sample_t;

void yahboom_ir8_sensor_init(void);
void yahboom_ir8_sensor_service(uint32_t now_ms);
void yahboom_ir8_sensor_uart_isr(void);
yahboom_ir8_sample_t yahboom_ir8_sensor_read(void);

#endif
