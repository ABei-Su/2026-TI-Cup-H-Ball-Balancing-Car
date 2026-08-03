#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

typedef struct {
    int32_t left_delta;
    int32_t right_delta;
} encoder_delta_t;

void encoder_init(void);
void encoder_reset(void);
encoder_delta_t encoder_get_and_reset_delta(void);
int32_t encoder_get_left_total(void);
int32_t encoder_get_right_total(void);
void encoder_handle_gpio_interrupt(void);

#endif
