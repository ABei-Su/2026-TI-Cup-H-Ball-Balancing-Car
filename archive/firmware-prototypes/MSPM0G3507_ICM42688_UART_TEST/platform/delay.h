#ifndef DELAY_H
#define DELAY_H

#include <stdint.h>

void delay_tick_isr(void);
uint32_t delay_now_ms(void);
void delay_ms(uint32_t milliseconds);

#endif
