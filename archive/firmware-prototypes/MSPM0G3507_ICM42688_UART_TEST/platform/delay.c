#include "platform/delay.h"

#include "config/test_config.h"
#include "ti_msp_dl_config.h"

static volatile uint32_t s_milliseconds;

void delay_tick_isr(void)
{
    s_milliseconds++;
}

uint32_t delay_now_ms(void)
{
    return s_milliseconds;
}

void delay_ms(uint32_t milliseconds)
{
    while (milliseconds > 0U) {
        delay_cycles(TEST_CPU_CLOCK_HZ / 1000U);
        milliseconds--;
    }
}
