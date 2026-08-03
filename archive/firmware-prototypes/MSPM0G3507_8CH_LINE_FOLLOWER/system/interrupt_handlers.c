#include "drivers/encoder.h"
#include "drivers/uart_console.h"
#include "system/control_loop.h"
#include "ti_msp_dl_config.h"

void CONTROL_TIMER_INST_IRQHandler(void)
{
    switch (DL_TimerG_getPendingInterrupt(CONTROL_TIMER_INST)) {
        case DL_TIMER_IIDX_ZERO:
            control_loop_isr();
            break;
        default:
            break;
    }
}

void GROUP1_IRQHandler(void)
{
    encoder_handle_gpio_interrupt();
}

void DEBUG_UART_INST_IRQHandler(void)
{
    uart_console_rx_isr();
}
