#include "platform/delay.h"
#include "platform/uart_console.h"
#include "ti_msp_dl_config.h"

void TICK_TIMER_INST_IRQHandler(void)
{
    if (DL_TimerG_getPendingInterrupt(TICK_TIMER_INST) ==
        DL_TIMER_IIDX_ZERO) {
        delay_tick_isr();
    }
}

void DEBUG_UART_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(DEBUG_UART_INST)) {
    case DL_UART_MAIN_IIDX_RX:
    case DL_UART_MAIN_IIDX_RX_TIMEOUT_ERROR:
        uart_console_rx_isr();
        break;
    default:
        break;
    }
}
