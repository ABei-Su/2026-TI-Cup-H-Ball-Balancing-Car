#include <app/app.h>
#include <drivers/encoder.h>
#include <ti_msp_dl_config.h>

void CONTROL_TIMER_INST_IRQHandler(void)
{
    if (DL_TimerG_getPendingInterrupt(CONTROL_TIMER_INST) ==
        DL_TIMER_IIDX_ZERO) {
        app_control_isr();
    }
}

void GROUP1_IRQHandler(void)
{
    encoder_handle_gpio_interrupt();
}

void CAR_LINK_UART_INST_IRQHandler(void)
{
    app_uart_rx_isr();
}
