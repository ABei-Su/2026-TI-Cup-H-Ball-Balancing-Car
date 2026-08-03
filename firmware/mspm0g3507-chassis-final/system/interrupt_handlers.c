#include <drivers/encoder.h>
#include <drivers/yahboom_ir8_sensor.h>
#include <app/app.h>
#include <system/control_loop.h>
#include <ti_msp_dl_config.h>

void CONTROL_TIMER_INST_IRQHandler(void)
{
    if (DL_TimerG_getPendingInterrupt(CONTROL_TIMER_INST) ==
        DL_TIMER_IIDX_ZERO) {
        control_loop_isr();
    }
}

void GROUP1_IRQHandler(void)
{
    encoder_handle_gpio_interrupt();
}

void DEBUG_UART_INST_IRQHandler(void)
{
    app_uart_rx_isr();
}

void SENSOR_UART_INST_IRQHandler(void)
{
    yahboom_ir8_sensor_uart_isr();
}
