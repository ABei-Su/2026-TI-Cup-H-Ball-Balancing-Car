#ifndef USB_BENCH_APP_H
#define USB_BENCH_APP_H

void app_init(void);
void app_process(void);
void app_control_isr(void);
void app_uart_rx_isr(void);

#endif
