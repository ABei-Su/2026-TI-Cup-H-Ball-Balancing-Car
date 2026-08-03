#ifndef FOLLOWER_APP_H
#define FOLLOWER_APP_H

#include <stdint.h>

void app_init(uint32_t reset_cause);
void app_process(void);
void app_uart_rx_isr(void);

#endif
