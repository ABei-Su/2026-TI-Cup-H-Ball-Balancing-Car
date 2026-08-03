#ifndef PLATFORM_LOG_UART_BACKEND_H
#define PLATFORM_LOG_UART_BACKEND_H

#include <stdbool.h>
#include <stdint.h>

void log_uart_backend_init(void);

bool log_uart_backend_enqueue(const uint8_t *data, uint16_t length);

void log_uart_backend_process(void);
uint32_t log_uart_backend_get_dropped_count(void);

#endif
