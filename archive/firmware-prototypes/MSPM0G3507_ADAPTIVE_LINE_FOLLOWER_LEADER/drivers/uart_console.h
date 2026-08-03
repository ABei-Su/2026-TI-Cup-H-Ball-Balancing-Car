#ifndef UART_CONSOLE_H
#define UART_CONSOLE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void uart_console_init(void);
void uart_console_rx_isr(void);
bool uart_console_read_line(char *line, size_t capacity);
void uart_console_write(const char *text);
void uart_console_write_n(const char *data, size_t length);
uint32_t uart_console_rx_overflow_count(void);

#endif
