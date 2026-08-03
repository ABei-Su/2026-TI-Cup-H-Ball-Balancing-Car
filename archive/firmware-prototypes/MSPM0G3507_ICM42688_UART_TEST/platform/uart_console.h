#ifndef UART_CONSOLE_H
#define UART_CONSOLE_H

#include <stdbool.h>
#include <stdint.h>

void uart_console_init(void);
void uart_console_rx_isr(void);
bool uart_console_read_line(char *line, uint16_t capacity);
uint32_t uart_console_overflow_count(void);
void uart_console_write(const char *text);
void uart_console_write_u32(uint32_t value);
void uart_console_write_i32(int32_t value);
void uart_console_write_hex8(uint8_t value);

#endif
