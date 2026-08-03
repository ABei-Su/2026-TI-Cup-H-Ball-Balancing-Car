#include "platform/uart_console.h"

#include <stddef.h>

#include "config/test_config.h"
#include "ti_msp_dl_config.h"

static volatile uint8_t s_rx_data[TEST_UART_RX_BUFFER_SIZE];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static volatile uint32_t s_rx_overflows;
static char s_command[TEST_UART_COMMAND_SIZE];
static uint16_t s_command_length;

static void write_character(char value)
{
    DL_UART_Main_transmitDataBlocking(DEBUG_UART_INST, (uint8_t)value);
}

static bool pop_byte(uint8_t *value)
{
    uint16_t tail;

    if (value == NULL) {
        return false;
    }
    tail = s_rx_tail;
    if (tail == s_rx_head) {
        return false;
    }
    *value = s_rx_data[tail];
    tail++;
    if (tail >= TEST_UART_RX_BUFFER_SIZE) {
        tail = 0U;
    }
    s_rx_tail = tail;
    return true;
}

void uart_console_init(void)
{
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_rx_overflows = 0U;
    s_command_length = 0U;
    NVIC_ClearPendingIRQ(DEBUG_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(DEBUG_UART_INST_INT_IRQN);
}

void uart_console_rx_isr(void)
{
    while (!DL_UART_Main_isRXFIFOEmpty(DEBUG_UART_INST)) {
        uint16_t head = s_rx_head;
        uint16_t next = (uint16_t)(head + 1U);
        uint8_t value = DL_UART_Main_receiveData(DEBUG_UART_INST);

        if (next >= TEST_UART_RX_BUFFER_SIZE) {
            next = 0U;
        }
        if (next == s_rx_tail) {
            s_rx_overflows++;
        } else {
            s_rx_data[head] = value;
            s_rx_head = next;
        }
    }
}

bool uart_console_read_line(char *line, uint16_t capacity)
{
    uint8_t value;

    if ((line == NULL) || (capacity < 2U)) {
        return false;
    }
    while (pop_byte(&value)) {
        if ((value == '\r') || (value == '\n')) {
            if (s_command_length > 0U) {
                uint16_t index;
                uint16_t count = s_command_length;
                if (count >= capacity) {
                    count = (uint16_t)(capacity - 1U);
                }
                for (index = 0U; index < count; index++) {
                    line[index] = s_command[index];
                }
                line[count] = '\0';
                s_command_length = 0U;
                return true;
            }
        } else if ((value >= 0x20U) && (value <= 0x7EU)) {
            if ((value >= (uint8_t)'a') && (value <= (uint8_t)'z')) {
                value = (uint8_t)(value - (uint8_t)'a' + (uint8_t)'A');
            }
            if (s_command_length < (TEST_UART_COMMAND_SIZE - 1U)) {
                s_command[s_command_length] = (char)value;
                s_command_length++;
            } else {
                s_command_length = 0U;
                uart_console_write("CMD,ERR=TOO_LONG\r\n");
            }
        }
    }
    return false;
}

uint32_t uart_console_overflow_count(void)
{
    return s_rx_overflows;
}

void uart_console_write(const char *text)
{
    if (text == NULL) {
        return;
    }
    while (*text != '\0') {
        write_character(*text);
        text++;
    }
}

void uart_console_write_u32(uint32_t value)
{
    char digits[10];
    uint8_t count = 0U;

    do {
        digits[count] = (char)('0' + (value % 10U));
        count++;
        value /= 10U;
    } while ((value != 0U) && (count < (uint8_t)sizeof(digits)));
    while (count > 0U) {
        count--;
        write_character(digits[count]);
    }
}

void uart_console_write_i32(int32_t value)
{
    uint32_t magnitude;

    if (value < 0) {
        write_character('-');
        magnitude = (uint32_t)(-(value + 1)) + 1U;
    } else {
        magnitude = (uint32_t)value;
    }
    uart_console_write_u32(magnitude);
}

void uart_console_write_hex8(uint8_t value)
{
    static const char hex[] = "0123456789ABCDEF";
    write_character(hex[(value >> 4U) & 0x0FU]);
    write_character(hex[value & 0x0FU]);
}
