#include "drivers/uart_console.h"

#include "common/ring_buffer.h"
#include "config/robot_config.h"
#include "ti_msp_dl_config.h"

static uint8_t s_rx_storage[UART_RX_BUFFER_SIZE];
static ring_buffer_t s_rx_buffer;

/*
 * Send only bytes explicitly supplied by the caller.  This deterministic
 * FIFO producer avoids a TX level-interrupt retrigger after the software queue
 * becomes empty on a wireless transparent-UART link.  The 5 ms control timer
 * still pre-empts console output, so motor control timing remains protected.
 */
static void write_byte(uint8_t value)
{
    while (DL_UART_Main_isTXFIFOFull(DEBUG_UART_INST)) {
        __NOP();
    }
    DL_UART_Main_transmitData(DEBUG_UART_INST, value);
}

void uart_console_init(void)
{
    ring_buffer_init(&s_rx_buffer, s_rx_storage, UART_RX_BUFFER_SIZE);
    DL_UART_Main_disableInterrupt(
        DEBUG_UART_INST, DL_UART_MAIN_INTERRUPT_TX);
    NVIC_ClearPendingIRQ(DEBUG_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(DEBUG_UART_INST_INT_IRQN);
}

void uart_console_rx_isr(void)
{
    switch (DL_UART_Main_getPendingInterrupt(DEBUG_UART_INST)) {
        case DL_UART_MAIN_IIDX_RX:
            while (!DL_UART_Main_isRXFIFOEmpty(DEBUG_UART_INST)) {
                (void)ring_buffer_push_isr(
                    &s_rx_buffer, (uint8_t)DL_UART_Main_receiveData(DEBUG_UART_INST));
            }
            break;
        case DL_UART_MAIN_IIDX_TX:
            /* TX interrupts are intentionally unused in deterministic mode. */
            DL_UART_Main_disableInterrupt(
                DEBUG_UART_INST, DL_UART_MAIN_INTERRUPT_TX);
            break;
        default:
            break;
    }
}

bool uart_console_read_line(char *line, size_t capacity)
{
    static char pending[UART_COMMAND_BUFFER_SIZE];
    static size_t length;
    uint8_t value;

    while (ring_buffer_pop(&s_rx_buffer, &value)) {
        if ((value == '\r') || (value == '\n')) {
            if (length != 0U) {
                size_t i;
                size_t copy_length = (length < (capacity - 1U)) ? length : (capacity - 1U);
                for (i = 0U; i < copy_length; i++) {
                    line[i] = pending[i];
                }
                line[copy_length] = '\0';
                length = 0U;
                return true;
            }
        } else if ((value == 8U) || (value == 127U)) {
            if (length != 0U) {
                length--;
            }
        } else if (length < (sizeof(pending) - 1U)) {
            pending[length++] = (char)value;
        } else {
            length = 0U;
        }
    }
    return false;
}

void uart_console_write(const char *text)
{
    if (text == NULL) {
        return;
    }
    while (*text != '\0') {
        write_byte((uint8_t)*text);
        text++;
    }
}

void uart_console_write_n(const char *data, size_t length)
{
    size_t i;
    if (data == NULL) {
        return;
    }
    for (i = 0U; i < length; i++) {
        write_byte((uint8_t)data[i]);
    }
}

uint32_t uart_console_rx_overflow_count(void)
{
    return ring_buffer_overflow_count(&s_rx_buffer);
}
