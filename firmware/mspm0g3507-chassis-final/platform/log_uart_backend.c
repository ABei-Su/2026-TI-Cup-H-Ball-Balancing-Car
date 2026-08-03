#include "platform/log_uart_backend.h"

#include "ti_msp_dl_config.h"

#define LOG_TX_BUFFER_SIZE       512U
#define LOG_PROCESS_BYTE_BUDGET   32U

static uint8_t s_tx_buffer[LOG_TX_BUFFER_SIZE];
static uint16_t s_tx_head;
static uint16_t s_tx_tail;
static uint32_t s_dropped_count;

static uint16_t next_index(uint16_t index)
{
    index++;
    if (index >= LOG_TX_BUFFER_SIZE) {
        index = 0U;
    }
    return index;
}

static uint16_t free_space(void)
{
    uint16_t used;

    if (s_tx_head >= s_tx_tail) {
        used = (uint16_t)(s_tx_head - s_tx_tail);
    } else {
        used = (uint16_t)(LOG_TX_BUFFER_SIZE -
                          (uint16_t)(s_tx_tail - s_tx_head));
    }
    return (uint16_t)((LOG_TX_BUFFER_SIZE - 1U) - used);
}

void log_uart_backend_init(void)
{
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_dropped_count = 0U;
}

bool log_uart_backend_enqueue(const uint8_t *data, uint16_t length)
{
    uint16_t index;

    if ((data == 0) || (length == 0U)) {
        return false;
    }
    if (length > free_space()) {
        s_dropped_count++;
        return false;
    }

    for (index = 0U; index < length; index++) {
        s_tx_buffer[s_tx_head] = data[index];
        s_tx_head = next_index(s_tx_head);
    }
    return true;
}

void log_uart_backend_process(void)
{
    uint16_t budget = LOG_PROCESS_BYTE_BUDGET;

    while ((s_tx_tail != s_tx_head) && (budget > 0U)) {
        if (DL_UART_Main_isTXFIFOFull(DEBUG_UART_INST)) {
            break;
        }
        DL_UART_Main_transmitData(DEBUG_UART_INST,
                                 s_tx_buffer[s_tx_tail]);
        s_tx_tail = next_index(s_tx_tail);
        budget--;
    }
}

uint32_t log_uart_backend_get_dropped_count(void)
{
    return s_dropped_count;
}
