#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "ti_msp_dl_config.h"

#define REQ0 0xA5U
#define REQ1 0x5AU
#define RSP0 0x5AU
#define RSP1 0xA5U
#define CMD_PING 0x01U
#define CMD_UPLOAD_ACK 0x02U
#define CMD_DOWNLOAD 0x03U
#define CMD_STATS 0x04U
#define CMD_UPLOAD_STREAM 0x05U
#define CMD_DOWNLOAD_BURST 0x06U
#define MAX_PAYLOAD 512U
#define RX_RING_SIZE 2048U

typedef struct {
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint32_t framing_errors;
    uint32_t rx_overflows;
    uint32_t stream_frames;
    uint32_t stream_bytes;
    uint32_t sequence_gaps;
} bench_stats_t;

typedef struct {
    uint8_t state;
    uint8_t command;
    uint16_t sequence;
    uint16_t length;
    uint16_t index;
    uint16_t received_crc;
    uint8_t payload[MAX_PAYLOAD];
} parser_t;

static volatile uint8_t g_rx_ring[RX_RING_SIZE];
static volatile uint16_t g_rx_head;
static volatile uint16_t g_rx_tail;
static volatile bench_stats_t g_stats;
static parser_t g_parser;
static uint16_t g_stream_expected;
static bool g_stream_sequence_valid;

static uint16_t crc16_update(uint16_t crc, uint8_t data)
{
    uint8_t bit;
    crc ^= (uint16_t)data << 8;
    for (bit = 0U; bit < 8U; ++bit) {
        crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                              : (uint16_t)(crc << 1);
    }
    return crc;
}

static uint16_t packet_crc(uint8_t command, uint16_t sequence,
                           uint16_t length, const uint8_t *payload)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    crc = crc16_update(crc, command);
    crc = crc16_update(crc, (uint8_t)sequence);
    crc = crc16_update(crc, (uint8_t)(sequence >> 8));
    crc = crc16_update(crc, (uint8_t)length);
    crc = crc16_update(crc, (uint8_t)(length >> 8));
    for (i = 0U; i < length; ++i) {
        crc = crc16_update(crc, payload[i]);
    }
    return crc;
}

static void tx_byte(uint8_t value)
{
    DL_UART_Main_transmitDataBlocking(BENCH_UART_INST, value);
}

static void tx_u16(uint16_t value)
{
    tx_byte((uint8_t)value);
    tx_byte((uint8_t)(value >> 8));
}

static void send_packet(uint8_t command, uint16_t sequence,
                        const uint8_t *payload, uint16_t length)
{
    uint16_t i;
    uint16_t crc = packet_crc(command, sequence, length, payload);
    tx_byte(RSP0);
    tx_byte(RSP1);
    tx_byte(command);
    tx_u16(sequence);
    tx_u16(length);
    for (i = 0U; i < length; ++i) {
        tx_byte(payload[i]);
    }
    tx_u16(crc);
}

static void put_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
    dst[2] = (uint8_t)(value >> 16);
    dst[3] = (uint8_t)(value >> 24);
}

static void send_stats(uint16_t sequence)
{
    uint8_t payload[28];
    put_u32_le(&payload[0], g_stats.valid_frames);
    put_u32_le(&payload[4], g_stats.crc_errors);
    put_u32_le(&payload[8], g_stats.framing_errors);
    put_u32_le(&payload[12], g_stats.rx_overflows);
    put_u32_le(&payload[16], g_stats.stream_frames);
    put_u32_le(&payload[20], g_stats.stream_bytes);
    put_u32_le(&payload[24], g_stats.sequence_gaps);
    send_packet((uint8_t)(CMD_STATS | 0x80U), sequence, payload, sizeof(payload));
}

static void send_download_burst(uint16_t first_sequence,
                                const uint8_t *request, uint16_t request_length)
{
    uint16_t count;
    uint16_t length;
    uint16_t frame;
    uint16_t i;
    uint8_t payload[MAX_PAYLOAD];
    if (request_length != 4U) {
        ++g_stats.framing_errors;
        return;
    }
    count = (uint16_t)request[0] | ((uint16_t)request[1] << 8);
    length = (uint16_t)request[2] | ((uint16_t)request[3] << 8);
    if ((count == 0U) || (count > 1000U) || (length > MAX_PAYLOAD)) {
        ++g_stats.framing_errors;
        return;
    }
    for (frame = 0U; frame < count; ++frame) {
        for (i = 0U; i < length; ++i) {
            payload[i] = (uint8_t)(frame + i);
        }
        send_packet((uint8_t)(CMD_DOWNLOAD_BURST | 0x80U),
                    (uint16_t)(first_sequence + frame), payload, length);
    }
}

static void handle_packet(void)
{
    uint8_t reply[2];
    uint16_t requested;
    uint16_t i;
    ++g_stats.valid_frames;
    switch (g_parser.command) {
        case CMD_PING:
            send_packet((uint8_t)(CMD_PING | 0x80U), g_parser.sequence,
                        g_parser.payload, g_parser.length);
            break;
        case CMD_UPLOAD_ACK:
            reply[0] = (uint8_t)g_parser.length;
            reply[1] = (uint8_t)(g_parser.length >> 8);
            send_packet((uint8_t)(CMD_UPLOAD_ACK | 0x80U), g_parser.sequence,
                        reply, sizeof(reply));
            break;
        case CMD_DOWNLOAD:
            if (g_parser.length != 2U) {
                ++g_stats.framing_errors;
                break;
            }
            requested = (uint16_t)g_parser.payload[0] |
                        ((uint16_t)g_parser.payload[1] << 8);
            if (requested > MAX_PAYLOAD) {
                requested = MAX_PAYLOAD;
            }
            for (i = 0U; i < requested; ++i) {
                g_parser.payload[i] = (uint8_t)(g_parser.sequence + i);
            }
            send_packet((uint8_t)(CMD_DOWNLOAD | 0x80U), g_parser.sequence,
                        g_parser.payload, requested);
            break;
        case CMD_STATS:
            send_stats(g_parser.sequence);
            break;
        case CMD_UPLOAD_STREAM:
            if (g_parser.sequence == 0U) {
                g_stream_sequence_valid = false;
            }
            if (g_stream_sequence_valid && g_parser.sequence != g_stream_expected) {
                g_stats.sequence_gaps +=
                    (uint16_t)(g_parser.sequence - g_stream_expected);
            }
            g_stream_expected = (uint16_t)(g_parser.sequence + 1U);
            g_stream_sequence_valid = true;
            ++g_stats.stream_frames;
            g_stats.stream_bytes += g_parser.length;
            break;
        case CMD_DOWNLOAD_BURST:
            send_download_burst(g_parser.sequence, g_parser.payload, g_parser.length);
            break;
        default:
            ++g_stats.framing_errors;
            break;
    }
}

static void parser_reset(void)
{
    memset(&g_parser, 0, sizeof(g_parser));
}

static void parser_consume(uint8_t value)
{
    static uint8_t header[5];
    static uint8_t header_index;
    uint16_t calculated_crc;
    switch (g_parser.state) {
        case 0U:
            if (value == REQ0) {
                g_parser.state = 1U;
            }
            break;
        case 1U:
            if (value == REQ1) {
                g_parser.state = 2U;
                header_index = 0U;
            } else {
                g_parser.state = (value == REQ0) ? 1U : 0U;
            }
            break;
        case 2U:
            header[header_index++] = value;
            if (header_index == sizeof(header)) {
                g_parser.command = header[0];
                g_parser.sequence = (uint16_t)header[1] |
                                    ((uint16_t)header[2] << 8);
                g_parser.length = (uint16_t)header[3] |
                                  ((uint16_t)header[4] << 8);
                g_parser.index = 0U;
                if (g_parser.length > MAX_PAYLOAD) {
                    ++g_stats.framing_errors;
                    parser_reset();
                } else {
                    g_parser.state = (g_parser.length == 0U) ? 4U : 3U;
                }
            }
            break;
        case 3U:
            g_parser.payload[g_parser.index++] = value;
            if (g_parser.index == g_parser.length) {
                g_parser.state = 4U;
            }
            break;
        case 4U:
            g_parser.received_crc = value;
            g_parser.state = 5U;
            break;
        case 5U:
            g_parser.received_crc |= (uint16_t)value << 8;
            calculated_crc = packet_crc(g_parser.command, g_parser.sequence,
                                        g_parser.length, g_parser.payload);
            if (calculated_crc == g_parser.received_crc) {
                handle_packet();
            } else {
                ++g_stats.crc_errors;
            }
            parser_reset();
            break;
        default:
            parser_reset();
            break;
    }
}

void BENCH_UART_INST_IRQHandler(void)
{
    if (DL_UART_Main_getPendingInterrupt(BENCH_UART_INST) ==
        DL_UART_MAIN_IIDX_RX) {
        while (!DL_UART_Main_isRXFIFOEmpty(BENCH_UART_INST)) {
            uint8_t value = (uint8_t)DL_UART_Main_receiveData(BENCH_UART_INST);
            uint16_t next = (uint16_t)((g_rx_head + 1U) % RX_RING_SIZE);
            if (next == g_rx_tail) {
                ++g_stats.rx_overflows;
            } else {
                g_rx_ring[g_rx_head] = value;
                g_rx_head = next;
            }
        }
    }
}

int main(void)
{
    SYSCFG_DL_init();
    parser_reset();
    NVIC_ClearPendingIRQ(BENCH_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(BENCH_UART_INST_INT_IRQN);
    while (1) {
        while (g_rx_tail != g_rx_head) {
            uint8_t value = g_rx_ring[g_rx_tail];
            g_rx_tail = (uint16_t)((g_rx_tail + 1U) % RX_RING_SIZE);
            parser_consume(value);
        }
    }
}
