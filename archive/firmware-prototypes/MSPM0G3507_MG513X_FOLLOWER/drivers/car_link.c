#include <drivers/car_link.h>

#include <common/ring_buffer.h>
#include <config/robot_config.h>
#include <ti_msp_dl_config.h>

#define SOF0 0xA5U
#define SOF1 0x5AU
#define PROTOCOL_VERSION 0x01U

static uint8_t s_rx_storage[CAR_LINK_RX_BUFFER_SIZE];
static ring_buffer_t s_rx;
static uint8_t s_frame[CAR_LINK_FRAME_SIZE];
static uint8_t s_frame_index;
static car_link_sample_t s_queue[CAR_LINK_QUEUE_CAPACITY];
static volatile uint16_t s_q_head;
static volatile uint16_t s_q_tail;
static uint16_t s_q_count;
static uint16_t s_last_sequence;
static bool s_have_sequence;
static car_link_sample_t s_last_sample;
static car_link_sample_t s_latest_sample;
static bool s_latest_valid;
static bool s_run_seen;
static volatile uint16_t s_age_ticks;
static car_link_stats_t s_stats;

static uint16_t crc16_update(uint16_t crc, uint8_t data)
{
    uint8_t bit;
    /*
     * Keep the CRC state volatile on purpose. tiarmclang otherwise
     * recognizes this eight-bit loop and replaces it with a generated
     * 512-byte lookup table. Some J-Link/CCS combinations fail while
     * downloading that separate .rodata block even though the code image
     * is valid. The bitwise implementation is protocol-identical and its
     * small runtime cost is negligible at the 100 Hz link rate.
     */
    volatile uint16_t state = (uint16_t)(crc ^ ((uint16_t)data << 8));
    for (bit = 0U; bit < 8U; ++bit) {
        if ((state & 0x8000U) != 0U) {
            state = (uint16_t)((state << 1) ^ 0x1021U);
        } else {
            state = (uint16_t)(state << 1);
        }
    }
    return state;
}

static uint16_t frame_crc(const uint8_t *frame)
{
    uint8_t i;
    uint16_t crc = 0xFFFFU;
    for (i = 0U; i < (CAR_LINK_FRAME_SIZE - 2U); ++i) {
        crc = crc16_update(crc, frame[i]);
    }
    return crc;
}

static uint16_t read_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static int16_t read_i16(const uint8_t *p)
{
    return (int16_t)read_u16(p);
}

static void queue_push(const car_link_sample_t *sample)
{
    uint16_t next = (uint16_t)(s_q_head + 1U);
    if (next >= CAR_LINK_QUEUE_CAPACITY) {
        next = 0U;
    }
    if (s_q_count >= (CAR_LINK_QUEUE_CAPACITY - 1U)) {
        s_q_tail++;
        if (s_q_tail >= CAR_LINK_QUEUE_CAPACITY) {
            s_q_tail = 0U;
        }
        s_q_count--;
    }
    s_queue[s_q_head] = *sample;
    s_q_head = next;
    s_q_count++;
    s_stats.queued_frames = s_q_count;
}

static void accept_frame(void)
{
    car_link_sample_t sample;
    uint16_t received_crc;
    uint16_t gap;
    uint16_t copies;

    if (s_frame[2] != PROTOCOL_VERSION) {
        return;
    }
    received_crc = read_u16(&s_frame[12]);
    if (received_crc != frame_crc(s_frame)) {
        s_stats.crc_errors++;
        return;
    }

    sample.flags = s_frame[3];
    sample.sequence = read_u16(&s_frame[4]);
    sample.linear_mm_s = read_i16(&s_frame[6]);
    sample.angular_mrad_s = read_i16(&s_frame[8]);
    sample.leader_tick_10ms = read_u16(&s_frame[10]);

    if ((sample.linear_mm_s > CAR_LINK_MAX_LINEAR_MM_S) ||
        (sample.linear_mm_s < -CAR_LINK_MAX_LINEAR_MM_S) ||
        (sample.angular_mrad_s > CAR_LINK_MAX_ANGULAR_MRAD_S) ||
        (sample.angular_mrad_s < -CAR_LINK_MAX_ANGULAR_MRAD_S)) {
        return;
    }

    if (s_have_sequence) {
        gap = (uint16_t)(sample.sequence - s_last_sequence);
        if (gap == 0U) {
            return;
        }
        if (gap > 1U) {
            s_stats.sequence_gaps += (uint16_t)(gap - 1U);
            if (gap <= CAR_LINK_MAX_RECOVERABLE_GAP_FRAMES) {
                for (copies = 1U; copies < gap; ++copies) {
                    car_link_sample_t recovered = s_last_sample;
                    recovered.sequence =
                        (uint16_t)(s_last_sequence + copies);
                    recovered.leader_tick_10ms =
                        (uint16_t)(s_last_sample.leader_tick_10ms + copies);
                    queue_push(&recovered);
                }
            } else {
                car_link_flush();
            }
        }
    }
    if ((sample.flags & CAR_LINK_FLAG_ESTOP) != 0U) {
        car_link_flush();
    }
    if (((sample.flags & CAR_LINK_FLAG_RUN) != 0U) && !s_run_seen) {
        car_link_flush();
        s_run_seen = true;
    }
    s_last_sequence = sample.sequence;
    s_last_sample = sample;
    s_have_sequence = true;
    s_latest_sample = sample;
    s_latest_valid = true;
    queue_push(&sample);
    s_age_ticks = 0U;
    s_stats.valid_frames++;
}

static void consume_byte(uint8_t value)
{
    if (s_frame_index == 0U) {
        if (value == SOF0) {
            s_frame[0] = value;
            s_frame_index = 1U;
        }
        return;
    }
    if (s_frame_index == 1U) {
        if (value == SOF1) {
            s_frame[1] = value;
            s_frame_index = 2U;
        } else {
            s_frame_index = (value == SOF0) ? 1U : 0U;
        }
        return;
    }
    s_frame[s_frame_index++] = value;
    if (s_frame_index == CAR_LINK_FRAME_SIZE) {
        accept_frame();
        s_frame_index = 0U;
    }
}

void car_link_init(void)
{
    ring_buffer_init(&s_rx, s_rx_storage, CAR_LINK_RX_BUFFER_SIZE);
    car_link_flush();
    s_frame_index = 0U;
    s_have_sequence = false;
    s_age_ticks = CAR_LINK_TIMEOUT_TICKS;
    NVIC_ClearPendingIRQ(CAR_LINK_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(CAR_LINK_UART_INST_INT_IRQN);
}

void car_link_rx_isr(void)
{
    if (DL_UART_Main_getPendingInterrupt(CAR_LINK_UART_INST) ==
        DL_UART_MAIN_IIDX_RX) {
        while (!DL_UART_Main_isRXFIFOEmpty(CAR_LINK_UART_INST)) {
            (void)ring_buffer_push_isr(
                &s_rx, (uint8_t)DL_UART_Main_receiveData(CAR_LINK_UART_INST));
        }
    }
}

void car_link_process(void)
{
    uint8_t value;
    while (ring_buffer_pop(&s_rx, &value)) {
        consume_byte(value);
    }
    s_stats.rx_overflows = ring_buffer_overflow_count(&s_rx);
}

bool car_link_pop_delayed(car_link_sample_t *sample)
{
    if ((sample == 0) || (s_q_count <= CAR_LINK_DEFAULT_DELAY_FRAMES)) {
        return false;
    }
    *sample = s_queue[s_q_tail];
    s_q_tail++;
    if (s_q_tail >= CAR_LINK_QUEUE_CAPACITY) {
        s_q_tail = 0U;
    }
    s_q_count--;
    s_stats.queued_frames = s_q_count;
    return true;
}

bool car_link_get_latest(car_link_sample_t *sample)
{
    if ((sample == 0) || !s_latest_valid) {
        return false;
    }
    *sample = s_latest_sample;
    return true;
}

bool car_link_is_fresh(void)
{
    return s_age_ticks < CAR_LINK_TIMEOUT_TICKS;
}

void car_link_control_tick(void)
{
    if (s_age_ticks < 0xFFFFU) {
        s_age_ticks++;
    }
}

void car_link_flush(void)
{
    s_q_head = 0U;
    s_q_tail = 0U;
    s_q_count = 0U;
    s_stats.queued_frames = 0U;
    s_latest_valid = false;
    s_run_seen = false;
}

void car_link_get_stats(car_link_stats_t *stats)
{
    if (stats != 0) {
        *stats = s_stats;
    }
}
