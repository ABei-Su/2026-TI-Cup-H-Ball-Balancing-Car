#include <leader_integration/car_link_tx.h>

#include <ti_msp_dl_config.h>

#ifdef DEBUG_UART_INST

#ifndef LEADER_LINK_UART_INST
#define LEADER_LINK_UART_INST DEBUG_UART_INST
#endif

#define SOF0 0xA5U
#define SOF1 0x5AU
#define PROTOCOL_VERSION 0x01U
#define FLAG_RUN 0x01U
#define FLAG_ESTOP 0x02U
#define PI_SCALED_100000 314159LL

/* Match these three values to the first car, not the MG513X follower. */
#define LEADER_ENCODER_CPR_X1000 586794LL
#define LEADER_WHEEL_DIAMETER_MM 65LL
#define LEADER_TRACK_WIDTH_MM 161LL
#define LEADER_CONTROL_HZ 200LL
#define SPEED_Q_ONE 256LL

static uint16_t s_sequence;
static uint16_t s_tick_10ms;

static uint16_t crc16_update(uint16_t crc, uint8_t data)
{
    uint8_t bit;
    crc ^= (uint16_t)data << 8;
    for (bit = 0U; bit < 8U; ++bit) {
        crc = ((crc & 0x8000U) != 0U)
            ? (uint16_t)((crc << 1) ^ 0x1021U)
            : (uint16_t)(crc << 1);
    }
    return crc;
}

static void put_u16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static int16_t clamp_i16(int64_t value)
{
    if (value > 32767LL) {
        return 32767;
    }
    if (value < -32768LL) {
        return -32768;
    }
    return (int16_t)value;
}

static int32_t q8_to_mm_s(int32_t speed_q8)
{
    int64_t numerator = (int64_t)speed_q8 * LEADER_CONTROL_HZ *
        PI_SCALED_100000 * LEADER_WHEEL_DIAMETER_MM * 1000LL;
    int64_t denominator = SPEED_Q_ONE * 100000LL *
        LEADER_ENCODER_CPR_X1000;
    return (int32_t)(numerator / denominator);
}

void car_link_tx_reset(void)
{
    s_sequence = 0U;
    s_tick_10ms = 0U;
}

void car_link_tx_send_motion(int16_t linear_mm_s, int16_t angular_mrad_s,
                             bool running, bool emergency_stop)
{
    uint8_t frame[14];
    uint8_t i;
    uint16_t crc = 0xFFFFU;
    frame[0] = SOF0;
    frame[1] = SOF1;
    frame[2] = PROTOCOL_VERSION;
    frame[3] = (running ? FLAG_RUN : 0U) |
               (emergency_stop ? FLAG_ESTOP : 0U);
    put_u16(&frame[4], s_sequence++);
    put_u16(&frame[6], (uint16_t)linear_mm_s);
    put_u16(&frame[8], (uint16_t)angular_mrad_s);
    put_u16(&frame[10], s_tick_10ms++);
    for (i = 0U; i < 12U; ++i) {
        crc = crc16_update(crc, frame[i]);
    }
    put_u16(&frame[12], crc);
    for (i = 0U; i < sizeof(frame); ++i) {
        DL_UART_Main_transmitDataBlocking(LEADER_LINK_UART_INST, frame[i]);
    }
}

void car_link_tx_send_encoder_q8(int32_t left_speed_q8,
                                 int32_t right_speed_q8,
                                 bool running, bool emergency_stop)
{
    int32_t left_mm_s = q8_to_mm_s(left_speed_q8);
    int32_t right_mm_s = q8_to_mm_s(right_speed_q8);
    int64_t linear = ((int64_t)left_mm_s + right_mm_s) / 2LL;
    int64_t angular = ((int64_t)right_mm_s - left_mm_s) * 1000LL /
                      LEADER_TRACK_WIDTH_MM;
    car_link_tx_send_motion(clamp_i16(linear), clamp_i16(angular),
                            running, emergency_stop);
}

#endif
