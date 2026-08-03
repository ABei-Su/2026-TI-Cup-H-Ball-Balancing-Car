#include <drivers/yahboom_ir8_sensor.h>

#include <config/robot_config.h>
#include <ti_msp_dl_config.h>

#if (LINE_SENSOR_FILTER_SAMPLES < 1U) || (LINE_SENSOR_FILTER_SAMPLES > 255U)
#error "LINE_SENSOR_FILTER_SAMPLES must be in the range 1..255"
#endif

#define IR8_UART_FRAME_SIZE             43U
#define IR8_UART_FRAME_BUFFER_SIZE      48U

static uint8_t s_history[LINE_SENSOR_FILTER_SAMPLES];
static uint16_t s_black_votes[8];
static uint16_t s_history_index;
static uint16_t s_history_count;
static uint8_t s_stable_black;
static volatile char s_frame_buffer[IR8_UART_FRAME_BUFFER_SIZE];
static volatile uint8_t s_frame_length;
static volatile bool s_receiving_frame;
static volatile uint8_t s_latest_high_mask;
static volatile uint32_t s_frame_count;
static volatile uint32_t s_frame_error_count;
static uint32_t s_last_read_frame_count;
static uint16_t s_frame_age_ticks;
static uint32_t s_service_frame_count;
static uint32_t s_last_frame_ms;
static uint32_t s_last_command_ms;

#if (LINE_SENSOR_REVERSE_ORDER != 0)
static uint8_t reverse_bits(uint8_t value)
{
    value = (uint8_t)(((value & 0x55U) << 1U) |
                      ((value & 0xAAU) >> 1U));
    value = (uint8_t)(((value & 0x33U) << 2U) |
                      ((value & 0xCCU) >> 2U));
    return (uint8_t)((value << 4U) | (value >> 4U));
}
#endif

static uint8_t high_to_black_mask(uint8_t high_mask)
{
#if (LINE_SENSOR_BLACK_IS_LOW != 0)
    return (uint8_t)~high_mask;
#else
    return high_mask;
#endif
}

static uint8_t count_bits(uint8_t value)
{
    uint8_t count = 0U;

    while (value != 0U) {
        count = (uint8_t)(count + (value & 1U));
        value >>= 1U;
    }
    return count;
}

/*
 * 每收到一帧新的 UART 数据才更新一次历史，避免控制循环在新帧到达前
 * 重复累计同一个瞬时异常。每一路对最近 N 帧取二值平均（多数表决）；
 * 窗口尚未填满且票数相同时保持原状态，防止启动阶段来回跳变。
 */
static void update_filtered_black(uint8_t black)
{
    uint8_t i;
    uint8_t expired = 0U;

    if (s_history_count >= LINE_SENSOR_FILTER_SAMPLES) {
        expired = s_history[s_history_index];
    } else {
        s_history_count++;
    }

    for (i = 0U; i < 8U; ++i) {
        uint8_t bit = (uint8_t)(1U << i);

        if ((expired & bit) != 0U) {
            s_black_votes[i]--;
        }
        if ((black & bit) != 0U) {
            s_black_votes[i]++;
        }
        if ((uint16_t)(s_black_votes[i] * 2U) > s_history_count) {
            s_stable_black |= bit;
        } else if ((uint16_t)(s_black_votes[i] * 2U) < s_history_count) {
            s_stable_black &= (uint8_t)~bit;
        }
    }

    s_history[s_history_index] = black;
    s_history_index++;
    if (s_history_index >= LINE_SENSOR_FILTER_SAMPLES) {
        s_history_index = 0U;
    }
}

/*
 * 解析传感器的数字帧：
 * $D,x1:0,x2:0,x3:0,x4:0,x5:0,x6:0,x7:0,x8:0#
 * 数字 0 表示黑线，数字 1 表示白色背景。
 */
static bool parse_digital_frame(uint8_t *high_mask)
{
    uint8_t mask = 0U;
    uint8_t i;

    if ((s_frame_length != IR8_UART_FRAME_SIZE) ||
        (s_frame_buffer[0] != '$') ||
        (s_frame_buffer[1] != 'D') ||
        (s_frame_buffer[IR8_UART_FRAME_SIZE - 1U] != '#')) {
        return false;
    }

    for (i = 0U; i < 8U; ++i) {
        uint8_t base = (uint8_t)(2U + i * 5U);
        char value = s_frame_buffer[base + 4U];

        if ((s_frame_buffer[base] != ',') ||
            (s_frame_buffer[base + 1U] != 'x') ||
            (s_frame_buffer[base + 2U] != (char)('1' + i)) ||
            (s_frame_buffer[base + 3U] != ':') ||
            ((value != '0') && (value != '1'))) {
            return false;
        }
        if (value == '1') {
            mask |= (uint8_t)(1U << i);
        }
    }

#if (LINE_SENSOR_REVERSE_ORDER != 0)
    mask = reverse_bits(mask);
#endif
    *high_mask = mask;
    return true;
}

/* 按字节接收，并以 '$' 和 '#' 作为一帧的起止标记。 */
static void receive_byte(uint8_t value)
{
    uint8_t high_mask;

    if (value == (uint8_t)'$') {
        s_frame_length = 0U;
        s_receiving_frame = true;
    } else if (!s_receiving_frame) {
        return;
    }

    if (s_frame_length >= IR8_UART_FRAME_BUFFER_SIZE) {
        s_receiving_frame = false;
        s_frame_length = 0U;
        s_frame_error_count++;
        return;
    }
    s_frame_buffer[s_frame_length++] = (char)value;

    if (value != (uint8_t)'#') {
        return;
    }

    s_receiving_frame = false;
    if (parse_digital_frame(&high_mask)) {
        /* 先写完整数据，再递增帧计数，控制环可据此取得一致快照。 */
        s_latest_high_mask = high_mask;
        s_frame_count++;
    } else {
        s_frame_error_count++;
    }
    s_frame_length = 0U;
}

/* 清空 UART1 接收 FIFO，既供中断使用，也供前台轮询兜底使用。 */
static void drain_rx_fifo(void)
{
    while (!DL_UART_Main_isRXFIFOEmpty(SENSOR_UART_INST)) {
        receive_byte(DL_UART_Main_receiveData(SENSOR_UART_INST));
    }
}

/* 命令三个字段依次为：退出校准、关闭模拟量、开启数字量。 */
static void send_digital_stream_command(void)
{
    static const char command[] = "$0,0,1#";
    uint8_t i;

    for (i = 0U; i < (uint8_t)(sizeof(command) - 1U); ++i) {
        DL_UART_Main_transmitDataBlocking(
            SENSOR_UART_INST, (uint8_t)command[i]);
    }
}

void yahboom_ir8_sensor_init(void)
{
    uint16_t i;

    s_stable_black = 0U;
    s_history_index = 0U;
    s_history_count = 0U;
    for (i = 0U; i < LINE_SENSOR_FILTER_SAMPLES; ++i) {
        s_history[i] = 0U;
    }
    for (i = 0U; i < 8U; ++i) {
        s_black_votes[i] = 0U;
    }
    s_frame_length = 0U;
    s_receiving_frame = false;
    s_latest_high_mask = 0xFFU;
    s_frame_count = 0U;
    s_frame_error_count = 0U;
    s_last_read_frame_count = 0U;
    s_frame_age_ticks = UINT16_MAX;
    s_service_frame_count = 0U;
    s_last_frame_ms = 0U;
    s_last_command_ms = 0U;

    NVIC_SetPriority(SENSOR_UART_INST_INT_IRQN, 1U);
    NVIC_ClearPendingIRQ(SENSOR_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(SENSOR_UART_INST_INT_IRQN);
}

void yahboom_ir8_sensor_service(uint32_t now_ms)
{
    uint32_t frame_count;
    bool stream_missing;
    bool retry_due;

    /*
     * 中断路径通常负责接收；这里再轮询一次 FIFO，兼容调试期间
     * UART 中断未及时进入的情况。
     */
    NVIC_DisableIRQ(SENSOR_UART_INST_INT_IRQN);
    drain_rx_fifo();
    NVIC_EnableIRQ(SENSOR_UART_INST_INT_IRQN);

    frame_count = s_frame_count;
    if (frame_count != s_service_frame_count) {
        s_service_frame_count = frame_count;
        s_last_frame_ms = now_ms;
    }

    stream_missing = (frame_count == 0U) ||
        ((uint32_t)(now_ms - s_last_frame_ms) >=
         LINE_SENSOR_UART_RETRY_MS);
    retry_due =
        (now_ms >= LINE_SENSOR_UART_START_DELAY_MS) &&
        ((uint32_t)(now_ms - s_last_command_ms) >=
         LINE_SENSOR_UART_RETRY_MS);
    if (stream_missing && retry_due) {
        send_digital_stream_command();
        s_last_command_ms = now_ms;
    }
}

void yahboom_ir8_sensor_uart_isr(void)
{
    (void)DL_UART_Main_getPendingInterrupt(SENSOR_UART_INST);
    drain_rx_fifo();
}

yahboom_ir8_sample_t yahboom_ir8_sensor_read(void)
{
    static const int16_t weights[8] = {
        -3500, -2500, -1500, -500, 500, 1500, 2500, 3500
    };
    yahboom_ir8_sample_t sample;
    uint32_t frame_count = s_frame_count;
    uint8_t high;
    uint8_t black;
    int32_t weighted_sum = 0;
    int32_t raw_weighted_sum = 0;
    uint8_t i;
    bool new_frame = false;

    if (frame_count != s_last_read_frame_count) {
        s_last_read_frame_count = frame_count;
        s_frame_age_ticks = 0U;
        new_frame = true;
    } else if (s_frame_age_ticks < UINT16_MAX) {
        s_frame_age_ticks++;
    }

    sample.communication_ok =
        (frame_count != 0U) &&
        (s_frame_age_ticks <= LINE_SENSOR_UART_STALE_TICKS);
    if (sample.communication_ok) {
        high = s_latest_high_mask;
        black = high_to_black_mask(high);
        if (new_frame) {
            update_filtered_black(black);
        }
    } else {
        /* 串口超时后立即清除轨迹，禁止使用最后一帧继续控制车辆。 */
        high = 0xFFU;
        black = 0U;
        s_stable_black = 0U;
        s_history_index = 0U;
        s_history_count = 0U;
        for (i = 0U; i < 8U; ++i) {
            s_black_votes[i] = 0U;
        }
    }

    sample.high_mask = high;
    sample.raw_black_mask = black;
    sample.raw_active_count = count_bits(sample.raw_black_mask);
    sample.black_mask = s_stable_black;
    sample.active_count = count_bits(sample.black_mask);
    for (i = 0U; i < 8U; ++i) {
        uint8_t bit = (uint8_t)(1U << i);

        if ((sample.raw_black_mask & bit) != 0U) {
            raw_weighted_sum += weights[i];
        }
        if ((sample.black_mask & bit) != 0U) {
            weighted_sum += weights[i];
        }
    }
    sample.raw_line_valid =
        sample.communication_ok && (sample.raw_active_count != 0U);
    sample.line_valid =
        sample.communication_ok && (sample.active_count != 0U);
    sample.junction = sample.communication_ok &&
        (sample.active_count >= LINE_JUNCTION_MIN_CHANNELS);
    sample.position = sample.line_valid ?
        (weighted_sum / sample.active_count) : 0;
    sample.raw_position = sample.raw_line_valid ?
        (raw_weighted_sum / sample.raw_active_count) : 0;
    sample.new_frame = new_frame;
    sample.frame_count = frame_count;
    sample.frame_error_count = s_frame_error_count;
    return sample;
}
