#include <app/app.h>

#include <stdio.h>
#include <string.h>

#include <common/ring_buffer.h>
#include <config/robot_config.h>
#include <control/line_controller.h>
#include <control/motion_controller.h>
#include <drivers/encoder.h>
#include <drivers/ganv_line_sensor.h>
#include <drivers/jy61p.h>
#include <drivers/motor_driver.h>
#include <system/control_loop.h>
#include <ti_msp_dl_config.h>

#define UART_RX_STORAGE_SIZE 128U
#define UART_COMMAND_SIZE     32U
#define UART_COMMAND_IDLE_TICKS 10U

static ring_buffer_t s_uart_rx;
static uint8_t s_uart_rx_storage[UART_RX_STORAGE_SIZE];
static char s_uart_command[UART_COMMAND_SIZE];
static uint8_t s_uart_command_length;
static uint8_t s_uart_command_idle_ticks;
static bool s_stream_enabled;

static void telemetry_write(void);

static void uart_write(const char *text)
{
    while (*text != '\0') {
        DL_UART_Main_transmitDataBlocking(DEBUG_UART_INST,
                                          (uint8_t)*text);
        text++;
    }
}

static void execute_command(void)
{
    while ((s_uart_command_length > 0U) &&
           (s_uart_command[s_uart_command_length - 1U] == ' ')) {
        s_uart_command_length--;
    }
    s_uart_command[s_uart_command_length] = '\0';
    if (s_uart_command_length == 0U) {
        return;
    }

    if ((strcmp(s_uart_command, "RUN") == 0) ||
        (strcmp(s_uart_command, "START") == 0) ||
        (strcmp(s_uart_command, "R") == 0)) {
        control_loop_request_start();
        uart_write("CMD,ACK=RUN,STATE=QUEUED\r\n");
    } else if ((strcmp(s_uart_command, "STOP") == 0) ||
               (strcmp(s_uart_command, "S") == 0)) {
        control_loop_request_stop();
        uart_write("CMD,ACK=STOP,STATE=QUEUED\r\n");
    } else if (strcmp(s_uart_command, "STATUS") == 0) {
        telemetry_write();
    } else if (strcmp(s_uart_command, "DATA ON") == 0) {
        s_stream_enabled = true;
        uart_write("CMD,ACK=DATA_ON\r\n");
    } else if (strcmp(s_uart_command, "DATA OFF") == 0) {
        s_stream_enabled = false;
        uart_write("CMD,ACK=DATA_OFF\r\n");
    } else if (strcmp(s_uart_command, "PING") == 0) {
        uart_write("CMD,PONG\r\n");
    } else if (strcmp(s_uart_command, "HELP") == 0) {
        uart_write("CMD,HELP=RUN|STOP|STATUS|DATA ON|DATA OFF|PING\r\n");
    } else {
        uart_write("CMD,ERR=UNKNOWN,HELP=RUN|STOP|STATUS|DATA ON|DATA OFF\r\n");
    }
}

static void process_uart_rx(void)
{
    uint8_t value;
    bool received = false;

    while (ring_buffer_pop(&s_uart_rx, &value)) {
        received = true;
        if ((value == '\r') || (value == '\n')) {
            execute_command();
            s_uart_command_length = 0U;
            s_uart_command_idle_ticks = 0U;
        } else if ((value >= 0x20U) && (value <= 0x7EU)) {
            if ((value >= 'a') && (value <= 'z')) {
                value = (uint8_t)(value - 'a' + 'A');
            }
            if (s_uart_command_length < (UART_COMMAND_SIZE - 1U)) {
                s_uart_command[s_uart_command_length++] = (char)value;
            } else {
                s_uart_command_length = 0U;
                s_uart_command_idle_ticks = 0U;
                uart_write("CMD,ERR=TOO_LONG\r\n");
            }
        }
    }

    if (s_uart_command_length == 0U) {
        s_uart_command_idle_ticks = 0U;
    } else if (received) {
        s_uart_command_idle_ticks = 0U;
    } else {
        if (s_uart_command_idle_ticks < UART_COMMAND_IDLE_TICKS) {
            s_uart_command_idle_ticks++;
        }
        if (s_uart_command_idle_ticks >= UART_COMMAND_IDLE_TICKS) {
            execute_command();
            s_uart_command_length = 0U;
            s_uart_command_idle_ticks = 0U;
        }
    }
}

static const char *mode_name(line_mode_t mode)
{
    switch (mode) {
    case LINE_MODE_TRACK:        return "TRACK";
    case LINE_MODE_SEARCH:       return "SEARCH";
    case LINE_MODE_APPROACH_LEFT: return "GO_LEFT";
    case LINE_MODE_APPROACH_RIGHT:return "GO_RIGHT";
    case LINE_MODE_CORNER_LEFT:  return "LEFT90";
    case LINE_MODE_CORNER_RIGHT: return "RIGHT90";
    case LINE_MODE_SETTLE_LEFT:  return "HOLD_LEFT";
    case LINE_MODE_SETTLE_RIGHT: return "HOLD_RIGHT";
    case LINE_MODE_LOST_STOP:    return "LOST_STOP";
    default:                     return "STOP";
    }
}

static void telemetry_write(void)
{
    line_follower_status_t status;
    char line[384];
    int length;

    control_loop_get_status(&status);
    length = snprintf(line, sizeof(line),
        "GANV,RUN=%u,SAFE=%u,MODE=%s,HI=%02X,BLACK=%02X,N=%u,"
        "POS=%ld,ERR=%ld,DE=%ld,V=%ld,W=%ld,LT=%ld,RT=%ld,"
        "LM=%ld,RM=%ld,LP=%ld,RP=%ld,IMU=%u,IBR=%u,YAW=%ld,"
        "YR=%ld,YH=%ld,YC=%ld,CY=%ld,LOST=%u,DF=%u%u,IE=%lu,RXO=%lu\r\n",
        status.running ? 1U : 0U,
        status.safety_stop ? 1U : 0U,
        mode_name(status.line_mode),
        (unsigned int)status.sensor_high_mask,
        (unsigned int)status.sensor_black_mask,
        (unsigned int)status.sensor_active_count,
        (long)status.line_position,
        (long)status.line_error,
        (long)status.line_derivative,
        (long)status.command_linear_mm_s,
        (long)status.command_angular_mrad_s,
        (long)status.left_target_q8,
        (long)status.right_target_q8,
        (long)status.left_measured_q8,
        (long)status.right_measured_q8,
        (long)status.left_pwm,
        (long)status.right_pwm,
        status.imu_used ? 1U : 0U,
        status.imu_bias_ready ? 1U : 0U,
        (long)status.yaw_mrad,
        (long)status.measured_yaw_rate_mrad_s,
        (long)status.heading_error_mrad,
        (long)status.yaw_correction_mm_s,
        (long)status.corner_yaw_mrad,
        (unsigned int)status.line_lost_ticks,
        status.left_direction_fault ? 1U : 0U,
        status.right_direction_fault ? 1U : 0U,
        (unsigned long)status.imu_read_errors,
        (unsigned long)ring_buffer_overflow_count(&s_uart_rx));
    if (length < 0) {
        return;
    }
    if (length > (int)(sizeof(line) - 1U)) {
        line[sizeof(line) - 3U] = '\r';
        line[sizeof(line) - 2U] = '\n';
        line[sizeof(line) - 1U] = '\0';
    }
    uart_write(line);
}

void app_init(void)
{
    ring_buffer_init(&s_uart_rx, s_uart_rx_storage,
                     (uint16_t)sizeof(s_uart_rx_storage));
    s_uart_command_length = 0U;
    s_uart_command_idle_ticks = 0U;
    s_stream_enabled = true;
    motor_driver_init();
    motion_controller_init();
    encoder_init();
    ganv_line_sensor_init();
    jy61p_init();
    control_loop_init();
    NVIC_ClearPendingIRQ(DEBUG_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(DEBUG_UART_INST_INT_IRQN);
    uart_write(
        "GANV_CORNER590_TURN2020_READY,PB21=BACKUP,"
        "CMD=RUN|STOP|STATUS|DATA ON|DATA OFF,"
        "BLACK=LOW,OPEN_DRAIN=REQUIRED\r\n");
}

void app_process(void)
{
    process_uart_rx();
    if (s_stream_enabled && (LINE_TELEMETRY_ENABLE != 0) &&
        control_loop_take_telemetry_due()) {
        telemetry_write();
    }
    __WFI();
}

void app_uart_rx_isr(void)
{
    if (DL_UART_Main_getPendingInterrupt(DEBUG_UART_INST) ==
        DL_UART_MAIN_IIDX_RX) {
        while (!DL_UART_Main_isRXFIFOEmpty(DEBUG_UART_INST)) {
            (void)ring_buffer_push_isr(
                &s_uart_rx,
                DL_UART_Main_receiveData(DEBUG_UART_INST));
        }
    }
}
