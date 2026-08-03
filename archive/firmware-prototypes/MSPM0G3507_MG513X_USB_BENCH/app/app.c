#include <app/app.h>

#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <common/math_utils.h>
#include <common/ring_buffer.h>
#include <config/robot_config.h>
#include <control/motion_controller.h>
#include <control/yaw_controller.h>
#include <drivers/encoder.h>
#include <drivers/jy61p.h>
#include <drivers/motor_driver.h>
#include <ti_msp_dl_config.h>

#define BENCH_RX_BUFFER_SIZE             128U
#define BENCH_LINE_SIZE                   64U
#define BENCH_OPEN_PWM                   400L
#define BENCH_OPEN_DURATION_MS           800L
#define BENCH_LINEAR_FORWARD_MM_S        260L
#define BENCH_LINEAR_REVERSE_MM_S       -220L
#define BENCH_TURN_RATE_MRAD_S           800L
#define BENCH_STRAIGHT_DURATION_MS      3000L
#define BENCH_TURN_DURATION_MS          1200L
#define BENCH_TELEMETRY_TICKS             40U
#define PI_SCALED_100000              314159L

typedef enum {
    BENCH_MODE_STOPPED = 0,
    BENCH_MODE_OPEN_LOOP,
    BENCH_MODE_CLOSED_LOOP
} bench_mode_t;

static uint8_t s_rx_storage[BENCH_RX_BUFFER_SIZE];
static ring_buffer_t s_rx;
static char s_line[BENCH_LINE_SIZE];
static uint8_t s_line_length;
static volatile bench_mode_t s_mode;
static volatile int32_t s_command_linear_mm_s;
static volatile int32_t s_command_angular_mrad_s;
static volatile int32_t s_left_target_q8;
static volatile int32_t s_right_target_q8;
static volatile int32_t s_left_measured_q8;
static volatile int32_t s_right_measured_q8;
static volatile int32_t s_left_delta;
static volatile int32_t s_right_delta;
static volatile int32_t s_left_pwm;
static volatile int32_t s_right_pwm;
static volatile int32_t s_yaw_correction_mm_s;
static volatile uint16_t s_remaining_ticks;
static volatile uint16_t s_telemetry_divider;
static volatile bool s_periodic_report_due;
static volatile bool s_done_report_due;
static char s_last_command[12] = "STOP";

static void uart_write(const char *text)
{
    while ((text != 0) && (*text != '\0')) {
        while (DL_UART_Main_isTXFIFOFull(CAR_LINK_UART_INST)) {
            __NOP();
        }
        DL_UART_Main_transmitData(CAR_LINK_UART_INST, (uint8_t)*text);
        text++;
    }
}

static const char *mode_name(bench_mode_t mode)
{
    if (mode == BENCH_MODE_OPEN_LOOP) {
        return "OL";
    }
    if (mode == BENCH_MODE_CLOSED_LOOP) {
        return "CL";
    }
    return "STOP";
}

static void copy_command(const char *command)
{
    size_t i;
    for (i = 0U; (i < (sizeof(s_last_command) - 1U)) &&
                 (command[i] != '\0'); ++i) {
        s_last_command[i] = command[i];
    }
    s_last_command[i] = '\0';
}

static void report_status(const char *prefix)
{
    char text[340];
    jy61p_sample_t imu;
    yaw_control_status_t yaw;
    bench_mode_t mode;
    int32_t command_linear;
    int32_t command_angular;
    int32_t left_target;
    int32_t right_target;
    int32_t left_measured;
    int32_t right_measured;
    int32_t left_pwm;
    int32_t right_pwm;
    int32_t yaw_correction;
    int32_t left_delta;
    int32_t right_delta;
    uint16_t remaining;
    bool imu_fresh;
    int length;

    (void)memset(&imu, 0, sizeof(imu));
    (void)memset(&yaw, 0, sizeof(yaw));
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    mode = s_mode;
    command_linear = s_command_linear_mm_s;
    command_angular = s_command_angular_mrad_s;
    left_target = s_left_target_q8;
    right_target = s_right_target_q8;
    left_measured = s_left_measured_q8;
    right_measured = s_right_measured_q8;
    left_pwm = s_left_pwm;
    right_pwm = s_right_pwm;
    yaw_correction = s_yaw_correction_mm_s;
    left_delta = s_left_delta;
    right_delta = s_right_delta;
    remaining = s_remaining_ticks;
    imu_fresh = jy61p_get_sample(&imu) && jy61p_is_fresh();
    yaw_controller_get_status(&yaw);
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);

    length = snprintf(text, sizeof(text),
        "BENCH6,%s,CMD=%s,MODE=%s,RUN=%u,V=%ld,W=%ld,"
        "LT=%ld,RT=%ld,LM=%ld,RM=%ld,LP=%ld,RP=%ld,"
        "LD=%ld,RD=%ld,LC=%ld,RC=%ld,IF=%u,IBR=%u,IS=%d,"
        "GY=%ld,YAW=%ld,YC=%ld,IB=%ld,IE=%lu,T=%u\r\n",
        prefix, s_last_command, mode_name(mode),
        (mode != BENCH_MODE_STOPPED) ? 1U : 0U,
        (long)command_linear, (long)command_angular,
        (long)left_target, (long)right_target,
        (long)left_measured, (long)right_measured,
        (long)left_pwm, (long)right_pwm,
        (long)left_delta, (long)right_delta,
        (long)encoder_get_left_total(),
        (long)encoder_get_right_total(),
        imu_fresh ? 1U : 0U,
        imu.bias_ready ? 1U : 0U,
        (int)yaw.gyro_sign,
        (long)imu.yaw_rate_mrad_s,
        (long)imu.yaw_mrad,
        (long)yaw_correction,
        (long)imu.gyro_bias_mrad_s,
        (unsigned long)imu.read_errors,
        (unsigned int)remaining);
    if (length > 0) {
        uart_write(text);
    }
}

static int32_t wheel_mm_s_to_q8(int32_t speed_mm_s)
{
    int64_t numerator = (int64_t)speed_mm_s *
        FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV * CONTROL_PERIOD_US *
        SPEED_Q_ONE;
    int64_t denominator = (int64_t)PI_SCALED_100000 *
        FOLLOWER_WHEEL_DIAMETER_MM * 10L;
    return clamp_i32((int32_t)(numerator / denominator),
                     -FOLLOWER_TARGET_MAX_Q8,
                     FOLLOWER_TARGET_MAX_Q8);
}

static void command_to_targets(int32_t linear_mm_s, int32_t angular_mrad_s,
                               int32_t yaw_correction_mm_s,
                               int32_t *left_q8, int32_t *right_q8)
{
    int32_t half_difference = (int32_t)(
        ((int64_t)angular_mrad_s * FOLLOWER_TRACK_WIDTH_MM) / 2000LL);
    int32_t left_mm_s =
        linear_mm_s - half_difference - yaw_correction_mm_s;
    int32_t right_mm_s =
        linear_mm_s + half_difference + yaw_correction_mm_s;
    *left_q8 = wheel_mm_s_to_q8(left_mm_s);
    *right_q8 = wheel_mm_s_to_q8(right_mm_s);
}

static uint16_t duration_to_ticks(int32_t duration_ms)
{
    return (uint16_t)(duration_ms * 1000L / CONTROL_PERIOD_US);
}

static void stop_motion(void)
{
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    if (s_mode == BENCH_MODE_CLOSED_LOOP) {
        motion_controller_stop();
    } else {
        motor_driver_emergency_stop();
    }
    s_mode = BENCH_MODE_STOPPED;
    s_command_linear_mm_s = 0;
    s_command_angular_mrad_s = 0;
    s_left_target_q8 = 0;
    s_right_target_q8 = 0;
    s_left_pwm = 0;
    s_right_pwm = 0;
    s_yaw_correction_mm_s = 0;
    s_remaining_ticks = 0U;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
}

static void start_open_loop(const char *command, int32_t left_pwm,
                            int32_t right_pwm)
{
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    motion_controller_stop();
    encoder_reset();
    copy_command(command);
    s_mode = BENCH_MODE_OPEN_LOOP;
    s_command_linear_mm_s = 0;
    s_command_angular_mrad_s = 0;
    s_left_target_q8 = 0;
    s_right_target_q8 = 0;
    s_left_measured_q8 = 0;
    s_right_measured_q8 = 0;
    s_left_delta = 0;
    s_right_delta = 0;
    s_left_pwm = left_pwm;
    s_right_pwm = right_pwm;
    s_yaw_correction_mm_s = 0;
    s_remaining_ticks = duration_to_ticks(BENCH_OPEN_DURATION_MS);
    s_done_report_due = false;
    motor_driver_enable(true);
    motor_driver_set_pwm(left_pwm, right_pwm);
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    report_status("START");
}

static bool start_closed_loop(const char *command, int32_t linear_mm_s,
                              int32_t angular_mrad_s, int32_t duration_ms)
{
    jy61p_sample_t imu;
    bool imu_ready = jy61p_get_sample(&imu) && jy61p_is_fresh() &&
                     imu.bias_ready;

    if (!imu_ready) {
        uart_write("BENCH6,WAIT_IMU_RATE\r\n");
        return false;
    }

    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    encoder_reset();
    copy_command(command);
    s_mode = BENCH_MODE_CLOSED_LOOP;
    s_command_linear_mm_s = linear_mm_s;
    s_command_angular_mrad_s = angular_mrad_s;
    s_left_target_q8 = 0;
    s_right_target_q8 = 0;
    s_left_measured_q8 = 0;
    s_right_measured_q8 = 0;
    s_left_delta = 0;
    s_right_delta = 0;
    s_left_pwm = 0;
    s_right_pwm = 0;
    s_yaw_correction_mm_s = 0;
    s_remaining_ticks = duration_to_ticks(duration_ms);
    s_done_report_due = false;
    yaw_controller_reset(imu.yaw_mrad, imu.angle_valid);
    motion_controller_start();
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    report_status("START");
    return true;
}

static void normalize_line(char *line)
{
    while (*line != '\0') {
        *line = (char)toupper((unsigned char)*line);
        line++;
    }
}

static bool dispatch_motion(const char *command)
{
    if ((strcmp(command, "FWD") == 0) ||
        (strcmp(command, "F") == 0)) {
        return start_closed_loop("FWD", BENCH_LINEAR_FORWARD_MM_S, 0,
                                 BENCH_STRAIGHT_DURATION_MS);
    }
    if ((strcmp(command, "BACK") == 0) ||
        (strcmp(command, "B") == 0)) {
        return start_closed_loop("BACK", BENCH_LINEAR_REVERSE_MM_S, 0,
                                 BENCH_STRAIGHT_DURATION_MS);
    }
    if (strcmp(command, "LEFT") == 0) {
        return start_closed_loop("LEFT", 0, BENCH_TURN_RATE_MRAD_S,
                                 BENCH_TURN_DURATION_MS);
    }
    if (strcmp(command, "RIGHT") == 0) {
        return start_closed_loop("RIGHT", 0, -BENCH_TURN_RATE_MRAD_S,
                                 BENCH_TURN_DURATION_MS);
    }
    if ((strcmp(command, "L+") == 0) ||
        (strcmp(command, "LF") == 0)) {
        start_open_loop("L+", BENCH_OPEN_PWM, 0);
        return true;
    }
    if ((strcmp(command, "L-") == 0) ||
        (strcmp(command, "LB") == 0)) {
        start_open_loop("L-", -BENCH_OPEN_PWM, 0);
        return true;
    }
    if ((strcmp(command, "R+") == 0) ||
        (strcmp(command, "RF") == 0)) {
        start_open_loop("R+", 0, BENCH_OPEN_PWM);
        return true;
    }
    if ((strcmp(command, "R-") == 0) ||
        (strcmp(command, "RB") == 0)) {
        start_open_loop("R-", 0, -BENCH_OPEN_PWM);
        return true;
    }
    return false;
}

static void process_command(char *line)
{
    normalize_line(line);
    if ((strcmp(line, "STOP") == 0) ||
        (strcmp(line, "S") == 0)) {
        stop_motion();
        copy_command("STOP");
        report_status("OK");
        return;
    }
    if ((strcmp(line, "PING") == 0) ||
        (strcmp(line, "STATUS") == 0) ||
        (strcmp(line, "IMU") == 0)) {
        report_status("OK");
        return;
    }
    if (!dispatch_motion(line)) {
        uart_write("BENCH6,ERR,CMD\r\n");
    }
}

static void consume_byte(uint8_t value)
{
    if ((value == '\r') || (value == '\n')) {
        if (s_line_length != 0U) {
            s_line[s_line_length] = '\0';
            process_command(s_line);
            s_line_length = 0U;
        }
        return;
    }
    if ((value >= 0x20U) && (value <= 0x7EU)) {
        if (s_line_length < (BENCH_LINE_SIZE - 1U)) {
            s_line[s_line_length++] = (char)value;
        } else {
            s_line_length = 0U;
        }
    }
}

void app_init(void)
{
    ring_buffer_init(&s_rx, s_rx_storage, BENCH_RX_BUFFER_SIZE);
    s_line_length = 0U;
    s_mode = BENCH_MODE_STOPPED;
    s_command_linear_mm_s = 0;
    s_command_angular_mrad_s = 0;
    s_left_target_q8 = 0;
    s_right_target_q8 = 0;
    s_left_measured_q8 = 0;
    s_right_measured_q8 = 0;
    s_left_delta = 0;
    s_right_delta = 0;
    s_left_pwm = 0;
    s_right_pwm = 0;
    s_yaw_correction_mm_s = 0;
    s_remaining_ticks = 0U;
    s_telemetry_divider = 0U;
    s_periodic_report_due = false;
    s_done_report_due = false;
    motor_driver_init();
    motion_controller_init();
    encoder_init();
    jy61p_init();
    yaw_controller_init();
    NVIC_SetPriority(CAR_LINK_UART_INST_INT_IRQN, 1U);
    NVIC_ClearPendingIRQ(CAR_LINK_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(CAR_LINK_UART_INST_INT_IRQN);
    NVIC_SetPriority(CONTROL_TIMER_INST_INT_IRQN, 2U);
    NVIC_ClearPendingIRQ(CONTROL_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    uart_write("BENCH_V6_READY,SIGNED_YAW_FIX\r\n");
}

void app_uart_rx_isr(void)
{
    if (DL_UART_Main_getPendingInterrupt(CAR_LINK_UART_INST) ==
        DL_UART_MAIN_IIDX_RX) {
        while (!DL_UART_Main_isRXFIFOEmpty(CAR_LINK_UART_INST)) {
            (void)ring_buffer_push_isr(
                &s_rx, (uint8_t)DL_UART_Main_receiveData(CAR_LINK_UART_INST));
        }
    }
}

void app_control_isr(void)
{
    encoder_delta_t delta = encoder_get_and_reset_delta();
    jy61p_sample_t imu;
    bool have_imu;
    int32_t left_target;
    int32_t right_target;

    s_left_delta = delta.left_delta;
    s_right_delta = delta.right_delta;
    s_left_measured_q8 +=
        ((delta.left_delta * SPEED_Q_ONE) - s_left_measured_q8) /
        (int32_t)ENCODER_FILTER_WINDOW_TICKS;
    s_right_measured_q8 +=
        ((delta.right_delta * SPEED_Q_ONE) - s_right_measured_q8) /
        (int32_t)ENCODER_FILTER_WINDOW_TICKS;

    jy61p_process();
    jy61p_control_tick();
    have_imu = jy61p_get_sample(&imu) && jy61p_is_fresh() &&
               imu.bias_ready;

    if ((s_mode == BENCH_MODE_CLOSED_LOOP) &&
        (s_remaining_ticks != 0U)) {
        s_yaw_correction_mm_s = yaw_controller_update(
            s_command_angular_mrad_s,
            have_imu ? imu.yaw_rate_mrad_s : 0,
            have_imu ? imu.yaw_mrad : 0,
            have_imu && imu.angle_valid,
            have_imu);
        command_to_targets(s_command_linear_mm_s,
                           s_command_angular_mrad_s,
                           s_yaw_correction_mm_s,
                           &left_target, &right_target);
        s_left_target_q8 = left_target;
        s_right_target_q8 = right_target;
        motion_controller_update(s_left_target_q8, s_right_target_q8,
                                 s_left_measured_q8,
                                 s_right_measured_q8);
        s_left_pwm = motor_driver_get_left_pwm();
        s_right_pwm = motor_driver_get_right_pwm();
    } else if ((s_mode == BENCH_MODE_OPEN_LOOP) &&
               (s_remaining_ticks != 0U)) {
        motor_driver_set_pwm(s_left_pwm, s_right_pwm);
    }

    if (s_remaining_ticks != 0U) {
        s_remaining_ticks--;
        if (s_remaining_ticks == 0U) {
            if (s_mode == BENCH_MODE_CLOSED_LOOP) {
                motion_controller_stop();
            } else {
                motor_driver_emergency_stop();
            }
            s_mode = BENCH_MODE_STOPPED;
            s_left_pwm = 0;
            s_right_pwm = 0;
            s_left_target_q8 = 0;
            s_right_target_q8 = 0;
            s_done_report_due = true;
        }
    }

    s_telemetry_divider++;
    if (s_telemetry_divider >= BENCH_TELEMETRY_TICKS) {
        s_telemetry_divider = 0U;
        s_periodic_report_due = true;
    }
}

void app_process(void)
{
    uint8_t value;
    bool periodic_due;
    bool done_due;

    while (ring_buffer_pop(&s_rx, &value)) {
        consume_byte(value);
    }

    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    periodic_due = s_periodic_report_due;
    done_due = s_done_report_due;
    s_periodic_report_due = false;
    s_done_report_due = false;
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);

    if (done_due) {
        report_status("DONE");
    } else if (periodic_due && (s_mode != BENCH_MODE_STOPPED)) {
        report_status("RUN");
    }
    __WFI();
}
