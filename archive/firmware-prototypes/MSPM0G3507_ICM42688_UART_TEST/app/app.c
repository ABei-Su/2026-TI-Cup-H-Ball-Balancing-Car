#include "app/app.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "config/test_config.h"
#include "drivers/icm42688.h"
#include "platform/delay.h"
#include "platform/uart_console.h"
#include "ti_msp_dl_config.h"

static bool s_initialized;
static bool s_stream_enabled;
static uint32_t s_success_count;
static uint32_t s_failure_count;
static uint32_t s_consecutive_failures;
static uint32_t s_last_sample_ms;
static uint32_t s_last_error_report_ms;
static uint32_t s_last_recovery_ms;
static icm42688_sample_t s_last_sample;

static void write_timestamp(uint32_t now_ms, const char *level)
{
    uart_console_write("[");
    uart_console_write_u32(now_ms);
    uart_console_write(" ms][");
    uart_console_write(level);
    uart_console_write("][ICM42688] ");
}

static void write_detection(void)
{
    write_timestamp(delay_now_ms(), "INFO ");
    uart_console_write("detected | who_am_i=0x");
    uart_console_write_hex8(icm42688_who_am_i());
    uart_console_write(" address=0x");
    uart_console_write_hex8(icm42688_address());
    uart_console_write("\r\n");
    write_timestamp(delay_now_ms(), "INFO ");
    uart_console_write("initialized | accel_range=+/-4g gyro_range=+/-500dps odr=200Hz ui_lpf=40Hz\r\n");
}

static void write_not_found(uint32_t now_ms)
{
    write_timestamp(now_ms, "ERROR");
    uart_console_write("device not found | who_am_i=0x");
    uart_console_write_hex8(icm42688_who_am_i());
    uart_console_write(" expected=0x");
    uart_console_write_hex8(ICM42688_WHO_AM_I_EXPECTED);
    uart_console_write(" error=");
    uart_console_write_u32((uint32_t)icm42688_last_error());
    uart_console_write("\r\n");
}

static void write_sample(const icm42688_sample_t *sample)
{
    write_timestamp(sample->timestamp_ms, "DATA ");
    uart_console_write("accel_raw=(");
    uart_console_write_i32(sample->accel_x_raw);
    uart_console_write(",");
    uart_console_write_i32(sample->accel_y_raw);
    uart_console_write(",");
    uart_console_write_i32(sample->accel_z_raw);
    uart_console_write(") gyro_raw=(");
    uart_console_write_i32(sample->gyro_x_raw);
    uart_console_write(",");
    uart_console_write_i32(sample->gyro_y_raw);
    uart_console_write(",");
    uart_console_write_i32(sample->gyro_z_raw);
    uart_console_write(") temp_raw=");
    uart_console_write_i32(sample->temperature_raw);
    uart_console_write(" accel_mg=(");
    uart_console_write_i32(sample->accel_x_mg);
    uart_console_write(",");
    uart_console_write_i32(sample->accel_y_mg);
    uart_console_write(",");
    uart_console_write_i32(sample->accel_z_mg);
    uart_console_write(") gyro_mdps=(");
    uart_console_write_i32(sample->gyro_x_mdps);
    uart_console_write(",");
    uart_console_write_i32(sample->gyro_y_mdps);
    uart_console_write(",");
    uart_console_write_i32(sample->gyro_z_mdps);
    uart_console_write(") temp_c_x100=");
    uart_console_write_i32(sample->temperature_c_x100);
    uart_console_write(" ok=");
    uart_console_write_u32(s_success_count);
    uart_console_write(" fail=");
    uart_console_write_u32(s_failure_count);
    uart_console_write(" consecutive=");
    uart_console_write_u32(s_consecutive_failures);
    uart_console_write(" period_ms=");
    uart_console_write_u32(TEST_SAMPLE_PERIOD_MS);
    uart_console_write(" state=READY\r\n");
}

static bool sample_once(bool output)
{
    uint32_t now_ms = delay_now_ms();

    if (s_initialized && icm42688_read_sample(&s_last_sample, now_ms)) {
        s_success_count++;
        s_consecutive_failures = 0U;
        if (output) {
            write_sample(&s_last_sample);
        }
        return true;
    }

    s_last_sample.valid = false;
    s_failure_count++;
    s_consecutive_failures++;
    if ((now_ms - s_last_error_report_ms) >= TEST_ERROR_REPORT_PERIOD_MS) {
        write_timestamp(now_ms, "WARN ");
        uart_console_write("sample read failed | fail=");
        uart_console_write_u32(s_failure_count);
        uart_console_write(" consecutive=");
        uart_console_write_u32(s_consecutive_failures);
        uart_console_write(" error=");
        uart_console_write_u32((uint32_t)icm42688_last_error());
        uart_console_write("\r\n");
        s_last_error_report_ms = now_ms;
    }
    if (s_consecutive_failures >= TEST_MAX_CONSECUTIVE_FAILURES) {
        s_initialized = false;
    }
    return false;
}

static void write_status(void)
{
    uart_console_write("STATUS,initialized=");
    uart_console_write_u32(s_initialized ? 1U : 0U);
    uart_console_write(",who_am_i=0x");
    uart_console_write_hex8(icm42688_who_am_i());
    uart_console_write(",address=0x");
    uart_console_write_hex8(icm42688_address());
    uart_console_write(",ok=");
    uart_console_write_u32(s_success_count);
    uart_console_write(",fail=");
    uart_console_write_u32(s_failure_count);
    uart_console_write(",consecutive=");
    uart_console_write_u32(s_consecutive_failures);
    uart_console_write(",stream=");
    uart_console_write_u32(s_stream_enabled ? 1U : 0U);
    uart_console_write(",period_ms=");
    uart_console_write_u32(TEST_SAMPLE_PERIOD_MS);
    uart_console_write(",rx_overflows=");
    uart_console_write_u32(uart_console_overflow_count());
    uart_console_write("\r\n");
}

static void command_who(void)
{
    uint8_t address = 0U;
    uint8_t who_am_i = 0xFFU;
    bool responded = icm42688_read_who_am_i(&address, &who_am_i);

    uart_console_write("WHO,ok=");
    uart_console_write_u32(responded ? 1U : 0U);
    uart_console_write(",address=0x");
    uart_console_write_hex8(address);
    uart_console_write(",who_am_i=0x");
    uart_console_write_hex8(who_am_i);
    uart_console_write(",expected=0x");
    uart_console_write_hex8(ICM42688_WHO_AM_I_EXPECTED);
    uart_console_write("\r\n");
}

static void command_calibrate(void)
{
    int32_t bias_x = 0;
    int32_t bias_y = 0;
    int32_t bias_z = 0;

    if (!s_initialized) {
        uart_console_write("CMD,ERR=CALIBRATE_NOT_READY\r\n");
        return;
    }
    uart_console_write("CMD,CALIBRATE=KEEP_STILL,WAIT_MS=2000\r\n");
    if (icm42688_calibrate_gyro(ICM42688_CALIBRATION_SAMPLES,
                                &bias_x, &bias_y, &bias_z)) {
        uart_console_write("CMD,CALIBRATE=OK,bias_raw=(");
        uart_console_write_i32(bias_x);
        uart_console_write(",");
        uart_console_write_i32(bias_y);
        uart_console_write(",");
        uart_console_write_i32(bias_z);
        uart_console_write(")\r\n");
    } else {
        uart_console_write("CMD,ERR=CALIBRATE_FAILED,error=");
        uart_console_write_u32((uint32_t)icm42688_last_error());
        uart_console_write("\r\n");
    }
}

static void execute_command(char *command)
{
    size_t length = strlen(command);

    while ((length > 0U) && (command[length - 1U] == ' ')) {
        length--;
        command[length] = '\0';
    }
    if (strcmp(command, "PING") == 0) {
        uart_console_write("CMD,PONG\r\n");
    } else if (strcmp(command, "WHO") == 0) {
        command_who();
    } else if (strcmp(command, "READ") == 0) {
        if (!sample_once(true)) {
            uart_console_write("CMD,ERR=READ_FAILED\r\n");
        }
    } else if (strcmp(command, "STREAM ON") == 0) {
        s_stream_enabled = true;
        uart_console_write("CMD,STREAM=ON,RATE=20HZ\r\n");
    } else if (strcmp(command, "STREAM OFF") == 0) {
        s_stream_enabled = false;
        uart_console_write("CMD,STREAM=OFF\r\n");
    } else if (strcmp(command, "STATUS") == 0) {
        write_status();
    } else if (strcmp(command, "CALIBRATE") == 0) {
        command_calibrate();
    } else if (strcmp(command, "HELP") == 0) {
        uart_console_write("CMD,HELP=PING|WHO|READ|STREAM ON|STREAM OFF|STATUS|CALIBRATE|HELP\r\n");
    } else {
        uart_console_write("CMD,ERR=UNKNOWN,TYPE=HELP\r\n");
    }
}

static void process_commands(void)
{
    char command[TEST_UART_COMMAND_SIZE];

    while (uart_console_read_line(command, (uint16_t)sizeof(command))) {
        execute_command(command);
    }
}

static void attempt_recovery(uint32_t now_ms)
{
    if (s_initialized ||
        ((now_ms - s_last_recovery_ms) < TEST_RECOVERY_PERIOD_MS)) {
        return;
    }
    s_last_recovery_ms = now_ms;
    if (icm42688_init()) {
        s_initialized = true;
        s_consecutive_failures = 0U;
        write_detection();
    } else if ((now_ms - s_last_error_report_ms) >=
               TEST_ERROR_REPORT_PERIOD_MS) {
        write_not_found(now_ms);
        s_last_error_report_ms = now_ms;
    }
}

void app_init(void)
{
    uint32_t now_ms;

    NVIC_ClearPendingIRQ(TICK_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(TICK_TIMER_INST_INT_IRQN);
    uart_console_init();
    uart_console_write("============================================================\r\n");
    uart_console_write("MSPM0G3507 + ICM42688 UART TEST\r\n");
    uart_console_write("Interface : SOFTWARE_I2C\r\n");
    uart_console_write("UART      : 115200 8N1\r\n");
    uart_console_write("Sample    : 20 Hz\r\n");
    uart_console_write("============================================================\r\n");

    s_stream_enabled = true;
    s_success_count = 0U;
    s_failure_count = 0U;
    s_consecutive_failures = 0U;
    s_initialized = icm42688_init();
    now_ms = delay_now_ms();
    s_last_sample_ms = now_ms;
    s_last_recovery_ms = now_ms;
    s_last_error_report_ms = now_ms - TEST_ERROR_REPORT_PERIOD_MS;
    if (s_initialized) {
        write_detection();
    } else {
        write_not_found(now_ms);
        s_last_error_report_ms = now_ms;
    }
}

void app_process(void)
{
    uint32_t now_ms = delay_now_ms();

    process_commands();
    attempt_recovery(now_ms);
    if (s_initialized &&
        ((now_ms - s_last_sample_ms) >= TEST_SAMPLE_PERIOD_MS)) {
        if ((now_ms - s_last_sample_ms) >= (2U * TEST_SAMPLE_PERIOD_MS)) {
            s_last_sample_ms = now_ms;
        } else {
            s_last_sample_ms += TEST_SAMPLE_PERIOD_MS;
        }
        (void)sample_once(s_stream_enabled);
    }
}
