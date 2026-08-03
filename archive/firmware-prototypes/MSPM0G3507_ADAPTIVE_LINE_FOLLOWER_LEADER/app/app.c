#include "app/app.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <leader_integration/car_link_tx.h>

#include "config/robot_config.h"
#include "config/robot_types.h"
#include "drivers/encoder.h"
#include "drivers/motor_driver.h"
#include "drivers/icm42688.h"
#include "drivers/line_sensor.h"
#include "drivers/oled_ssd1306.h"
#include "drivers/uart_console.h"
#include "system/control_loop.h"
#include "system/fault_manager.h"
#include "ti_msp_dl_config.h"

static const char *mode_name(robot_mode_t mode)
{
    switch (mode) {
        case ROBOT_MODE_SENSOR_TEST: return "sensor";
        case ROBOT_MODE_MOTOR_OPEN_LOOP: return "motor";
        case ROBOT_MODE_SPEED_CLOSED_LOOP: return "speed";
        case ROBOT_MODE_LINE_FOLLOW: return "line";
        default: return "invalid";
    }
}

static const char *fault_name(robot_fault_t fault)
{
    switch (fault) {
        case ROBOT_FAULT_NONE: return "none";
        case ROBOT_FAULT_LINE_LOST_TIMEOUT: return "line_lost_timeout";
        case ROBOT_FAULT_HARD_TURN_TIMEOUT: return "hard_turn_timeout";
        case ROBOT_FAULT_ENCODER_LEFT_NO_RESPONSE: return "left_encoder_no_response";
        case ROBOT_FAULT_ENCODER_RIGHT_NO_RESPONSE: return "right_encoder_no_response";
        case ROBOT_FAULT_CONTROL_OVERRUN: return "control_overrun";
        default: return "unknown";
    }
}

static const char *imu_error_name(icm42688_error_t error)
{
    switch (error) {
        case ICM42688_ERROR_NONE: return "none";
        case ICM42688_ERROR_DISABLED: return "driver_disabled";
        case ICM42688_ERROR_NO_RESPONSE: return "no_response_0x68_0x69";
        case ICM42688_ERROR_BAD_ID: return "unexpected_WHO_AM_I";
        case ICM42688_ERROR_CONFIGURATION: return "register_configuration_failed";
        case ICM42688_ERROR_DATA_READ: return "sensor_data_read_failed";
        default: return "unknown";
    }
}

static void write_snapshot(bool sensor_only)
{
    control_debug_snapshot_t snapshot;
    char text[390];
    int length;
    (void)control_loop_get_snapshot(&snapshot);

    if (sensor_only) {
        char bits[9];
        uint8_t i;
        for (i = 0U; i < 8U; i++) {
            bits[i] = ((snapshot.raw_sensor_mask & (uint8_t)(1U << i)) != 0U) ? '1' : '0';
        }
        bits[8] = '\0';
        length = snprintf(text, sizeof(text),
            "RAW=0x%02X LOGICAL_FILTERED=0x%02X S1..S8=%s COUNT=%u ERROR=%ld\r\n",
            snapshot.raw_sensor_mask, snapshot.filtered_sensor_mask, bits,
            snapshot.active_count, (long)snapshot.line_error);
    } else {
        length = snprintf(text, sizeof(text),
            "MODE=%s RUN=%u FAULT=%s RAW=0x%02X FILT=0x%02X N=%u ERR=%ld ERATE=%ld "
            "STATE=%u CORR=%ld GYRO=%u/%u GZ=%ld GC=%ld TA=%ld GDIV=%ld LAP=%u/%u CORN=%u TC=%lu LS=%u "
            "RUNMS=%lu LASTMS=%lu "
            "TGT=%ld,%ld SPD=%ld,%ld PWM=%ld,%ld TOTAL=%ld,%ld\r\n",
            mode_name(snapshot.mode), snapshot.running, fault_name(snapshot.fault),
            snapshot.raw_sensor_mask, snapshot.filtered_sensor_mask,
            snapshot.active_count, (long)snapshot.line_error,
            (long)snapshot.line_rate,
            (unsigned)snapshot.line_state, (long)snapshot.line_correction,
            snapshot.gyro_enabled, snapshot.gyro_fresh,
            (long)snapshot.gyro_z_mdps, (long)snapshot.gyro_correction,
            (long)snapshot.turn_angle_mdeg,
            (long)snapshot.gyro_divisor, snapshot.completed_laps,
            snapshot.target_laps, snapshot.corner_count,
            (unsigned long)snapshot.total_corner_count,
            snapshot.line_speed_level,
            (unsigned long)snapshot.run_time_ms,
            (unsigned long)snapshot.last_lap_ms,
            (long)snapshot.left_target,
            (long)snapshot.right_target, (long)snapshot.left_speed,
            (long)snapshot.right_speed, (long)snapshot.left_pwm,
            (long)snapshot.right_pwm, (long)snapshot.left_total,
            (long)snapshot.right_total);
    }
    if (length > 0) {
        size_t output_length = ((size_t)length < sizeof(text)) ? (size_t)length : (sizeof(text) - 1U);
        uart_console_write_n(text, output_length);
    }
}

static void write_i2c_scan(void)
{
    uint8_t address = 0U;
    uint8_t who_am_i = 0U;
    char text[120];
    int length;
    if (!icm42688_is_ready() && !icm42688_init()) {
        (void)icm42688_probe(&address, &who_am_i);
        length = snprintf(text, sizeof(text),
            "ICM42688 init failed: %s; ACK_ADDR=0x%02X WHO_AM_I=0x%02X\r\n",
            imu_error_name(icm42688_get_last_error()), address, who_am_i);
        if (length > 0) {
            uart_console_write_n(text, (size_t)length);
        }
    } else {
        (void)icm42688_probe(&address, &who_am_i);
        length = snprintf(text, sizeof(text),
            "I2C device 0x%02X WHO_AM_I=0x%02X ICM42688 OK on PA0/PA1\r\n",
            address, who_am_i);
        if (length > 0) {
            uart_console_write_n(text, (size_t)length);
        }
    }
    if (oled_ssd1306_is_ready()) {
        length = snprintf(text, sizeof(text),
            "I2C device 0x%02X OLED SSD1306 OK on PA8/PA9\r\n",
            oled_ssd1306_get_address());
        if (length > 0) {
            uart_console_write_n(text, (size_t)length);
        }
    } else {
        uart_console_write(
            "OLED no response at 0x3C/0x3D on PA8/PA9; reset after checking wiring\r\n");
    }
}

static void write_imu(void)
{
    icm42688_sample_t sample;
    char text[260];
    int length;
    if (!icm42688_is_ready() && !icm42688_init()) {
        uart_console_write("ERR ICM42688 not found at 0x68/0x69\r\n");
        return;
    }
    if (!icm42688_service() || !icm42688_get_sample(&sample)) {
        uart_console_write("ERR ICM42688 data read failed\r\n");
        return;
    }
    control_loop_set_gyro_sample(sample.gyro_z_mdps, sample.calibrated);
    length = snprintf(text, sizeof(text),
        "ICM42688 ADDR=0x%02X WHO=0x%02X CAL=%u "
        "AX=%ld AY=%ld AZ=%ld mg GX=%ld GY=%ld GZ=%ld mdps "
        "TEMP=%ld mC SEQ=%lu\r\n",
        sample.i2c_address, sample.who_am_i,
        sample.calibrated ? 1U : 0U,
        (long)sample.accel_x_mg, (long)sample.accel_y_mg,
        (long)sample.accel_z_mg, (long)sample.gyro_x_mdps,
        (long)sample.gyro_y_mdps, (long)sample.gyro_z_mdps,
        (long)sample.temperature_mc, (unsigned long)sample.sequence);
    if (length > 0) {
        uart_console_write_n(text, (size_t)length);
    }
}

static void write_gray_array(const char *name, const uint16_t values[8])
{
    char text[160];
    int length = snprintf(text, sizeof(text),
        "%s=%u,%u,%u,%u,%u,%u,%u,%u\r\n", name,
        values[0], values[1], values[2], values[3],
        values[4], values[5], values[6], values[7]);
    if (length > 0) {
        uart_console_write_n(text, (size_t)length);
    }
}

static void write_gray_diagnostics(void)
{
    line_sensor_diagnostics_t diagnostics;
    char text[150];
    int length;

    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    (void)line_sensor_read_raw_mask();
    line_sensor_get_diagnostics(&diagnostics);
    NVIC_ClearPendingIRQ(CONTROL_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);

    length = snprintf(text, sizeof(text),
        "GRAY ADC=%s USER_CAL_WHITE=%u USER_CAL_BLACK=%u "
        "CENTROID=%ld DARKSUM=%lu\r\n",
        diagnostics.adc_ok ? "OK" : "TIMEOUT",
        diagnostics.white_captured ? 1U : 0U,
        diagnostics.black_captured ? 1U : 0U,
        (long)diagnostics.centroid_error,
        (unsigned long)diagnostics.darkness_sum);
    if (length > 0) {
        uart_console_write_n(text, (size_t)length);
    }
    write_gray_array("ANALOG_S1_S8", diagnostics.analog);
    write_gray_array("NORMAL_S1_S8", diagnostics.normalized);
    write_gray_array("WHITE_S1_S8", diagnostics.white);
    write_gray_array("BLACK_S1_S8", diagnostics.black);
    write_gray_array("THRESH_WHITE", diagnostics.gray_white);
    write_gray_array("THRESH_BLACK", diagnostics.gray_black);
}

static void capture_gray_calibration(bool white_surface)
{
    bool ok;
    control_loop_stop();
    NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
    ok = white_surface ? line_sensor_capture_white() :
                         line_sensor_capture_black();
    NVIC_ClearPendingIRQ(CONTROL_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);

    if (!ok) {
        uart_console_write(
            "ERR gray calibration failed: ADC timeout or black/white span too small\r\n");
        write_gray_diagnostics();
        return;
    }
    uart_console_write(white_surface ?
        "OK gray WHITE captured; motors remain stopped\r\n" :
        "OK gray BLACK captured; motors remain stopped\r\n");
    write_gray_diagnostics();
}

static bool calibrate_gyro(void)
{
    control_loop_stop();
    control_loop_set_gyro_enabled(false);
    control_loop_invalidate_gyro_sample();
    if (!icm42688_is_ready() && !icm42688_init()) {
        uart_console_write("ERR ICM42688 not found at 0x68/0x69\r\n");
        return false;
    }
    uart_console_write(
        "GYROCAL keep car completely still for about 2 seconds; ICM42688 is sampling...\r\n");
    if (!icm42688_calibrate_gyro(200U)) {
        uart_console_write("ERR ICM42688 gyro calibration failed\r\n");
        return false;
    }
    uart_console_write("OK ICM42688 gyro calibrated; motors remain stopped\r\n");
    write_imu();
    return true;
}

static void start_race_profile(uint8_t laps)
{
    icm42688_sample_t sample;
    char text[100];
    int length;

    control_loop_stop();
#if (TRACK_AUTO_LAP_FROM_CORNERS != 0)
    length = snprintf(text, sizeof(text),
        "RACE keep car still; calibrating gyro, then %u lap(s) at speed 4...\r\n",
        laps);
#else
    length = snprintf(text, sizeof(text),
        "RACE keep car still; adaptive continuous run at speed 4; use stop to finish...\r\n");
#endif
    if (length > 0) {
        uart_console_write_n(text, (size_t)length);
    }
    if (!calibrate_gyro() || !icm42688_service() ||
        !icm42688_get_sample(&sample) || !sample.calibrated) {
        control_loop_stop();
        uart_console_write("ERR race aborted: gyro calibration unavailable\r\n");
        return;
    }

    control_loop_set_gyro_sample(sample.gyro_z_mdps, true);
    control_loop_set_gyro_enabled(true);
    control_loop_set_mode(ROBOT_MODE_LINE_FOLLOW);
    (void)fault_manager_clear();
    if (!control_loop_set_target_laps(laps) ||
        !control_loop_set_line_speed_level(4U) ||
        !control_loop_start()) {
        control_loop_stop();
        uart_console_write("ERR race setup failed; motors stopped\r\n");
        return;
    }
#if (TRACK_AUTO_LAP_FROM_CORNERS != 0)
    length = snprintf(text, sizeof(text),
        "OK RACE running: gyro ON, speed 4, laps %u, telemetry 10 Hz\r\n",
        laps);
#else
    length = snprintf(text, sizeof(text),
        "OK RACE adaptive continuous: speed 4, use stop; corners are telemetry only\r\n");
#endif
    if (length > 0) {
        uart_console_write_n(text, (size_t)length);
    }
}

static bool parse_single(const char *arguments, int32_t *value)
{
    char *end;
    long parsed = strtol(arguments, &end, 10);
    if ((end == arguments) || (*end != '\0') ||
        (parsed < INT32_MIN) || (parsed > INT32_MAX)) {
        return false;
    }
    *value = (int32_t)parsed;
    return true;
}

static bool parse_pair(const char *arguments, int32_t *left, int32_t *right)
{
    char *end;
    long first = strtol(arguments, &end, 10);
    long second;
    if (end == arguments) {
        return false;
    }
    second = strtol(end, &end, 10);
    if ((*end != '\0') || (first < INT32_MIN) || (first > INT32_MAX) ||
        (second < INT32_MIN) || (second > INT32_MAX)) {
        return false;
    }
    *left = (int32_t)first;
    *right = (int32_t)second;
    return true;
}

static void set_mode_from_name(const char *name)
{
    if (strcmp(name, "sensor") == 0) {
        control_loop_set_mode(ROBOT_MODE_SENSOR_TEST);
    } else if (strcmp(name, "motor") == 0) {
        control_loop_set_mode(ROBOT_MODE_MOTOR_OPEN_LOOP);
    } else if (strcmp(name, "speed") == 0) {
        control_loop_set_mode(ROBOT_MODE_SPEED_CLOSED_LOOP);
    } else if (strcmp(name, "line") == 0) {
        control_loop_set_mode(ROBOT_MODE_LINE_FOLLOW);
    } else {
        uart_console_write("ERR mode must be sensor|motor|speed|line\r\n");
        return;
    }
    uart_console_write("OK mode changed; motors stopped\r\n");
}

static void process_command(const char *command)
{
    int32_t left;
    int32_t right;

    if (strcmp(command, "help") == 0) {
        uart_console_write(
            "status sensor grayraw run stop race (adaptive continuous)\r\n"
            "graycal white|black|reset; i2cscan imu gyrocal gyro on|off\r\n"
            "mode sensor|motor|speed|line; motor L R; speed L R\r\n"
            "clearfault; laps 1..5; linespeed 2..5; gyrogain 50..2000\r\n");
    } else if (strcmp(command, "status") == 0) {
        write_snapshot(false);
    } else if (strcmp(command, "sensor") == 0) {
        control_loop_set_mode(ROBOT_MODE_SENSOR_TEST);
        write_snapshot(true);
    } else if (strcmp(command, "grayraw") == 0) {
        control_loop_stop();
        write_gray_diagnostics();
    } else if (strcmp(command, "graycal white") == 0) {
        capture_gray_calibration(true);
    } else if (strcmp(command, "graycal black") == 0) {
        capture_gray_calibration(false);
    } else if (strcmp(command, "graycal reset") == 0) {
        control_loop_stop();
        NVIC_DisableIRQ(CONTROL_TIMER_INST_INT_IRQN);
        line_sensor_reset_calibration();
        NVIC_ClearPendingIRQ(CONTROL_TIMER_INST_INT_IRQN);
        NVIC_EnableIRQ(CONTROL_TIMER_INST_INT_IRQN);
        uart_console_write("OK gray calibration reset to bring-up defaults\r\n");
    } else if (strcmp(command, "run") == 0) {
        if (control_loop_start()) {
            uart_console_write(control_loop_get_gyro_enabled() ?
                "OK running; gyro enabled\r\n" :
                "OK running; WARNING gyro disabled\r\n");
        } else {
            uart_console_write(
                "ERR select motor/speed/line mode and clear faults first\r\n");
        }
    } else if (strcmp(command, "stop") == 0) {
        control_loop_stop();
        uart_console_write("OK stopped\r\n");
    } else if (strncmp(command, "mode ", 5U) == 0) {
        set_mode_from_name(command + 5U);
    } else if (strncmp(command, "motor ", 6U) == 0) {
        if (parse_pair(command + 6U, &left, &right)) {
            control_loop_set_open_loop_pwm(left, right);
            uart_console_write("OK motor target stored; use mode motor then run\r\n");
        } else {
            uart_console_write("ERR motor requires two signed integers\r\n");
        }
    } else if (strncmp(command, "speed ", 6U) == 0) {
        if (parse_pair(command + 6U, &left, &right)) {
            control_loop_set_speed_targets(left, right);
            uart_console_write("OK Q8 speed target stored; use mode speed then run\r\n");
        } else {
            uart_console_write("ERR speed requires two signed Q8 integers\r\n");
        }
    } else if (strcmp(command, "i2cscan") == 0) {
        write_i2c_scan();
    } else if (strcmp(command, "imu") == 0) {
        write_imu();
    } else if (strcmp(command, "gyrocal") == 0) {
        (void)calibrate_gyro();
    } else if (strcmp(command, "race") == 0) {
        start_race_profile(1U);
    } else if (strncmp(command, "race ", 5U) == 0) {
#if (TRACK_AUTO_LAP_FROM_CORNERS != 0)
        int32_t laps;
        if (!parse_single(command + 5U, &laps) || (laps < 1) ||
            (laps > (int32_t)TRACK_MAX_LAPS)) {
            uart_console_write("ERR race laps must be 1..5\r\n");
        } else {
            start_race_profile((uint8_t)laps);
        }
#else
        uart_console_write(
            "ERR adaptive race has no corner-based lap stop; use race then stop\r\n");
#endif
    } else if (strcmp(command, "gyro on") == 0) {
        icm42688_sample_t sample;
        (void)icm42688_service();
        if (!icm42688_is_ready() || !icm42688_get_sample(&sample)) {
            control_loop_invalidate_gyro_sample();
            uart_console_write("ERR ICM42688 unavailable\r\n");
        } else if (!sample.calibrated) {
            control_loop_set_gyro_sample(sample.gyro_z_mdps, false);
            uart_console_write("ERR run gyrocal first; car must remain still\r\n");
        } else {
            control_loop_set_gyro_sample(sample.gyro_z_mdps, true);
            control_loop_set_gyro_enabled(true);
            uart_console_write("OK gyro damping enabled\r\n");
        }
    } else if (strcmp(command, "gyro off") == 0) {
        control_loop_set_gyro_enabled(false);
        uart_console_write("OK gyro damping disabled\r\n");
    } else if (strncmp(command, "gyrogain ", 9U) == 0) {
        int32_t divisor;
        if (!parse_single(command + 9U, &divisor) ||
            !control_loop_set_gyro_divisor(divisor)) {
            uart_console_write("ERR gyrogain divisor must be 50..2000\r\n");
        } else {
            uart_console_write("OK gyro divisor updated; smaller is stronger\r\n");
        }
    } else if (strncmp(command, "laps ", 5U) == 0) {
#if (TRACK_AUTO_LAP_FROM_CORNERS != 0)
        int32_t laps;
        control_loop_stop();
        if (!parse_single(command + 5U, &laps) || (laps < 1) ||
            (laps > (int32_t)TRACK_MAX_LAPS) ||
            !control_loop_set_target_laps((uint8_t)laps)) {
            uart_console_write("ERR laps must be 1..5 and motors must be stopped\r\n");
        } else {
            uart_console_write("OK lap target stored; motors stopped\r\n");
        }
#else
        uart_console_write(
            "ERR lap counting disabled for unknown track; use stop\r\n");
#endif
    } else if (strncmp(command, "linespeed ", 10U) == 0) {
        int32_t level;
        control_loop_stop();
        if (!parse_single(command + 10U, &level) ||
            (level < (int32_t)LINE_SPEED_LEVEL_MIN) ||
            (level > (int32_t)LINE_SPEED_LEVEL_MAX) ||
            !control_loop_set_line_speed_level((uint8_t)level)) {
            uart_console_write("ERR linespeed must be 2..5 and motors stopped\r\n");
        } else {
            uart_console_write("OK line speed stored; motors stopped\r\n");
        }
    } else if (strcmp(command, "clearfault") == 0) {
        control_loop_stop();
        (void)fault_manager_clear();
        uart_console_write("OK fault cleared; run is still required\r\n");
    } else if (command[0] != '\0') {
        uart_console_write("ERR unknown command; type help\r\n");
    }
}

static uint8_t s_start_button_count;
static bool s_start_button_latched;
static bool s_manual_estop;

static void service_start_button(void)
{
    bool pressed =
        (DL_GPIO_readPins(START_KEY_PORT, START_KEY_BUTTON_PIN) == 0U);
    if (pressed) {
        if (s_start_button_count < 6U) {
            s_start_button_count++;
        }
        if ((s_start_button_count >= 6U) && !s_start_button_latched) {
            control_debug_snapshot_t snapshot;
            s_start_button_latched = true;
            (void)control_loop_get_snapshot(&snapshot);
            if (snapshot.running != 0U) {
                control_loop_stop();
                s_manual_estop = true;
            } else {
                s_manual_estop = false;
                start_race_profile(1U);
            }
        }
    } else {
        s_start_button_count = 0U;
        s_start_button_latched = false;
    }
}

void app_init(void)
{
#if (ENABLE_UART_CONSOLE != 0)
    bool imu_ready;
    bool oled_ready;
    char oled_text[80];
    int oled_length;
#endif
    motor_driver_init();
    fault_manager_init();
    encoder_init();
#if (ENABLE_UART_CONSOLE == 0)
    DL_UART_Main_disableInterrupt(DEBUG_UART_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_DisableIRQ(DEBUG_UART_INST_INT_IRQN);
#endif
#if (ENABLE_UART_CONSOLE != 0)
    uart_console_init();
#endif
#if (ENABLE_UART_CONSOLE != 0)
    imu_ready = icm42688_init();
#else
    (void)icm42688_init();
#endif
    control_loop_init();
    car_link_tx_reset();
    s_start_button_count = 0U;
    s_start_button_latched = false;
    s_manual_estop = false;
#if (ENABLE_UART_CONSOLE != 0)
    oled_ready = oled_ssd1306_init();
    uart_console_write("READY A4 VARIABLE_CURVE; SAFE STOP; type help\r\n");
    uart_console_write("GRAY PA15/PA14/PA16/PA17; run graycal white+black\r\n");
    uart_console_write(imu_ready ?
        "ICM42688 OK; run gyrocal before race\r\n" :
        "ICM42688 ERR; use i2cscan\r\n");
    if (oled_ready) {
        oled_length = snprintf(oled_text, sizeof(oled_text),
            "OLED OK 0x%02X\r\n",
            oled_ssd1306_get_address());
        if (oled_length > 0) {
            uart_console_write_n(oled_text, (size_t)oled_length);
        }
    } else {
        uart_console_write("OLED ERR\r\n");
    }
#else
    (void)oled_ssd1306_init();
#endif
#if (AUTO_START_ENABLE != 0)
    control_loop_set_mode(ROBOT_MODE_LINE_FOLLOW);
    (void)control_loop_start();
#endif
}

void app_process(void)
{
#if (ENABLE_UART_CONSOLE != 0)
    char command[UART_COMMAND_BUFFER_SIZE];
#endif
    service_start_button();
    if (control_loop_take_imu_sample_due()) {
        if (icm42688_is_ready()) {
            icm42688_sample_t sample;
            if (icm42688_service_gyro_z() &&
                icm42688_take_sample(&sample)) {
                control_loop_set_gyro_sample(sample.gyro_z_mdps,
                                             sample.calibrated);
            }
        } else {
            control_loop_invalidate_gyro_sample();
        }
    }
    if (control_loop_take_car_link_due()) {
        control_debug_snapshot_t snapshot;
        (void)control_loop_get_snapshot(&snapshot);
        car_link_tx_send_encoder_q8(
            snapshot.left_speed, snapshot.right_speed,
            snapshot.running != 0U,
            s_manual_estop || (snapshot.fault != ROBOT_FAULT_NONE));
    }
#if (ENABLE_UART_CONSOLE != 0)
    if (uart_console_read_line(command, sizeof(command))) {
        process_command(command);
    }
    if (control_loop_take_debug_due()) {
        control_debug_snapshot_t snapshot;
        (void)control_loop_get_snapshot(&snapshot);
        if (snapshot.running != 0U) {
            write_snapshot(false);
        }
    }
#endif
    if (oled_ssd1306_is_ready()) {
        control_debug_snapshot_t snapshot;
        (void)control_loop_get_snapshot(&snapshot);
        oled_ssd1306_update_status(
            snapshot.completed_laps,
            snapshot.target_laps,
            snapshot.total_corner_count,
            snapshot.running != 0U,
            (uint8_t)snapshot.fault);
    }
    __WFI();
}
