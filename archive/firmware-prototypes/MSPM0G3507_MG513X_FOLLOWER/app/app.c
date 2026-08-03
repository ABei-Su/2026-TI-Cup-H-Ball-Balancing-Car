#include <app/app.h>

#include <stdio.h>

#include <config/robot_config.h>
#include <control/motion_controller.h>
#include <drivers/car_link.h>
#include <drivers/encoder.h>
#include <drivers/jy61p.h>
#include <drivers/motor_driver.h>
#include <system/control_loop.h>
#include <ti_msp_dl_config.h>

static void telemetry_write(void)
{
    follower_status_t status;
    char line[300];
    int length;
    int i;

    control_loop_get_status(&status);
    length = snprintf(line, sizeof(line),
        "FOL,RUN=%u,LINK=%u,BUF=%u,DF=%u%u,FR=%lu,CRC=%lu,Q=%u,"
        "RXV=%ld,RXW=%ld,CMDV=%ld,CMDW=%ld,LT=%ld,RT=%ld,"
        "LM=%ld,RM=%ld,LP=%ld,RP=%ld,YT=%ld,YM=%ld,YH=%ld,YC=%ld,"
        "IMU=%u,IBR=%u,IS=%d,IB=%ld,IE=%lu\r\n",
        status.running ? 1U : 0U,
        status.link_fresh ? 1U : 0U,
        status.buffering ? 1U : 0U,
        status.left_direction_fault ? 1U : 0U,
        status.right_direction_fault ? 1U : 0U,
        (unsigned long)status.valid_frames,
        (unsigned long)status.crc_errors,
        (unsigned int)status.queued_frames,
        (long)status.received_linear_mm_s,
        (long)status.received_angular_mrad_s,
        (long)status.command_linear_mm_s,
        (long)status.command_angular_mrad_s,
        (long)status.left_target_q8,
        (long)status.right_target_q8,
        (long)status.left_measured_q8,
        (long)status.right_measured_q8,
        (long)status.left_pwm,
        (long)status.right_pwm,
        (long)status.desired_yaw_rate_mrad_s,
        (long)status.measured_yaw_rate_mrad_s,
        (long)status.heading_error_mrad,
        (long)status.yaw_correction_mm_s,
        status.imu_used ? 1U : 0U,
        status.imu_bias_ready ? 1U : 0U,
        (int)status.imu_sign,
        (long)status.imu_bias_mrad_s,
        (unsigned long)status.imu_read_errors);
    if (length < 0) {
        return;
    }
    if (length > (int)(sizeof(line) - 1U)) {
        length = (int)(sizeof(line) - 1U);
    }
    for (i = 0; i < length; ++i) {
        DL_UART_Main_transmitDataBlocking(CAR_LINK_UART_INST,
                                          (uint8_t)line[i]);
    }
}

void app_init(void)
{
    motor_driver_init();
    motion_controller_init();
    encoder_init();
    car_link_init();
    jy61p_init();
    control_loop_init();
}

void app_process(void)
{
    if ((FOLLOWER_TELEMETRY_ENABLE != 0) &&
        control_loop_take_telemetry_due()) {
        telemetry_write();
    }
    __WFI();
}
