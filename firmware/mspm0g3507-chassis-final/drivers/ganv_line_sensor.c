/*
 * 旧名称兼容层。实际八路红外数据统一由 UART1 版
 * yahboom_ir8_sensor 驱动接收，避免任何代码继续读取 X1-X8 GPIO。
 */
#include <drivers/ganv_line_sensor.h>

#include <drivers/yahboom_ir8_sensor.h>

void ganv_line_sensor_init(void)
{
    yahboom_ir8_sensor_init();
}

ganv_line_sample_t ganv_line_sensor_read(void)
{
    yahboom_ir8_sample_t source = yahboom_ir8_sensor_read();
    ganv_line_sample_t sample;

    sample.high_mask = source.high_mask;
    sample.black_mask = source.black_mask;
    sample.active_count = source.active_count;
    sample.position = source.position;
    sample.line_valid = source.line_valid;
    sample.junction = source.junction;
    return sample;
}
