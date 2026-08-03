#ifndef LINE_CONTROLLER_H
#define LINE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include <drivers/ganv_line_sensor.h>

typedef enum {
    LINE_MODE_STOP = 0,
    LINE_MODE_TRACK = 1,
    LINE_MODE_SEARCH = 2,
    LINE_MODE_APPROACH_LEFT = 3,
    LINE_MODE_APPROACH_RIGHT = 4,
    LINE_MODE_CORNER_LEFT = 5,
    LINE_MODE_CORNER_RIGHT = 6,
    LINE_MODE_LOST_STOP = 7,
    LINE_MODE_SETTLE_LEFT = 8,
    LINE_MODE_SETTLE_RIGHT = 9
} line_mode_t;

typedef struct {
    line_mode_t mode;
    int32_t linear_mm_s;
    int32_t angular_mrad_s;
    int32_t filtered_error;
    int32_t derivative;
    int32_t corner_yaw_mrad;
    uint16_t lost_ticks;
    bool safety_stop;
} line_command_t;

void line_controller_init(void);
void line_controller_start(int32_t yaw_mrad, bool yaw_valid);
void line_controller_stop(void);
void line_controller_update(const ganv_line_sample_t *sample,
                            int32_t yaw_mrad, bool yaw_valid,
                            int32_t left_encoder_total,
                            int32_t right_encoder_total,
                            line_command_t *command);

#endif
