#ifndef ROBOT_TYPES_H
#define ROBOT_TYPES_H

#include <stdint.h>

typedef enum {
    ROBOT_MODE_SENSOR_TEST = 0,
    ROBOT_MODE_MOTOR_OPEN_LOOP,
    ROBOT_MODE_SPEED_CLOSED_LOOP,
    ROBOT_MODE_LINE_FOLLOW
} robot_mode_t;

typedef enum {
    ROBOT_FAULT_NONE = 0,
    ROBOT_FAULT_LINE_LOST_TIMEOUT,
    ROBOT_FAULT_HARD_TURN_TIMEOUT,
    ROBOT_FAULT_ENCODER_LEFT_NO_RESPONSE,
    ROBOT_FAULT_ENCODER_RIGHT_NO_RESPONSE,
    ROBOT_FAULT_CONTROL_OVERRUN
} robot_fault_t;

typedef enum {
    LINE_STATE_STOPPED = 0,
    LINE_STATE_NORMAL,
    LINE_STATE_INTERSECTION,
    LINE_STATE_HARD_LEFT,
    LINE_STATE_HARD_RIGHT,
    LINE_STATE_LOST_GRACE,
    LINE_STATE_LOST_SEARCH_LEFT,
    LINE_STATE_LOST_SEARCH_RIGHT,
    LINE_STATE_COMPLETE,
    LINE_STATE_FAULT
} line_state_t;

typedef struct {
    uint8_t raw_sensor_mask;
    uint8_t filtered_sensor_mask;
    uint8_t active_count;
    int32_t line_error;
    int32_t line_rate;
    int32_t line_correction;
    int32_t gyro_z_mdps;
    int32_t gyro_correction;
    int32_t turn_angle_mdeg;
    int32_t gyro_divisor;
    int32_t left_target;
    int32_t right_target;
    int32_t left_speed;
    int32_t right_speed;
    int32_t left_pwm;
    int32_t right_pwm;
    int32_t left_total;
    int32_t right_total;
    uint32_t run_time_ms;
    uint32_t last_lap_ms;
    uint32_t total_corner_count;
    line_state_t line_state;
    robot_mode_t mode;
    robot_fault_t fault;
    uint8_t running;
    uint8_t gyro_enabled;
    uint8_t gyro_fresh;
    uint8_t completed_laps;
    uint8_t target_laps;
    uint8_t line_speed_level;
    uint8_t corner_count;
} control_debug_snapshot_t;

#endif
