#ifndef JY61P_H
#define JY61P_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t yaw_rate_mrad_s;
    int32_t yaw_mrad;
    uint32_t valid_samples;
    uint32_t read_errors;
    uint32_t recoveries;
    uint16_t age_ticks;
    int32_t gyro_bias_mrad_s;
    bool rate_valid;
    bool angle_valid;
    bool bias_ready;
} jy61p_sample_t;

void jy61p_init(void);
void jy61p_process(void);
void jy61p_control_tick(void);
bool jy61p_is_fresh(void);
bool jy61p_get_sample(jy61p_sample_t *sample);

#endif
