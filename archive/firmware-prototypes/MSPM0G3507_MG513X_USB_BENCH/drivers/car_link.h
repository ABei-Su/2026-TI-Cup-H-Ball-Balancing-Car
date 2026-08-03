#ifndef CAR_LINK_H
#define CAR_LINK_H

#include <stdbool.h>
#include <stdint.h>

#define CAR_LINK_FLAG_RUN     0x01U
#define CAR_LINK_FLAG_ESTOP   0x02U

typedef struct {
    uint8_t flags;
    uint16_t sequence;
    int16_t linear_mm_s;
    int16_t angular_mrad_s;
    uint16_t leader_tick_10ms;
} car_link_sample_t;

typedef struct {
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint32_t sequence_gaps;
    uint32_t rx_overflows;
    uint16_t queued_frames;
} car_link_stats_t;

void car_link_init(void);
void car_link_rx_isr(void);
void car_link_process(void);
bool car_link_pop_delayed(car_link_sample_t *sample);
bool car_link_get_latest(car_link_sample_t *sample);
bool car_link_is_fresh(void);
void car_link_control_tick(void);
void car_link_flush(void);
void car_link_get_stats(car_link_stats_t *stats);

#endif
