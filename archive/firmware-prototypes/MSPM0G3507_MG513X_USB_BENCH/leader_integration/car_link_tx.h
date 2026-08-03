#ifndef CAR_LINK_TX_H
#define CAR_LINK_TX_H

#include <stdbool.h>
#include <stdint.h>

void car_link_tx_reset(void);
void car_link_tx_send_motion(int16_t linear_mm_s, int16_t angular_mrad_s,
                             bool running, bool emergency_stop);
void car_link_tx_send_encoder_q8(int32_t left_speed_q8,
                                 int32_t right_speed_q8,
                                 bool running, bool emergency_stop);

#endif
