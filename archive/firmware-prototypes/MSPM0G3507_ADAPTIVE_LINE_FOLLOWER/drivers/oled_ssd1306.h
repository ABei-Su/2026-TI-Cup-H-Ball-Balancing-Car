#ifndef OLED_SSD1306_H
#define OLED_SSD1306_H

#include <stdbool.h>
#include <stdint.h>

bool oled_ssd1306_init(void);
bool oled_ssd1306_is_ready(void);
uint8_t oled_ssd1306_get_address(void);
void oled_ssd1306_update_status(uint8_t completed_laps,
                                uint8_t target_laps,
                                uint32_t total_corners,
                                bool running,
                                uint8_t fault);

#endif
