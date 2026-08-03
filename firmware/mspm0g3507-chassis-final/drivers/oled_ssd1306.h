#ifndef OLED_SSD1306_H
#define OLED_SSD1306_H

#include <stdbool.h>
#include <stdint.h>

bool oled_ssd1306_init(void);
bool oled_ssd1306_is_ready(void);
uint8_t oled_ssd1306_get_address(void);
void oled_ssd1306_update_status(uint32_t score_ms,
                                uint32_t distance_mm,
                                bool running,
                                bool completed,
                                bool fault,
                                uint8_t task_number,
                                const char *detail);

#endif
