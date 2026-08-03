#include "drivers/oled_ssd1306.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "config/robot_config.h"
#include "ti_msp_dl_config.h"

#define OLED_WIDTH                         128U
#define OLED_PAGES                         8U
#define OLED_ADDRESS_PRIMARY               0x3CU
#define OLED_ADDRESS_SECONDARY             0x3DU
#define OLED_CONTROL_COMMAND               0x00U
#define OLED_CONTROL_DATA                  0x40U
#define OLED_BB_PORT                       GPIOA
#define OLED_BB_SDA_PIN                    DL_GPIO_PIN_8
#define OLED_BB_SCL_PIN                    DL_GPIO_PIN_9
#define OLED_BB_SDA_IOMUX                  IOMUX_PINCM19
#define OLED_BB_SCL_IOMUX                  IOMUX_PINCM20
#define OLED_BB_HALF_CYCLES                160U
#define OLED_BB_STRETCH_TIMEOUT            10000U

typedef struct {
    char code;
    uint8_t columns[5];
} glyph_t;

static const glyph_t s_font[] = {
    {' ', {0x00, 0x00, 0x00, 0x00, 0x00}},
    {'-', {0x08, 0x08, 0x08, 0x08, 0x08}},
    {'/', {0x20, 0x10, 0x08, 0x04, 0x02}},
    {'0', {0x3E, 0x51, 0x49, 0x45, 0x3E}},
    {'1', {0x00, 0x42, 0x7F, 0x40, 0x00}},
    {'2', {0x42, 0x61, 0x51, 0x49, 0x46}},
    {'3', {0x21, 0x41, 0x45, 0x4B, 0x31}},
    {'4', {0x18, 0x14, 0x12, 0x7F, 0x10}},
    {'5', {0x27, 0x45, 0x45, 0x45, 0x39}},
    {'6', {0x3C, 0x4A, 0x49, 0x49, 0x30}},
    {'7', {0x01, 0x71, 0x09, 0x05, 0x03}},
    {'8', {0x36, 0x49, 0x49, 0x49, 0x36}},
    {'9', {0x06, 0x49, 0x49, 0x29, 0x1E}},
    {'A', {0x7E, 0x11, 0x11, 0x11, 0x7E}},
    {'C', {0x3E, 0x41, 0x41, 0x41, 0x22}},
    {'E', {0x7F, 0x49, 0x49, 0x49, 0x41}},
    {'F', {0x7F, 0x09, 0x09, 0x09, 0x01}},
    {'L', {0x7F, 0x40, 0x40, 0x40, 0x40}},
    {'N', {0x7F, 0x02, 0x04, 0x08, 0x7F}},
    {'O', {0x3E, 0x41, 0x41, 0x41, 0x3E}},
    {'P', {0x7F, 0x09, 0x09, 0x09, 0x06}},
    {'R', {0x7F, 0x09, 0x19, 0x29, 0x46}},
    {'S', {0x46, 0x49, 0x49, 0x49, 0x31}},
    {'T', {0x01, 0x01, 0x7F, 0x01, 0x01}},
    {'U', {0x3F, 0x40, 0x40, 0x40, 0x3F}},
    {'Y', {0x07, 0x08, 0x70, 0x08, 0x07}}
};

static bool s_ready;
static uint8_t s_address;
static uint8_t s_last_completed_laps;
static uint8_t s_last_target_laps;
static uint32_t s_last_total_corners;
static uint8_t s_last_running;
static uint8_t s_last_fault;

#if (ENABLE_OLED_SSD1306 != 0)
static void bb_delay(void)
{
    delay_cycles(OLED_BB_HALF_CYCLES);
}

static void bb_sda_low(void)
{
    DL_GPIO_clearPins(OLED_BB_PORT, OLED_BB_SDA_PIN);
    DL_GPIO_enableOutput(OLED_BB_PORT, OLED_BB_SDA_PIN);
}

static void bb_sda_release(void)
{
    DL_GPIO_disableOutput(OLED_BB_PORT, OLED_BB_SDA_PIN);
}

static void bb_scl_low(void)
{
    DL_GPIO_clearPins(OLED_BB_PORT, OLED_BB_SCL_PIN);
    DL_GPIO_enableOutput(OLED_BB_PORT, OLED_BB_SCL_PIN);
}

static void bb_scl_release(void)
{
    DL_GPIO_disableOutput(OLED_BB_PORT, OLED_BB_SCL_PIN);
}

static bool bb_sda_high(void)
{
    return DL_GPIO_readPins(OLED_BB_PORT, OLED_BB_SDA_PIN) != 0U;
}

static bool bb_wait_scl_high(void)
{
    uint32_t timeout = OLED_BB_STRETCH_TIMEOUT;
    bb_scl_release();
    while (DL_GPIO_readPins(OLED_BB_PORT, OLED_BB_SCL_PIN) == 0U) {
        if (timeout-- == 0U) {
            return false;
        }
    }
    return true;
}

static void bb_init_pins(void)
{
    DL_GPIO_clearPins(OLED_BB_PORT, OLED_BB_SDA_PIN | OLED_BB_SCL_PIN);
    DL_GPIO_initDigitalInputFeatures(OLED_BB_SDA_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(OLED_BB_SCL_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_disableOutput(
        OLED_BB_PORT, OLED_BB_SDA_PIN | OLED_BB_SCL_PIN);
}

static void bb_stop(void)
{
    bb_sda_low();
    bb_delay();
    (void)bb_wait_scl_high();
    bb_delay();
    bb_sda_release();
    bb_delay();
}

static bool bb_start(void)
{
    bb_sda_release();
    if (!bb_wait_scl_high()) {
        return false;
    }
    bb_delay();
    if (!bb_sda_high()) {
        return false;
    }
    bb_sda_low();
    bb_delay();
    bb_scl_low();
    bb_delay();
    return true;
}

static bool bb_write_byte(uint8_t value)
{
    uint8_t bit;
    for (bit = 0U; bit < 8U; bit++) {
        if ((value & 0x80U) != 0U) {
            bb_sda_release();
        } else {
            bb_sda_low();
        }
        bb_delay();
        if (!bb_wait_scl_high()) {
            return false;
        }
        bb_delay();
        bb_scl_low();
        bb_delay();
        value <<= 1U;
    }

    bb_sda_release();
    bb_delay();
    if (!bb_wait_scl_high()) {
        return false;
    }
    bb_delay();
    if (bb_sda_high()) {
        bb_scl_low();
        return false;
    }
    bb_scl_low();
    bb_delay();
    return true;
}

static void recover_bus(void)
{
    uint8_t pulse;
    bb_init_pins();
    bb_sda_release();
    for (pulse = 0U; (pulse < 9U) && !bb_sda_high(); pulse++) {
        bb_scl_low();
        bb_delay();
        (void)bb_wait_scl_high();
        bb_delay();
    }
    bb_stop();
}

static bool probe_address(uint8_t address)
{
    bool ok;
    recover_bus();
    ok = bb_start() && bb_write_byte((uint8_t)(address << 1U));
    bb_stop();
    return ok;
}

static bool write_bytes(uint8_t control, const uint8_t *data, uint16_t length)
{
    uint16_t index;
    bool ok;
    if ((data == NULL) || (length == 0U)) {
        return false;
    }
    ok = bb_start() &&
         bb_write_byte((uint8_t)(s_address << 1U)) &&
         bb_write_byte(control);
    for (index = 0U; ok && (index < length); index++) {
        ok = bb_write_byte(data[index]);
    }
    bb_stop();
    return ok;
}

static bool set_page(uint8_t page)
{
    const uint8_t commands[] = {
        (uint8_t)(0xB0U | (page & 0x07U)), 0x00U, 0x10U
    };
    return write_bytes(OLED_CONTROL_COMMAND, commands, sizeof(commands));
}

static const uint8_t *find_glyph(char code)
{
    uint8_t index;
    for (index = 0U;
         index < (uint8_t)(sizeof(s_font) / sizeof(s_font[0]));
         index++) {
        if (s_font[index].code == code) {
            return s_font[index].columns;
        }
    }
    return s_font[0].columns;
}

static bool write_line(uint8_t page, const char *text)
{
    uint8_t pixels[OLED_WIDTH];
    uint16_t column = 0U;
    memset(pixels, 0, sizeof(pixels));
    while ((*text != '\0') && (column + 6U <= OLED_WIDTH)) {
        const uint8_t *glyph = find_glyph(*text);
        uint8_t glyph_column;
        for (glyph_column = 0U; glyph_column < 5U; glyph_column++) {
            pixels[column++] = glyph[glyph_column];
        }
        pixels[column++] = 0U;
        text++;
    }
    return set_page(page) &&
           write_bytes(OLED_CONTROL_DATA, pixels, sizeof(pixels));
}

static bool clear_display(void)
{
    uint8_t page;
    uint8_t pixels[OLED_WIDTH];
    memset(pixels, 0, sizeof(pixels));
    for (page = 0U; page < OLED_PAGES; page++) {
        if (!set_page(page) ||
            !write_bytes(OLED_CONTROL_DATA, pixels, sizeof(pixels))) {
            return false;
        }
    }
    return true;
}
#endif

bool oled_ssd1306_init(void)
{
    s_ready = false;
    s_address = 0U;
    s_last_completed_laps = 0xFFU;
    s_last_target_laps = 0xFFU;
    s_last_total_corners = UINT32_MAX;
    s_last_running = 0xFFU;
    s_last_fault = 0xFFU;

#if (ENABLE_OLED_SSD1306 != 0)
    static const uint8_t init_commands[] = {
        0xAEU, 0xD5U, 0x80U, 0xA8U, 0x3FU, 0xD3U, 0x00U, 0x40U,
        0x8DU, 0x14U, 0x20U, 0x02U, 0xA1U, 0xC8U, 0xDAU, 0x12U,
        0x81U, 0xCFU, 0xD9U, 0xF1U, 0xDBU, 0x40U, 0xA4U, 0xA6U,
        0xAFU
    };
    delay_cycles(3200000U);
    if (probe_address(OLED_ADDRESS_PRIMARY)) {
        s_address = OLED_ADDRESS_PRIMARY;
    } else if (probe_address(OLED_ADDRESS_SECONDARY)) {
        s_address = OLED_ADDRESS_SECONDARY;
    } else {
        return false;
    }
    if (!write_bytes(OLED_CONTROL_COMMAND, init_commands,
                     sizeof(init_commands)) ||
        !clear_display()) {
        s_address = 0U;
        return false;
    }
    s_ready = true;
    return true;
#else
    return false;
#endif
}

bool oled_ssd1306_is_ready(void)
{
    return s_ready;
}

uint8_t oled_ssd1306_get_address(void)
{
    return s_address;
}

void oled_ssd1306_update_status(uint8_t completed_laps,
                                uint8_t target_laps,
                                uint32_t total_corners,
                                bool running,
                                uint8_t fault)
{
#if (ENABLE_OLED_SSD1306 != 0)
    char text[22];
    if (!s_ready) {
        return;
    }
    if ((completed_laps != s_last_completed_laps) ||
        (target_laps != s_last_target_laps)) {
        (void)snprintf(text, sizeof(text), "LAPS %u/%u",
                       completed_laps, target_laps);
        if (write_line(0U, text)) {
            s_last_completed_laps = completed_laps;
            s_last_target_laps = target_laps;
        }
    }
    if (total_corners != s_last_total_corners) {
        (void)snprintf(text, sizeof(text), "CORNERS %lu",
                       (unsigned long)total_corners);
        if (write_line(2U, text)) {
            s_last_total_corners = total_corners;
        }
    }
    if ((uint8_t)(running ? 1U : 0U) != s_last_running) {
        (void)snprintf(text, sizeof(text), "RUN %s",
                       running ? "YES" : "NO");
        if (write_line(4U, text)) {
            s_last_running = running ? 1U : 0U;
        }
    }
    if (fault != s_last_fault) {
        (void)snprintf(text, sizeof(text), "FAULT %u", fault);
        if (write_line(6U, text)) {
            s_last_fault = fault;
        }
    }
#else
    (void)completed_laps;
    (void)target_laps;
    (void)total_corners;
    (void)running;
    (void)fault;
#endif
}
