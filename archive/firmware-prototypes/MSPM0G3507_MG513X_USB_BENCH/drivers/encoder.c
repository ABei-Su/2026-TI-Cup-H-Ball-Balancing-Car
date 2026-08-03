#include "drivers/encoder.h"

#include "config/robot_config.h"
#include "ti_msp_dl_config.h"

static volatile int32_t s_left_delta;
static volatile int32_t s_right_delta;
static volatile int32_t s_left_total;
static volatile int32_t s_right_total;

static void add_left(int32_t direction)
{
    if (LEFT_ENCODER_REVERSED != 0) {
        direction = -direction;
    }
    s_left_delta += direction;
    s_left_total += direction;
}

static void add_right(int32_t direction)
{
    if (RIGHT_ENCODER_REVERSED != 0) {
        direction = -direction;
    }
    s_right_delta += direction;
    s_right_total += direction;
}

void encoder_init(void)
{
    encoder_reset();
    NVIC_ClearPendingIRQ(ENCODER_A_INT_IRQN);
    NVIC_ClearPendingIRQ(ENCODER_B_INT_IRQN);
    NVIC_EnableIRQ(ENCODER_A_INT_IRQN);
    NVIC_EnableIRQ(ENCODER_B_INT_IRQN);
}

void encoder_reset(void)
{
    NVIC_DisableIRQ(ENCODER_A_INT_IRQN);
    NVIC_DisableIRQ(ENCODER_B_INT_IRQN);
    s_left_delta = 0;
    s_right_delta = 0;
    s_left_total = 0;
    s_right_total = 0;
    NVIC_EnableIRQ(ENCODER_A_INT_IRQN);
    NVIC_EnableIRQ(ENCODER_B_INT_IRQN);
}

encoder_delta_t encoder_get_and_reset_delta(void)
{
    encoder_delta_t result;
    NVIC_DisableIRQ(ENCODER_A_INT_IRQN);
    NVIC_DisableIRQ(ENCODER_B_INT_IRQN);
    result.left_delta = s_left_delta;
    result.right_delta = s_right_delta;
    s_left_delta = 0;
    s_right_delta = 0;
    NVIC_EnableIRQ(ENCODER_A_INT_IRQN);
    NVIC_EnableIRQ(ENCODER_B_INT_IRQN);
    return result;
}

int32_t encoder_get_left_total(void)
{
    return s_left_total;
}

int32_t encoder_get_right_total(void)
{
    return s_right_total;
}

void encoder_handle_gpio_interrupt(void)
{
    const uint32_t left_pins = ENCODER_A_E1A_PIN | ENCODER_A_E1B_PIN;
    const uint32_t right_pins = ENCODER_B_E2A_PIN | ENCODER_B_E2B_PIN;
    uint32_t pending_a = DL_GPIO_getEnabledInterruptStatus(ENCODER_A_PORT, left_pins);
    uint32_t pending_b = DL_GPIO_getEnabledInterruptStatus(ENCODER_B_PORT, right_pins);
    uint32_t levels_a = DL_GPIO_readPins(ENCODER_A_PORT, left_pins);
    uint32_t levels_b = DL_GPIO_readPins(ENCODER_B_PORT, right_pins);

    if ((pending_a & ENCODER_A_E1A_PIN) != 0U) {
        add_left(((levels_a & ENCODER_A_E1B_PIN) == 0U) ? 1 : -1);
    }
    if ((pending_a & ENCODER_A_E1B_PIN) != 0U) {
        add_left(((levels_a & ENCODER_A_E1A_PIN) != 0U) ? 1 : -1);
    }
    if ((pending_b & ENCODER_B_E2A_PIN) != 0U) {
        add_right(((levels_b & ENCODER_B_E2B_PIN) == 0U) ? 1 : -1);
    }
    if ((pending_b & ENCODER_B_E2B_PIN) != 0U) {
        add_right(((levels_b & ENCODER_B_E2A_PIN) != 0U) ? 1 : -1);
    }

    if (pending_a != 0U) {
        DL_GPIO_clearInterruptStatus(ENCODER_A_PORT, pending_a);
    }
    if (pending_b != 0U) {
        DL_GPIO_clearInterruptStatus(ENCODER_B_PORT, pending_b);
    }
}
