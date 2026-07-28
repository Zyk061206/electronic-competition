#include "ec_stm32h7_pe4302.h"

enum { PIN_LATCH, PIN_CLOCK, PIN_DATA };

static void write_selected(ec_stm32h7_pe4302_pins_t *pins,
                           int which,
                           bool level)
{
    GPIO_TypeDef *port;
    uint16_t pin;

    if (which == PIN_LATCH) {
        port = pins->latch_port;
        pin = pins->latch_pin;
    } else if (which == PIN_CLOCK) {
        port = pins->clock_port;
        pin = pins->clock_pin;
    } else {
        port = pins->data_port;
        pin = pins->data_pin;
    }
    HAL_GPIO_WritePin(port, pin,
                      level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void latch(void *user, bool level)
{
    write_selected(user, PIN_LATCH, level);
}

static void clock(void *user, bool level)
{
    write_selected(user, PIN_CLOCK, level);
}

static void data(void *user, bool level)
{
    write_selected(user, PIN_DATA, level);
}

static void delay_us(void *user, uint32_t us)
{
    uint32_t start;
    uint32_t cycles;
    (void)user;

    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0u;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
    start = DWT->CYCCNT;
    cycles = (SystemCoreClock / 1000000u) * us;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {}
}

void ec_stm32h7_pe4302_bind(ec_pe4302_t *device,
                            ec_stm32h7_pe4302_pins_t *pins)
{
    if (!device || !pins) return;

    device->latch_enable = latch;
    device->clock = clock;
    device->data = data;
    device->delay_us = delay_us;
    device->user = pins;
    device->edge_delay_us = 1u;
    device->current_code = 0u;
    device->initialized = false;
}
