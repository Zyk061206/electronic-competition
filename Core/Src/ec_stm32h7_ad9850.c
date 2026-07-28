#include "ec_stm32h7_ad9850.h"

enum { PIN_RESET, PIN_CLOCK, PIN_UPDATE, PIN_DATA };

static void write_selected(ec_stm32h7_ad9850_pins_t *p,
                           int which,
                           bool level)
{
    GPIO_TypeDef *port;
    uint16_t pin;

    if (which == PIN_RESET) {
        port = p->reset_port;
        pin = p->reset_pin;
    } else if (which == PIN_CLOCK) {
        port = p->clock_port;
        pin = p->clock_pin;
    } else if (which == PIN_UPDATE) {
        port = p->update_port;
        pin = p->update_pin;
    } else {
        port = p->data_port;
        pin = p->data_pin;
    }
    HAL_GPIO_WritePin(port, pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void reset(void *u, bool v) { write_selected(u, PIN_RESET, v); }
static void clock(void *u, bool v) { write_selected(u, PIN_CLOCK, v); }
static void update(void *u, bool v) { write_selected(u, PIN_UPDATE, v); }
static void data(void *u, bool v) { write_selected(u, PIN_DATA, v); }

static void delay_us(void *u, uint32_t us)
{
    uint32_t start;
    uint32_t cycles;
    (void)u;

    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0u;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
    start = DWT->CYCCNT;
    cycles = (SystemCoreClock / 1000000u) * us;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {}
}

void ec_stm32h7_ad9850_bind(ec_ad9850_t *d,
                            ec_stm32h7_ad9850_pins_t *pins,
                            uint32_t reference_hz)
{
    if (!d || !pins) return;

    d->reset = reset;
    d->w_clk = clock;
    d->fq_ud = update;
    d->data = data;
    d->delay_us = delay_us;
    d->user = pins;
    d->reference_hz = reference_hz;
    d->bit_delay_us = 2u;
    d->reset_high_us = 10u;
    d->update_high_us = 100u;
}
