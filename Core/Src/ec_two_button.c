#include "ec_two_button.h"

#include <string.h>

#define EC_TWO_BUTTON_SCAN_MS       5u
#define EC_TWO_BUTTON_FILTER_SAMPLES 4u

static uint8_t pressed(GPIO_TypeDef *port, uint16_t pin)
{
    return (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET)
        ? 1u : 0u;
}

static void update_button(uint8_t raw,
                          uint8_t *candidate,
                          uint8_t *filter_count,
                          uint8_t *stable,
                          volatile bool *pressed_event,
                          volatile uint32_t *press_count)
{
    if (raw != *candidate) {
        *candidate = raw;
        *filter_count = 1u;
        return;
    }
    if (*filter_count < EC_TWO_BUTTON_FILTER_SAMPLES) {
        (*filter_count)++;
    }
    if (*filter_count >= EC_TWO_BUTTON_FILTER_SAMPLES &&
        *stable != *candidate) {
        *stable = *candidate;
        if (*stable != 0u) {
            *pressed_event = true;
            (*press_count)++;
        }
    }
}

bool ec_two_button_init(ec_two_button_t *buttons,
                        GPIO_TypeDef *period_port,
                        uint16_t period_pin,
                        GPIO_TypeDef *start_port,
                        uint16_t start_pin)
{
    GPIO_InitTypeDef gpio = {0};

    if (!buttons || !period_port || !start_port ||
        period_pin == 0u || start_pin == 0u) {
        return false;
    }

    memset(buttons, 0, sizeof(*buttons));
    buttons->period_port = period_port;
    buttons->period_pin = period_pin;
    buttons->start_port = start_port;
    buttons->start_pin = start_pin;

    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Pin = period_pin;
    HAL_GPIO_Init(period_port, &gpio);
    gpio.Pin = start_pin;
    HAL_GPIO_Init(start_port, &gpio);

    buttons->period_candidate =
        pressed(period_port, period_pin);
    buttons->start_candidate =
        pressed(start_port, start_pin);
    buttons->period_stable = buttons->period_candidate;
    buttons->start_stable = buttons->start_candidate;
    buttons->period_filter_count =
        EC_TWO_BUTTON_FILTER_SAMPLES;
    buttons->start_filter_count =
        EC_TWO_BUTTON_FILTER_SAMPLES;
    buttons->last_scan_tick = HAL_GetTick();
    buttons->initialized = true;
    return true;
}

void ec_two_button_service(ec_two_button_t *buttons)
{
    const uint32_t now = HAL_GetTick();

    if (!buttons || !buttons->initialized ||
        (uint32_t)(now - buttons->last_scan_tick) <
            EC_TWO_BUTTON_SCAN_MS) {
        return;
    }
    buttons->last_scan_tick = now;
    update_button(
        pressed(buttons->period_port, buttons->period_pin),
        &buttons->period_candidate,
        &buttons->period_filter_count,
        &buttons->period_stable,
        &buttons->period_pressed_event,
        &buttons->period_press_count);
    update_button(
        pressed(buttons->start_port, buttons->start_pin),
        &buttons->start_candidate,
        &buttons->start_filter_count,
        &buttons->start_stable,
        &buttons->start_pressed_event,
        &buttons->start_press_count);
    buttons->service_count++;
}

bool ec_two_button_take_period_press(
    ec_two_button_t *buttons)
{
    bool event;

    if (!buttons || !buttons->initialized) return false;
    event = buttons->period_pressed_event;
    buttons->period_pressed_event = false;
    return event;
}

bool ec_two_button_take_start_press(
    ec_two_button_t *buttons)
{
    bool event;

    if (!buttons || !buttons->initialized) return false;
    event = buttons->start_pressed_event;
    buttons->start_pressed_event = false;
    return event;
}
