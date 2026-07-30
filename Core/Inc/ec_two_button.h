#ifndef EC_TWO_BUTTON_H
#define EC_TWO_BUTTON_H

#include "stm32h7xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    GPIO_TypeDef *period_port;
    uint16_t period_pin;
    GPIO_TypeDef *start_port;
    uint16_t start_pin;
    uint8_t period_candidate;
    uint8_t start_candidate;
    uint8_t period_stable;
    uint8_t start_stable;
    uint8_t period_filter_count;
    uint8_t start_filter_count;
    volatile bool period_pressed_event;
    volatile bool start_pressed_event;
    volatile uint32_t period_press_count;
    volatile uint32_t start_press_count;
    volatile uint32_t service_count;
    uint32_t last_scan_tick;
    bool initialized;
} ec_two_button_t;

bool ec_two_button_init(ec_two_button_t *buttons,
                        GPIO_TypeDef *period_port,
                        uint16_t period_pin,
                        GPIO_TypeDef *start_port,
                        uint16_t start_pin);
void ec_two_button_service(ec_two_button_t *buttons);
bool ec_two_button_take_period_press(
    ec_two_button_t *buttons);
bool ec_two_button_take_start_press(
    ec_two_button_t *buttons);

#endif
