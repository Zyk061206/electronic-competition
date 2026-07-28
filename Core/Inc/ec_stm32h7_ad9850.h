#ifndef EC_STM32H7_AD9850_H
#define EC_STM32H7_AD9850_H

#include "ec_ad9850.h"
#include "stm32h7xx_hal.h"

typedef struct {
    GPIO_TypeDef *reset_port;
    uint16_t reset_pin;
    GPIO_TypeDef *clock_port;
    uint16_t clock_pin;
    GPIO_TypeDef *update_port;
    uint16_t update_pin;
    GPIO_TypeDef *data_port;
    uint16_t data_pin;
} ec_stm32h7_ad9850_pins_t;

void ec_stm32h7_ad9850_bind(ec_ad9850_t *dds,
                            ec_stm32h7_ad9850_pins_t *pins,
                            uint32_t reference_hz);

#endif
