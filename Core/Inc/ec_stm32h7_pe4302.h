#ifndef EC_STM32H7_PE4302_H
#define EC_STM32H7_PE4302_H

#include "ec_pe4302.h"
#include "stm32h7xx_hal.h"

typedef struct {
    GPIO_TypeDef *latch_port;
    uint16_t latch_pin;
    GPIO_TypeDef *clock_port;
    uint16_t clock_pin;
    GPIO_TypeDef *data_port;
    uint16_t data_pin;
} ec_stm32h7_pe4302_pins_t;

void ec_stm32h7_pe4302_bind(ec_pe4302_t *device,
                            ec_stm32h7_pe4302_pins_t *pins);

#endif
