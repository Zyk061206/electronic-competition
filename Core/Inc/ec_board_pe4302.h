#ifndef EC_BOARD_PE4302_H
#define EC_BOARD_PE4302_H

#include "ec_pe4302.h"
#include "ec_stm32h7_pe4302.h"

typedef struct {
    ec_pe4302_t device;
    ec_stm32h7_pe4302_pins_t pins;
    volatile uint32_t init_ok;
    volatile uint32_t write_ok;
    volatile uint32_t write_count;
    volatile uint8_t attenuation_code;
    volatile float attenuation_db;
} ec_board_pe4302_t;

extern ec_board_pe4302_t g_board_pe4302;

bool ec_board_pe4302_init(float initial_attenuation_db);
bool ec_board_pe4302_set(float attenuation_db);
bool ec_board_pe4302_set_code(uint8_t code);

#endif
