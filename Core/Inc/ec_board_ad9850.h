#ifndef EC_BOARD_AD9850_H
#define EC_BOARD_AD9850_H

#include "ec_ad9850.h"
#include "ec_stm32h7_ad9850.h"

typedef struct {
    ec_ad9850_t device;
    ec_stm32h7_ad9850_pins_t pins;
    volatile uint32_t init_ok;
    volatile uint32_t write_ok;
    volatile uint32_t write_count;
    volatile uint32_t frequency_word;
    volatile double frequency_hz;
    volatile uint8_t phase_5bit;
} ec_board_ad9850_t;

extern ec_board_ad9850_t g_board_ad9850;

bool ec_board_ad9850_init(void);
bool ec_board_ad9850_start(double frequency_hz, uint8_t phase_5bit);
bool ec_board_ad9850_set(double frequency_hz, uint8_t phase_5bit);
bool ec_board_ad9850_stop(void);

#endif
