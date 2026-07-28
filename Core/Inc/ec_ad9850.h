#ifndef EC_AD9850_H
#define EC_AD9850_H

#include <stdbool.h>
#include <stdint.h>

typedef void (*ec_ad9850_pin_write_fn)(void *user, bool level);
typedef void (*ec_ad9850_delay_us_fn)(void *user, uint32_t us);

typedef struct {
    ec_ad9850_pin_write_fn reset;
    ec_ad9850_pin_write_fn w_clk;
    ec_ad9850_pin_write_fn fq_ud;
    ec_ad9850_pin_write_fn data;
    ec_ad9850_delay_us_fn delay_us;
    void *user;
    uint32_t reference_hz;
    uint16_t bit_delay_us;
    uint16_t reset_high_us;
    uint16_t update_high_us;
} ec_ad9850_t;

bool ec_ad9850_init(ec_ad9850_t *dds);
bool ec_ad9850_set_frequency(ec_ad9850_t *dds, double frequency_hz,
                             uint8_t phase_5bit);
bool ec_ad9850_power_down(ec_ad9850_t *dds);
uint32_t ec_ad9850_frequency_word(const ec_ad9850_t *dds,
                                  double frequency_hz);

#endif
