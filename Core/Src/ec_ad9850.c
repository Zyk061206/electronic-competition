#include "ec_ad9850.h"

#include <stddef.h>

static bool valid(const ec_ad9850_t *d)
{
    return d && d->reset && d->w_clk && d->fq_ud && d->data &&
           d->delay_us && d->reference_hz != 0u;
}

static void delay_us(const ec_ad9850_t *d, uint32_t us)
{
    d->delay_us(d->user, us);
}

static void bit_delay(const ec_ad9850_t *d)
{
    delay_us(d, d->bit_delay_us ? d->bit_delay_us : 2u);
}

static void clock_bit(const ec_ad9850_t *d)
{
    d->w_clk(d->user, true);
    bit_delay(d);
    d->w_clk(d->user, false);
}

static bool write_frame(ec_ad9850_t *d, uint32_t ftw, uint8_t control)
{
    uint8_t i;

    if (!valid(d)) return false;

    for (i = 0u; i < 32u; ++i) {
        d->data(d->user, (ftw & 1u) != 0u);
        ftw >>= 1;
        bit_delay(d);
        clock_bit(d);
    }
    for (i = 0u; i < 8u; ++i) {
        d->data(d->user, (control & 1u) != 0u);
        control >>= 1;
        bit_delay(d);
        clock_bit(d);
    }

    bit_delay(d);
    d->fq_ud(d->user, true);
    delay_us(d, d->update_high_us ? d->update_high_us : 100u);
    d->fq_ud(d->user, false);
    d->data(d->user, false);
    return true;
}

bool ec_ad9850_init(ec_ad9850_t *d)
{
    if (!valid(d)) return false;

    d->reset(d->user, false);
    d->w_clk(d->user, false);
    d->fq_ud(d->user, false);
    d->data(d->user, false);
    bit_delay(d);

    d->reset(d->user, true);
    delay_us(d, d->reset_high_us ? d->reset_high_us : 10u);
    d->reset(d->user, false);
    bit_delay(d);

    d->w_clk(d->user, true);
    bit_delay(d);
    d->w_clk(d->user, false);
    bit_delay(d);

    d->fq_ud(d->user, true);
    delay_us(d, d->update_high_us ? d->update_high_us : 100u);
    d->fq_ud(d->user, false);
    bit_delay(d);
    return true;
}

uint32_t ec_ad9850_frequency_word(const ec_ad9850_t *d, double hz)
{
    double word;

    if (!d || d->reference_hz == 0u || hz <= 0.0) return 0u;
    if (hz > (double)d->reference_hz * 0.5) {
        hz = (double)d->reference_hz * 0.5;
    }
    word = hz * 4294967296.0 / (double)d->reference_hz;
    if (word >= 4294967295.0) return UINT32_MAX;
    return (uint32_t)(word + 0.5);
}

bool ec_ad9850_set_frequency(ec_ad9850_t *d, double hz, uint8_t phase)
{
    if (!valid(d) || hz < 0.0 || hz > (double)d->reference_hz * 0.5) {
        return false;
    }
    return write_frame(d, ec_ad9850_frequency_word(d, hz),
                       (uint8_t)((phase & 0x1fu) << 3));
}

bool ec_ad9850_power_down(ec_ad9850_t *d)
{
    return write_frame(d, 0u, (uint8_t)(1u << 2));
}
