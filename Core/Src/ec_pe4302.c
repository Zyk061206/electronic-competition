#include "ec_pe4302.h"

static bool valid(const ec_pe4302_t *device)
{
    return device && device->latch_enable &&
           device->clock && device->data;
}

static void delay_edge(const ec_pe4302_t *device)
{
    if (device->delay_us) {
        device->delay_us(device->user,
                         device->edge_delay_us ?
                             device->edge_delay_us : 1u);
    }
}

uint8_t ec_pe4302_attenuation_to_code(float attenuation_db)
{
    if (attenuation_db <= 0.0f) return 0u;
    if (attenuation_db >= EC_PE4302_MAX_ATTENUATION_DB) {
        return EC_PE4302_MAX_CODE;
    }
    return (uint8_t)(attenuation_db * 2.0f + 0.5f);
}

float ec_pe4302_code_to_attenuation_db(uint8_t code)
{
    if (code > EC_PE4302_MAX_CODE) {
        code = EC_PE4302_MAX_CODE;
    }
    return (float)code * EC_PE4302_STEP_DB;
}

bool ec_pe4302_init(ec_pe4302_t *device)
{
    if (!valid(device)) return false;

    device->clock(device->user, false);
    device->data(device->user, false);
    device->latch_enable(device->user, false);
    device->current_code = 0u;
    device->initialized = true;
    return true;
}

bool ec_pe4302_set_code(ec_pe4302_t *device, uint8_t code)
{
    uint8_t mask;

    if (!valid(device) || !device->initialized ||
        code > EC_PE4302_MAX_CODE) {
        return false;
    }

    device->clock(device->user, false);
    device->latch_enable(device->user, false);
    delay_edge(device);

    /* The verified reference firmware shifts D5 first and D0 last. */
    for (mask = 0x20u; mask != 0u; mask >>= 1u) {
        device->data(device->user, (code & mask) != 0u);
        delay_edge(device);
        device->clock(device->user, true);
        delay_edge(device);
        device->clock(device->user, false);
    }

    device->data(device->user, false);
    delay_edge(device);
    device->latch_enable(device->user, true);
    delay_edge(device);
    device->latch_enable(device->user, false);
    device->current_code = code;
    return true;
}

bool ec_pe4302_set_attenuation_db(ec_pe4302_t *device,
                                  float attenuation_db)
{
    return ec_pe4302_set_code(
        device,
        ec_pe4302_attenuation_to_code(attenuation_db));
}
