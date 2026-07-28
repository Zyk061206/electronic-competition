#ifndef EC_PE4302_H
#define EC_PE4302_H

#include <stdbool.h>
#include <stdint.h>

#define EC_PE4302_MAX_CODE          63u
#define EC_PE4302_STEP_DB           0.5f
#define EC_PE4302_MAX_ATTENUATION_DB 31.5f

typedef void (*ec_pe4302_pin_write_fn)(void *user, bool level);
typedef void (*ec_pe4302_delay_us_fn)(void *user, uint32_t us);

typedef struct {
    ec_pe4302_pin_write_fn latch_enable;
    ec_pe4302_pin_write_fn clock;
    ec_pe4302_pin_write_fn data;
    ec_pe4302_delay_us_fn delay_us;
    void *user;
    uint16_t edge_delay_us;
    uint8_t current_code;
    bool initialized;
} ec_pe4302_t;

bool ec_pe4302_init(ec_pe4302_t *device);
bool ec_pe4302_set_code(ec_pe4302_t *device, uint8_t code);
bool ec_pe4302_set_attenuation_db(ec_pe4302_t *device,
                                  float attenuation_db);
uint8_t ec_pe4302_attenuation_to_code(float attenuation_db);
float ec_pe4302_code_to_attenuation_db(uint8_t code);

#endif
