#ifndef EC_VGUS_H
#define EC_VGUS_H

#include "stm32h7xx_hal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define EC_VGUS_CURVE_MAX_WORDS 32u
#define EC_VGUS_TX_BUFFER_SIZE  \
    (5u + 2u * EC_VGUS_CURVE_MAX_WORDS)

typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t tx_buffer[EC_VGUS_TX_BUFFER_SIZE];
    volatile bool tx_busy;
    volatile uint32_t started_frame_count;
    volatile uint32_t completed_frame_count;
    volatile uint32_t busy_reject_count;
    volatile uint32_t start_error_count;
    volatile uint32_t uart_error_count;
    volatile uint32_t transmitted_byte_count;
    bool initialized;
} ec_vgus_t;

bool ec_vgus_init(ec_vgus_t *vgus,
                  UART_HandleTypeDef *uart);
bool ec_vgus_tx_idle(const ec_vgus_t *vgus);

bool ec_vgus_write_u16(ec_vgus_t *vgus,
                       uint16_t variable_address,
                       uint16_t value);
bool ec_vgus_write_u32(ec_vgus_t *vgus,
                       uint16_t variable_address,
                       uint32_t value);
bool ec_vgus_write_words(ec_vgus_t *vgus,
                         uint16_t variable_address,
                         const uint16_t *words,
                         size_t word_count);
bool ec_vgus_write_fixed_text(ec_vgus_t *vgus,
                              uint16_t variable_address,
                              const char *ascii,
                              size_t field_bytes);

/*
 * channel_index is 0 or 1. Clear uses VGUS register 0xEB:
 * 0x56 clears channel 0, 0x57 clears channel 1.
 */
bool ec_vgus_clear_curve(ec_vgus_t *vgus,
                         uint8_t channel_index);

/*
 * channel_mask uses bit 0 for curve channel 0 and bit 1 for channel 1.
 * Samples are sent as unsigned big-endian 16-bit values.
 */
bool ec_vgus_write_curve(ec_vgus_t *vgus,
                         uint8_t channel_mask,
                         const uint16_t *samples,
                         size_t sample_count);

void ec_vgus_uart_tx_complete_callback(
    ec_vgus_t *vgus,
    UART_HandleTypeDef *uart);
void ec_vgus_uart_error_callback(
    ec_vgus_t *vgus,
    UART_HandleTypeDef *uart);

#endif
