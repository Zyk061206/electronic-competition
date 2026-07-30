#include "ec_vgus.h"

#include <string.h>

#define EC_VGUS_HEADER_0             0xA5u
#define EC_VGUS_HEADER_1             0x5Au
#define EC_VGUS_COMMAND_WRITE_REG    0x80u
#define EC_VGUS_COMMAND_WRITE_VAR    0x82u
#define EC_VGUS_COMMAND_WRITE_CURVE  0x84u
#define EC_VGUS_CURVE_CLEAR_REGISTER 0xEBu

static bool start_frame(ec_vgus_t *vgus, size_t length)
{
    HAL_StatusTypeDef status;

    if (!vgus || !vgus->initialized || !vgus->uart ||
        length == 0u || length > sizeof(vgus->tx_buffer)) {
        return false;
    }
    if (vgus->tx_busy) {
        vgus->busy_reject_count++;
        return false;
    }

    vgus->tx_busy = true;
    status = HAL_UART_Transmit_IT(
        vgus->uart, vgus->tx_buffer, (uint16_t)length);
    if (status != HAL_OK) {
        vgus->tx_busy = false;
        vgus->start_error_count++;
        return false;
    }

    vgus->started_frame_count++;
    vgus->transmitted_byte_count += (uint32_t)length;
    return true;
}

bool ec_vgus_init(ec_vgus_t *vgus,
                  UART_HandleTypeDef *uart)
{
    if (!vgus || !uart) return false;
    memset(vgus, 0, sizeof(*vgus));
    vgus->uart = uart;
    vgus->initialized = true;
    return true;
}

bool ec_vgus_tx_idle(const ec_vgus_t *vgus)
{
    return vgus && vgus->initialized && !vgus->tx_busy;
}

bool ec_vgus_write_u16(ec_vgus_t *vgus,
                       uint16_t variable_address,
                       uint16_t value)
{
    return ec_vgus_write_words(
        vgus, variable_address, &value, 1u);
}

bool ec_vgus_write_u32(ec_vgus_t *vgus,
                       uint16_t variable_address,
                       uint32_t value)
{
    const uint16_t words[2] = {
        (uint16_t)(value >> 16),
        (uint16_t)(value & 0xFFFFu)
    };

    return ec_vgus_write_words(
        vgus, variable_address, words, 2u);
}

bool ec_vgus_write_words(ec_vgus_t *vgus,
                         uint16_t variable_address,
                         const uint16_t *words,
                         size_t word_count)
{
    size_t index;
    const size_t byte_count = 2u * word_count;
    const size_t frame_length = 6u + byte_count;

    if (!vgus || !words || word_count == 0u ||
        byte_count > 251u ||
        frame_length > sizeof(vgus->tx_buffer)) {
        return false;
    }
    if (vgus->tx_busy) {
        vgus->busy_reject_count++;
        return false;
    }

    vgus->tx_buffer[0] = EC_VGUS_HEADER_0;
    vgus->tx_buffer[1] = EC_VGUS_HEADER_1;
    vgus->tx_buffer[2] =
        (uint8_t)(3u + byte_count);
    vgus->tx_buffer[3] = EC_VGUS_COMMAND_WRITE_VAR;
    vgus->tx_buffer[4] =
        (uint8_t)(variable_address >> 8);
    vgus->tx_buffer[5] =
        (uint8_t)(variable_address & 0xFFu);
    for (index = 0u; index < word_count; ++index) {
        vgus->tx_buffer[6u + 2u * index] =
            (uint8_t)(words[index] >> 8);
        vgus->tx_buffer[7u + 2u * index] =
            (uint8_t)(words[index] & 0xFFu);
    }
    return start_frame(vgus, frame_length);
}

bool ec_vgus_write_fixed_text(ec_vgus_t *vgus,
                              uint16_t variable_address,
                              const char *ascii,
                              size_t field_bytes)
{
    size_t index;
    size_t length;

    if (!vgus || !ascii || field_bytes == 0u ||
        6u + field_bytes > sizeof(vgus->tx_buffer)) {
        return false;
    }
    if (vgus->tx_busy) {
        vgus->busy_reject_count++;
        return false;
    }

    length = strlen(ascii);
    if (length > field_bytes) length = field_bytes;
    vgus->tx_buffer[0] = EC_VGUS_HEADER_0;
    vgus->tx_buffer[1] = EC_VGUS_HEADER_1;
    vgus->tx_buffer[2] =
        (uint8_t)(3u + field_bytes);
    vgus->tx_buffer[3] = EC_VGUS_COMMAND_WRITE_VAR;
    vgus->tx_buffer[4] =
        (uint8_t)(variable_address >> 8);
    vgus->tx_buffer[5] =
        (uint8_t)(variable_address & 0xFFu);
    for (index = 0u; index < field_bytes; ++index) {
        vgus->tx_buffer[6u + index] =
            (index < length) ? (uint8_t)ascii[index] : 0x20u;
    }
    return start_frame(vgus, 6u + field_bytes);
}

bool ec_vgus_clear_curve(ec_vgus_t *vgus,
                         uint8_t channel_index)
{
    if (!vgus || channel_index > 1u) return false;
    if (vgus->tx_busy) {
        vgus->busy_reject_count++;
        return false;
    }

    vgus->tx_buffer[0] = EC_VGUS_HEADER_0;
    vgus->tx_buffer[1] = EC_VGUS_HEADER_1;
    vgus->tx_buffer[2] = 0x03u;
    vgus->tx_buffer[3] = EC_VGUS_COMMAND_WRITE_REG;
    vgus->tx_buffer[4] = EC_VGUS_CURVE_CLEAR_REGISTER;
    vgus->tx_buffer[5] =
        (channel_index == 0u) ? 0x56u : 0x57u;
    return start_frame(vgus, 6u);
}

bool ec_vgus_write_curve(ec_vgus_t *vgus,
                         uint8_t channel_mask,
                         const uint16_t *samples,
                         size_t sample_count)
{
    size_t index;
    const size_t frame_length = 5u + 2u * sample_count;

    if (!vgus || !samples || channel_mask == 0u ||
        sample_count == 0u ||
        sample_count > EC_VGUS_CURVE_MAX_WORDS ||
        frame_length > sizeof(vgus->tx_buffer)) {
        return false;
    }
    if (vgus->tx_busy) {
        vgus->busy_reject_count++;
        return false;
    }

    vgus->tx_buffer[0] = EC_VGUS_HEADER_0;
    vgus->tx_buffer[1] = EC_VGUS_HEADER_1;
    vgus->tx_buffer[2] =
        (uint8_t)(2u + 2u * sample_count);
    vgus->tx_buffer[3] = EC_VGUS_COMMAND_WRITE_CURVE;
    vgus->tx_buffer[4] = channel_mask;
    for (index = 0u; index < sample_count; ++index) {
        vgus->tx_buffer[5u + 2u * index] =
            (uint8_t)(samples[index] >> 8);
        vgus->tx_buffer[6u + 2u * index] =
            (uint8_t)(samples[index] & 0xFFu);
    }
    return start_frame(vgus, frame_length);
}

void ec_vgus_uart_tx_complete_callback(
    ec_vgus_t *vgus,
    UART_HandleTypeDef *uart)
{
    if (!vgus || !vgus->initialized ||
        uart != vgus->uart) {
        return;
    }
    vgus->tx_busy = false;
    vgus->completed_frame_count++;
}

void ec_vgus_uart_error_callback(
    ec_vgus_t *vgus,
    UART_HandleTypeDef *uart)
{
    if (!vgus || !vgus->initialized ||
        uart != vgus->uart) {
        return;
    }
    vgus->tx_busy = false;
    vgus->uart_error_count++;
}
