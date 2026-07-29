#include "ec_hmi.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define EC_HMI_END_BYTE  0xFFu

static uint32_t enter_critical(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void leave_critical(uint32_t primask)
{
    if (primask == 0u) __enable_irq();
}

static void parser_reset(ec_hmi_t *hmi)
{
    hmi->rx_length = 0u;
    hmi->binary_command = 0u;
    hmi->ff_count = 0u;
    hmi->parser_last_tick = HAL_GetTick();
}

void ec_hmi_reset_parser(ec_hmi_t *hmi)
{
    uint32_t primask;

    if (!hmi) return;

    primask = enter_critical();
    parser_reset(hmi);
    hmi->start_requested = 0u;
    hmi->pause_requested = 0u;
    hmi->b0_requested = 0u;
    hmi->b1_requested = 0u;
    hmi->b2_requested = 0u;
    hmi->back_requested = 0u;
    leave_critical(primask);
}

static void set_line_command(ec_hmi_t *hmi)
{
    hmi->rx_line[hmi->rx_length] = '\0';

    if (strcmp((const char *)hmi->rx_line, "start") == 0) {
        hmi->start_requested = 1u;
        hmi->start_event_count++;
    } else if (strcmp((const char *)hmi->rx_line, "pause") == 0) {
        hmi->pause_requested = 1u;
    } else if (strcmp((const char *)hmi->rx_line, "b0") == 0) {
        hmi->b0_requested = 1u;
        hmi->b0_event_count++;
    } else if (strcmp((const char *)hmi->rx_line, "b1") == 0) {
        hmi->b1_requested = 1u;
        hmi->b1_event_count++;
    } else if (strcmp((const char *)hmi->rx_line, "b2") == 0) {
        hmi->b2_requested = 1u;
        hmi->b2_event_count++;
    } else if (strcmp((const char *)hmi->rx_line, "back") == 0) {
        hmi->back_requested = 1u;
        hmi->back_event_count++;
    }
    hmi->rx_length = 0u;
}

static void feed_byte(ec_hmi_t *hmi, uint8_t byte)
{
    const uint32_t now = HAL_GetTick();

    if (hmi->binary_command != 0u &&
        (uint32_t)(now - hmi->parser_last_tick) > 20u) {
        hmi->binary_command = 0u;
        hmi->rx_length = 0u;
    }
    hmi->parser_last_tick = now;

    /* Compatible with the verified TJC scripts: printh 62 30 / 62 31. */
    if (hmi->binary_command != 0u) {
        if (byte == 0x62u) return;
        if (byte == 0x30u) {
            hmi->b0_requested = 1u;
            hmi->b0_event_count++;
            hmi->binary_command = 0u;
            return;
        }
        if (byte == 0x31u) {
            hmi->b1_requested = 1u;
            hmi->b1_event_count++;
            hmi->binary_command = 0u;
            return;
        }
        if (byte == 0x32u) {
            hmi->b2_requested = 1u;
            hmi->b2_event_count++;
            hmi->binary_command = 0u;
            return;
        }
        if (hmi->rx_length < EC_HMI_RX_LINE_SIZE - 1u) {
            hmi->rx_line[hmi->rx_length++] = 'b';
        }
        hmi->binary_command = 0u;
    } else if (byte == 0x62u) {
        hmi->binary_command = 1u;
        return;
    }

    if (byte == '\r') return;
    if (byte == '\n') {
        set_line_command(hmi);
        return;
    }
    if (byte == EC_HMI_END_BYTE) {
        hmi->ff_count++;
        if (hmi->ff_count >= 3u) parser_reset(hmi);
        return;
    }

    hmi->ff_count = 0u;
    if (hmi->rx_length < EC_HMI_RX_LINE_SIZE - 1u) {
        hmi->rx_line[hmi->rx_length++] = byte;
        hmi->rx_line[hmi->rx_length] = '\0';
    } else {
        hmi->rx_length = 0u;
    }

    /* Also accept the verified scripts that do not append CR/LF. */
    if ((hmi->rx_length == 5u &&
         memcmp(hmi->rx_line, "start", 5u) == 0) ||
        (hmi->rx_length == 5u &&
         memcmp(hmi->rx_line, "pause", 5u) == 0) ||
        (hmi->rx_length == 4u &&
         memcmp(hmi->rx_line, "back", 4u) == 0) ||
        (hmi->rx_length == 2u &&
         (memcmp(hmi->rx_line, "b0", 2u) == 0 ||
          memcmp(hmi->rx_line, "b1", 2u) == 0 ||
          memcmp(hmi->rx_line, "b2", 2u) == 0))) {
        set_line_command(hmi);
    }
}

bool ec_hmi_init(ec_hmi_t *hmi, UART_HandleTypeDef *uart)
{
    if (!hmi || !uart) return false;

    memset(hmi, 0, sizeof(*hmi));
    hmi->uart = uart;
    parser_reset(hmi);
    /*
     * Match the repeatedly verified lcd_demo receive path. RX is polled
     * from ec_hmi_service(); TX remains interrupt-driven and non-blocking.
     */
    return true;
}

size_t ec_hmi_queue_free(const ec_hmi_t *hmi)
{
    if (!hmi || hmi->tx_count > EC_HMI_TX_QUEUE_DEPTH) return 0u;
    return EC_HMI_TX_QUEUE_DEPTH - hmi->tx_count;
}

bool ec_hmi_tx_idle(const ec_hmi_t *hmi)
{
    return hmi && !hmi->tx_busy && hmi->tx_count == 0u;
}

void ec_hmi_discard_pending_tx(ec_hmi_t *hmi)
{
    uint32_t primask;

    if (!hmi) return;

    primask = enter_critical();
    if (hmi->tx_busy && hmi->tx_count > 0u) {
        /*
         * Keep only the frame currently owned by HAL_UART_Transmit_IT().
         * Its buffer must remain valid until the completion callback.
         */
        hmi->tx_head =
            (uint8_t)((hmi->tx_tail + 1u) %
                      EC_HMI_TX_QUEUE_DEPTH);
        hmi->tx_count = 1u;
    } else {
        hmi->tx_head = hmi->tx_tail;
        hmi->tx_count = 0u;
        hmi->tx_busy = false;
    }
    leave_critical(primask);
}

bool ec_hmi_send_command(ec_hmi_t *hmi, const char *format, ...)
{
    char command[EC_HMI_TX_FRAME_SIZE - 3u];
    va_list arguments;
    int command_length;
    uint32_t primask;
    uint8_t slot;

    if (!hmi || !hmi->uart || !format) return false;

    va_start(arguments, format);
    command_length =
        vsnprintf(command, sizeof(command), format, arguments);
    va_end(arguments);
    if (command_length <= 0 ||
        command_length >= (int)sizeof(command)) {
        return false;
    }

    primask = enter_critical();
    if (hmi->tx_count >= EC_HMI_TX_QUEUE_DEPTH) {
        hmi->dropped_command_count++;
        leave_critical(primask);
        return false;
    }

    slot = hmi->tx_head;
    memcpy(hmi->tx_frames[slot],
           command,
           (size_t)command_length);
    hmi->tx_frames[slot][command_length] = EC_HMI_END_BYTE;
    hmi->tx_frames[slot][command_length + 1] = EC_HMI_END_BYTE;
    hmi->tx_frames[slot][command_length + 2] = EC_HMI_END_BYTE;
    hmi->tx_lengths[slot] = (uint16_t)(command_length + 3);
    hmi->tx_head =
        (uint8_t)((slot + 1u) % EC_HMI_TX_QUEUE_DEPTH);
    hmi->tx_count++;
    leave_critical(primask);
    return true;
}

bool ec_hmi_set_text(ec_hmi_t *hmi,
                     const char *control,
                     const char *text)
{
    if (!control || !text) return false;
    return ec_hmi_send_command(
        hmi, "%s.txt=\"%s\"", control, text);
}

bool ec_hmi_switch_page(ec_hmi_t *hmi, uint8_t page)
{
    return ec_hmi_send_command(hmi, "page %u", page);
}

void ec_hmi_service(ec_hmi_t *hmi)
{
    uint32_t primask;
    uint8_t slot;
    uint16_t length;

    if (!hmi || !hmi->uart) return;
    hmi->service_count++;

    /*
     * Same receive strategy as lcd_demo: clear a stale overrun, then drain
     * every available byte. This automatically remains armed after every
     * page transition and therefore supports unlimited repeated presses.
     */
    if (__HAL_UART_GET_FLAG(hmi->uart, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(hmi->uart);
        hmi->uart_error_count++;
        parser_reset(hmi);
    }
    while (__HAL_UART_GET_FLAG(hmi->uart, UART_FLAG_RXNE)) {
        const uint8_t byte =
            (uint8_t)(hmi->uart->Instance->RDR);
        hmi->rx_byte_count++;
        feed_byte(hmi, byte);
    }

    primask = enter_critical();
    if (hmi->tx_busy || hmi->tx_count == 0u) {
        leave_critical(primask);
        return;
    }
    slot = hmi->tx_tail;
    length = hmi->tx_lengths[slot];
    hmi->tx_busy = true;
    leave_critical(primask);

    if (HAL_UART_Transmit_IT(
            hmi->uart,
            hmi->tx_frames[slot],
            length) != HAL_OK) {
        primask = enter_critical();
        hmi->tx_busy = false;
        leave_critical(primask);
    }
}

void ec_hmi_uart_tx_complete_callback(ec_hmi_t *hmi,
                                      UART_HandleTypeDef *uart)
{
    if (!hmi || uart != hmi->uart || !hmi->tx_busy) return;

    if (hmi->tx_count > 0u) {
        hmi->tx_tail =
            (uint8_t)((hmi->tx_tail + 1u) %
                      EC_HMI_TX_QUEUE_DEPTH);
        hmi->tx_count--;
    }
    hmi->tx_busy = false;
}

void ec_hmi_uart_rx_complete_callback(ec_hmi_t *hmi,
                                      UART_HandleTypeDef *uart)
{
    if (!hmi || uart != hmi->uart) return;

    /* Compatibility only; normal HMI reception uses polling in service(). */
    hmi->rx_byte_count++;
    feed_byte(hmi, hmi->rx_byte);
}

void ec_hmi_uart_error_callback(ec_hmi_t *hmi,
                                UART_HandleTypeDef *uart)
{
    if (!hmi || uart != hmi->uart) return;

    hmi->uart_error_count++;
    parser_reset(hmi);
    /* Polling RX in ec_hmi_service() needs no receive transaction restart. */
}

static bool take_flag(volatile uint8_t *flag)
{
    uint32_t primask;
    bool result;

    primask = enter_critical();
    result = *flag != 0u;
    *flag = 0u;
    leave_critical(primask);
    return result;
}

bool ec_hmi_take_start_request(ec_hmi_t *hmi)
{
    return hmi ? take_flag(&hmi->start_requested) : false;
}

bool ec_hmi_take_pause_request(ec_hmi_t *hmi)
{
    return hmi ? take_flag(&hmi->pause_requested) : false;
}

bool ec_hmi_take_b0_request(ec_hmi_t *hmi)
{
    return hmi ? take_flag(&hmi->b0_requested) : false;
}

bool ec_hmi_take_b1_request(ec_hmi_t *hmi)
{
    return hmi ? take_flag(&hmi->b1_requested) : false;
}

bool ec_hmi_take_b2_request(ec_hmi_t *hmi)
{
    return hmi ? take_flag(&hmi->b2_requested) : false;
}

bool ec_hmi_take_back_request(ec_hmi_t *hmi)
{
    return hmi ? take_flag(&hmi->back_requested) : false;
}
