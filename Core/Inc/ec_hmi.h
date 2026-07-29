#ifndef EC_HMI_H
#define EC_HMI_H

#include "main.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define EC_HMI_TX_QUEUE_DEPTH  8u
#define EC_HMI_TX_FRAME_SIZE   96u
#define EC_HMI_RX_LINE_SIZE    32u

typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t tx_frames[EC_HMI_TX_QUEUE_DEPTH][EC_HMI_TX_FRAME_SIZE];
    uint16_t tx_lengths[EC_HMI_TX_QUEUE_DEPTH];
    volatile uint8_t tx_head;
    volatile uint8_t tx_tail;
    volatile uint8_t tx_count;
    volatile bool tx_busy;
    volatile uint32_t dropped_command_count;
    volatile uint32_t uart_error_count;
    volatile uint32_t service_count;
    volatile uint32_t rx_byte_count;
    volatile uint32_t start_event_count;
    volatile uint32_t b0_event_count;
    volatile uint32_t b1_event_count;
    volatile uint32_t b2_event_count;
    volatile uint32_t back_event_count;

    uint8_t rx_byte;
    uint8_t rx_line[EC_HMI_RX_LINE_SIZE];
    uint8_t rx_length;
    uint8_t binary_command;
    uint8_t ff_count;
    uint32_t parser_last_tick;
    volatile uint8_t start_requested;
    volatile uint8_t pause_requested;
    volatile uint8_t b0_requested;
    volatile uint8_t b1_requested;
    volatile uint8_t b2_requested;
    volatile uint8_t back_requested;
} ec_hmi_t;

bool ec_hmi_init(ec_hmi_t *hmi, UART_HandleTypeDef *uart);
void ec_hmi_service(ec_hmi_t *hmi);
void ec_hmi_reset_parser(ec_hmi_t *hmi);

bool ec_hmi_send_command(ec_hmi_t *hmi, const char *format, ...);
bool ec_hmi_set_text(ec_hmi_t *hmi,
                     const char *control,
                     const char *text);
bool ec_hmi_switch_page(ec_hmi_t *hmi, uint8_t page);
size_t ec_hmi_queue_free(const ec_hmi_t *hmi);
bool ec_hmi_tx_idle(const ec_hmi_t *hmi);

/*
 * Remove commands that have not started transmitting. If one frame is
 * already in progress it is allowed to finish, then the next queued command
 * will run. Use this before rebuilding a page so stale text writes from the
 * previous page cannot overtake page commands.
 */
void ec_hmi_discard_pending_tx(ec_hmi_t *hmi);

void ec_hmi_uart_tx_complete_callback(ec_hmi_t *hmi,
                                      UART_HandleTypeDef *uart);
void ec_hmi_uart_rx_complete_callback(ec_hmi_t *hmi,
                                      UART_HandleTypeDef *uart);
void ec_hmi_uart_error_callback(ec_hmi_t *hmi,
                                UART_HandleTypeDef *uart);

bool ec_hmi_take_start_request(ec_hmi_t *hmi);
bool ec_hmi_take_pause_request(ec_hmi_t *hmi);
bool ec_hmi_take_b0_request(ec_hmi_t *hmi);
bool ec_hmi_take_b1_request(ec_hmi_t *hmi);
bool ec_hmi_take_b2_request(ec_hmi_t *hmi);
bool ec_hmi_take_back_request(ec_hmi_t *hmi);

#endif
