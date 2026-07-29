#ifndef EC_SIGNAL_HMI_H
#define EC_SIGNAL_HMI_H

#include "ec_hmi.h"

#define EC_SIGNAL_HMI_PAGE_G_WAVEFORM   0u
#define EC_SIGNAL_HMI_PAGE_MENU EC_SIGNAL_HMI_PAGE_G_WAVEFORM
#define EC_SIGNAL_HMI_PAGE_MEASUREMENT  1u
#define EC_SIGNAL_HMI_PAGE_SWEEP EC_SIGNAL_HMI_PAGE_G_WAVEFORM
#define EC_SIGNAL_HMI_SWEEP_TEXT_COUNT  9u

/*
 * The verified HMI project uses component w0 with numeric component ID 2.
 * If w0 is deleted and recreated in the HMI editor, recheck this ID.
 */
#define EC_SIGNAL_HMI_WAVEFORM_ID       2u
#define EC_SIGNAL_HMI_WAVEFORM_CHANNEL  0u

typedef struct {
    ec_hmi_t hmi;
    uint8_t current_page;
    uint32_t refresh_period_ms;
    uint32_t last_refresh_tick;
    uint32_t page_ready_tick;
    uint32_t transition_tick;
    uint8_t transition_target_page;
    uint8_t transition_phase;
    uint8_t rebuild_text_index;
    float frequency_hz;
    float gain_db;
    float phase_deg;
    float reference_rms_v;
    float test_rms_v;
    bool measurement_valid;
    bool page1_force_refresh;
    bool page2_clear_pending;
    volatile uint8_t waveform_period_request;
    bool initialized;
} ec_signal_hmi_t;

bool ec_signal_hmi_init(ec_signal_hmi_t *display,
                        UART_HandleTypeDef *uart,
                        uint32_t refresh_period_ms);

/*
 * Publish the newest dual-channel measurement. This only copies values;
 * UART output is performed later by ec_signal_hmi_service().
 */
void ec_signal_hmi_publish(ec_signal_hmi_t *display,
                           float frequency_hz,
                           float gain_db,
                           float phase_deg,
                           float reference_rms_v,
                           float test_rms_v,
                           bool valid);

/*
 * Call frequently from the main loop. It handles b0/b1/back, tracks the
 * current screen page and performs non-blocking page-1 refreshes.
 */
void ec_signal_hmi_service(ec_signal_hmi_t *display);

uint8_t ec_signal_hmi_current_page(
    const ec_signal_hmi_t *display);
bool ec_signal_hmi_take_waveform_period_request(
    ec_signal_hmi_t *display,
    uint8_t *period_count);

/*
 * Page-2 interfaces for the later sweep state machine.
 * Text index 0..8 addresses t0..t8. Waveform values are 0..255.
 * A false return means the command queue is busy; retry on a later loop.
 */
bool ec_signal_hmi_set_sweep_text(ec_signal_hmi_t *display,
                                  uint8_t text_index,
                                  const char *text);
bool ec_signal_hmi_clear_sweep_curve(ec_signal_hmi_t *display);
bool ec_signal_hmi_add_sweep_point(ec_signal_hmi_t *display,
                                   uint8_t value);
bool ec_signal_hmi_draw_sweep_line(ec_signal_hmi_t *display,
                                   uint16_t x1,
                                   uint16_t y1,
                                   uint16_t x2,
                                   uint16_t y2,
                                   uint16_t color);

void ec_signal_hmi_uart_tx_complete_callback(
    ec_signal_hmi_t *display,
    UART_HandleTypeDef *uart);
void ec_signal_hmi_uart_rx_complete_callback(
    ec_signal_hmi_t *display,
    UART_HandleTypeDef *uart);
void ec_signal_hmi_uart_error_callback(
    ec_signal_hmi_t *display,
    UART_HandleTypeDef *uart);

#endif
