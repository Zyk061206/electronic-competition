#ifndef EC_G_WAVEFORM_HMI_H
#define EC_G_WAVEFORM_HMI_H

#include "ec_g_measurement_app.h"
#include "ec_signal_hmi.h"

#define EC_G_WAVEFORM_SCREEN_WIDTH  320u
#define EC_G_WAVEFORM_SCREEN_HEIGHT 200u
#define EC_G_WAVEFORM_TEXT_COUNT      9u
#define EC_G_WAVEFORM_TEXT_LENGTH    40u

typedef enum {
    EC_G_WAVEFORM_IDLE = 0,
    EC_G_WAVEFORM_CLEAR,
    EC_G_WAVEFORM_ADD_POINTS,
    EC_G_WAVEFORM_WRITE_TEXT
} ec_g_waveform_draw_state_t;

typedef struct {
    ec_signal_hmi_t *display;
    ec_g_measurement_app_t *measurement;
    uint8_t period_count;
    uint8_t previous_page;
    uint8_t text_index;
    uint16_t point_index;
    uint16_t y[EC_G_WAVEFORM_SCREEN_WIDTH];
    char text[EC_G_WAVEFORM_TEXT_COUNT]
             [EC_G_WAVEFORM_TEXT_LENGTH];
    uint32_t last_analysis_count;
    uint32_t last_draw_tick;
    ec_g_waveform_draw_state_t state;
    volatile uint32_t redraw_request_count;
    volatile uint32_t completed_draw_count;
    volatile uint32_t command_retry_count;
    volatile uint32_t invalid_result_count;
    bool force_redraw;
    bool initialized;
} ec_g_waveform_hmi_t;

extern ec_g_waveform_hmi_t g_g_waveform_hmi;

bool ec_g_waveform_hmi_init(
    ec_signal_hmi_t *display,
    ec_g_measurement_app_t *measurement);
void ec_g_waveform_hmi_service(void);

#endif
