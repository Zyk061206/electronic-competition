#ifndef EC_G_VGUS_DISPLAY_H
#define EC_G_VGUS_DISPLAY_H

#include "ec_g_measurement_app.h"
#include "ec_vgus.h"

#include <stdbool.h>
#include <stdint.h>

#define EC_G_VGUS_CURVE_POINTS 320u

typedef enum {
    EC_G_VGUS_BOOT_CLEAR_WAVEFORM = 0,
    EC_G_VGUS_BOOT_CLEAR_SPECTRUM,
    EC_G_VGUS_BOOT_PERIOD,
    EC_G_VGUS_BOOT_STATUS,
    EC_G_VGUS_IDLE,
    EC_G_VGUS_SEND_ANALYZING,
    EC_G_VGUS_WAIT_ANALYSIS,
    EC_G_VGUS_WRITE_SUMMARY,
    EC_G_VGUS_WRITE_COMPONENTS,
    EC_G_VGUS_CLEAR_WAVEFORM,
    EC_G_VGUS_WRITE_WAVEFORM,
    EC_G_VGUS_CLEAR_SPECTRUM,
    EC_G_VGUS_WRITE_SPECTRUM,
    EC_G_VGUS_WRITE_RESULT_STATUS,
    EC_G_VGUS_WRITE_PERIOD_ONLY
} ec_g_vgus_state_t;

typedef struct {
    ec_vgus_t *vgus;
    ec_g_measurement_app_t *measurement;
    ec_periodic_signal_result_t snapshot;
    uint16_t waveform[EC_G_VGUS_CURVE_POINTS];
    uint16_t spectrum[EC_G_VGUS_CURVE_POINTS];
    uint32_t requested_analysis_count;
    uint8_t period_count;
    uint8_t prepared_period_count;
    uint8_t curve_frame_index;
    ec_g_vgus_state_t state;
    volatile uint32_t start_request_count;
    volatile uint32_t period_toggle_count;
    volatile uint32_t completed_refresh_count;
    volatile uint32_t completed_waveform_redraw_count;
    volatile uint32_t invalid_result_count;
    volatile uint32_t command_retry_count;
    volatile uint32_t last_displayed_analysis_count;
    volatile uint16_t last_vpp_mv_x10;
    volatile uint16_t last_rms_mv_x10;
    volatile uint16_t last_fundamental_khz_x100;
    volatile uint16_t last_component_khz_x100[3];
    volatile uint16_t last_component_mv_x10[3];
    volatile uint8_t last_component_count;
    volatile uint8_t last_sent_period_count;
    volatile bool displayed_result_valid;
    bool start_pending;
    bool period_dirty;
    bool waveform_only;
    bool has_snapshot;
    bool initialized;
} ec_g_vgus_display_t;

bool ec_g_vgus_display_init(
    ec_g_vgus_display_t *display,
    ec_vgus_t *vgus,
    ec_g_measurement_app_t *measurement);
void ec_g_vgus_display_request_measurement(
    ec_g_vgus_display_t *display);
void ec_g_vgus_display_toggle_period(
    ec_g_vgus_display_t *display);
bool ec_g_vgus_display_analysis_requested(
    const ec_g_vgus_display_t *display);
void ec_g_vgus_display_service(
    ec_g_vgus_display_t *display);

#endif
