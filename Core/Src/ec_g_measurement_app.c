#include "ec_g_measurement_app.h"

#include "stm32h7xx_hal.h"

#define EC_G_MINIMUM_FREQUENCY_HZ 10000.0f
#define EC_G_MAXIMUM_FREQUENCY_HZ 500000.0f
/*
 * 16 ADC codes are below 1 mV with the present direct 3.15 V / 16-bit
 * conversion. The calibrated front-end will later change input-referred
 * volts/code, but the raw threshold remains a useful noise guard.
 */
#define EC_G_MINIMUM_COMPONENT_PEAK_RAW 16.0f

ec_g_measurement_app_t g_g_measurement_app;

bool ec_g_measurement_app_init(
    float raw_to_input_volts,
    size_t channel_count,
    size_t channel_index,
    ec_stm32h7_dual_adc_dma_t *adc_stream)
{
    ec_g_measurement_app_t *app = &g_g_measurement_app;

    if (raw_to_input_volts <= 0.0f ||
        channel_count == 0u ||
        channel_index >= channel_count ||
        !adc_stream ||
        !ec_periodic_signal_analyzer_init(
            &app->analyzer,
            EC_G_MINIMUM_FREQUENCY_HZ,
            EC_G_MAXIMUM_FREQUENCY_HZ,
            EC_G_MINIMUM_COMPONENT_PEAK_RAW)) {
        return false;
    }

    app->raw_to_input_volts = raw_to_input_volts;
    app->channel_count = channel_count;
    app->channel_index = channel_index;
    app->adc_stream = adc_stream;
    app->process_call_count = 0u;
    app->completed_analysis_count = 0u;
    app->analysis_error_count = 0u;
    app->last_analysis_time_ms = 0u;
    app->maximum_analysis_time_ms = 0u;
    app->initialized = true;
    return true;
}

bool ec_g_measurement_app_process_interleaved_u16(
    const uint16_t *samples,
    size_t frame_count,
    float sample_rate_hz)
{
    ec_g_measurement_app_t *app = &g_g_measurement_app;
    ec_periodic_signal_result_t next_result;
    uint32_t start_tick;
    uint32_t elapsed;

    if (!app->initialized || !samples ||
        frame_count == 0u || sample_rate_hz <= 0.0f) {
        return false;
    }
    app->process_call_count++;
    (void)ec_periodic_signal_analyzer_push_interleaved_u16(
        &app->analyzer,
        samples,
        frame_count,
        app->channel_count,
        app->channel_index);
    if (!ec_periodic_signal_analyzer_ready(&app->analyzer)) {
        return false;
    }

    if (!ec_stm32h7_dual_adc_dma_pause_trigger(
            app->adc_stream)) {
        app->analysis_error_count++;
    }
    start_tick = HAL_GetTick();
    if (!ec_periodic_signal_analyzer_analyze(
            &app->analyzer,
            sample_rate_hz,
            app->raw_to_input_volts,
            &next_result)) {
        app->analysis_error_count++;
        ec_periodic_signal_analyzer_reset_capture(
            &app->analyzer);
        (void)ec_stm32h7_dual_adc_dma_resume_trigger(
            app->adc_stream);
        return false;
    }
    /*
     * Publish only a fully calculated result.  The FFT takes much longer
     * than this structure copy, so debugger expressions no longer spend
     * most of their time observing a half-cleared result.
     */
    app->result = next_result;
    elapsed = HAL_GetTick() - start_tick;
    app->last_analysis_time_ms = elapsed;
    if (elapsed > app->maximum_analysis_time_ms) {
        app->maximum_analysis_time_ms = elapsed;
    }
    app->completed_analysis_count++;
    if (!ec_stm32h7_dual_adc_dma_resume_trigger(
            app->adc_stream)) {
        app->analysis_error_count++;
    }
    return true;
}

void ec_g_measurement_app_reset(void)
{
    if (!g_g_measurement_app.initialized) return;
    ec_periodic_signal_analyzer_reset_capture(
        &g_g_measurement_app.analyzer);
}
