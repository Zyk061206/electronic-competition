#ifndef EC_G_MEASUREMENT_APP_H
#define EC_G_MEASUREMENT_APP_H

#include "ec_periodic_signal_analyzer.h"
#include "ec_stm32h7_dual_adc_dma.h"

#define EC_G_VALIDATION_RATE_COUNT       3u
#define EC_G_CAPTURES_PER_RATE           3u

typedef struct {
    ec_periodic_signal_analyzer_t analyzer;
    ec_periodic_signal_result_t result;
    ec_periodic_signal_result_t capture_results[
        EC_G_VALIDATION_RATE_COUNT][EC_G_CAPTURES_PER_RATE];
    ec_periodic_signal_result_t rate_consensus[
        EC_G_VALIDATION_RATE_COUNT];
    float raw_to_input_volts;
    float requested_sample_rates_hz[
        EC_G_VALIDATION_RATE_COUNT];
    uint32_t timer_clock_hz;
    size_t channel_count;
    size_t channel_index;
    ec_stm32h7_dual_adc_dma_t *adc_stream;
    volatile uint32_t process_call_count;
    volatile uint32_t capture_attempt_count;
    volatile uint32_t completed_analysis_count;
    volatile uint32_t analysis_error_count;
    volatile uint32_t alias_rejection_count;
    volatile uint32_t validation_failure_count;
    volatile uint32_t rate_switch_error_count;
    volatile uint32_t last_analysis_time_ms;
    volatile uint32_t maximum_analysis_time_ms;
    volatile float last_max_frequency_delta_hz;
    volatile uint8_t valid_capture_count_by_rate[
        EC_G_VALIDATION_RATE_COUNT];
    uint8_t active_rate_index;
    uint8_t captures_at_active_rate;
    uint8_t discard_blocks_remaining;
    bool sequence_active;
    bool initialized;
} ec_g_measurement_app_t;

extern ec_g_measurement_app_t g_g_measurement_app;

bool ec_g_measurement_app_init(
    float raw_to_input_volts,
    size_t channel_count,
    size_t channel_index,
    ec_stm32h7_dual_adc_dma_t *adc_stream,
    uint32_t timer_clock_hz,
    const float *requested_sample_rates_hz,
    size_t sample_rate_count);

/*
 * Feed each available DMA block. One measurement automatically collects
 * three captures at each of three nearby sample rates. Returns true only
 * after a cross-rate-validated result (or a rejected invalid result) has
 * been published.
 */
bool ec_g_measurement_app_process_interleaved_u16(
    const uint16_t *samples,
    size_t frame_count,
    float sample_rate_hz);

void ec_g_measurement_app_reset(void);

#endif
