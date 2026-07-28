#ifndef EC_G_MEASUREMENT_APP_H
#define EC_G_MEASUREMENT_APP_H

#include "ec_periodic_signal_analyzer.h"
#include "ec_stm32h7_dual_adc_dma.h"

typedef struct {
    ec_periodic_signal_analyzer_t analyzer;
    ec_periodic_signal_result_t result;
    float raw_to_input_volts;
    size_t channel_count;
    size_t channel_index;
    ec_stm32h7_dual_adc_dma_t *adc_stream;
    volatile uint32_t process_call_count;
    volatile uint32_t completed_analysis_count;
    volatile uint32_t analysis_error_count;
    volatile uint32_t last_analysis_time_ms;
    volatile uint32_t maximum_analysis_time_ms;
    bool initialized;
} ec_g_measurement_app_t;

extern ec_g_measurement_app_t g_g_measurement_app;

bool ec_g_measurement_app_init(
    float raw_to_input_volts,
    size_t channel_count,
    size_t channel_index,
    ec_stm32h7_dual_adc_dma_t *adc_stream);

/*
 * Feed each available DMA block. Returns true only when this call completed
 * one new 4096-point result.
 */
bool ec_g_measurement_app_process_interleaved_u16(
    const uint16_t *samples,
    size_t frame_count,
    float sample_rate_hz);

void ec_g_measurement_app_reset(void);

#endif
