#ifndef EC_DDS_SWEEP_DEMO_H
#define EC_DDS_SWEEP_DEMO_H

#include "ec_dds_sweep.h"
#include "ec_signal_hmi.h"
#include "ec_stm32h7_dual_adc_dma.h"

#define EC_DDS_SWEEP_DEMO_POINT_COUNT 320u
#define EC_DDS_SWEEP_DEMO_CAPTURE_FRAMES 512u

typedef struct {
    ec_dds_sweep_t sweep;
    ec_signal_hmi_t *display;
    ec_stm32h7_dual_adc_dma_t *adc_stream;
    uint32_t timer_clock_hz;
    float idle_sample_rate_hz;
    volatile float requested_sample_rate_hz;
    volatile float actual_sample_rate_hz;
    volatile uint32_t sample_rate_update_count;
    volatile uint32_t sample_rate_error_count;
    uint8_t previous_page;
    uint8_t text_index;
    uint16_t next_plot_index;
    uint16_t last_plot_y;
    bool last_plot_valid;
    uint32_t last_text_tick;
    volatile uint32_t page_entry_count;
    volatile uint32_t restore_count;
    volatile uint32_t plotted_point_count;
    volatile uint32_t plot_retry_count;
    float gain_db[EC_DDS_SWEEP_DEMO_POINT_COUNT];
    float reference_rms_raw[EC_DDS_SWEEP_DEMO_POINT_COUNT];
    float test_rms_raw[EC_DDS_SWEEP_DEMO_POINT_COUNT];
    uint16_t reference_vpp_raw[EC_DDS_SWEEP_DEMO_POINT_COUNT];
    uint16_t test_vpp_raw[EC_DDS_SWEEP_DEMO_POINT_COUNT];
    uint8_t point_valid[EC_DDS_SWEEP_DEMO_POINT_COUNT];
    uint16_t acquisition_point;
    uint32_t measurement_not_before_tick;
    uint8_t discard_blocks_remaining;
    uint8_t measurement_retry_count;
    bool waiting_for_measurement;
    volatile uint32_t discarded_block_count;
    volatile uint32_t measured_point_count;
    volatile uint32_t invalid_point_count;
    volatile uint32_t analysis_error_count;
    volatile uint32_t measurement_retry_total;
    volatile uint32_t retry_exhausted_count;
    volatile uint32_t trigger_pause_error_count;
    volatile uint32_t valid_attempt_count_by_half[2];
    volatile uint32_t invalid_attempt_count_by_half[2];
    volatile uint32_t last_analysis_half;
    volatile uint32_t snapshot_overflow_count;
    volatile float last_reference_rms_raw;
    volatile float last_test_rms_raw;
    uint32_t capture_buffer[EC_DDS_SWEEP_DEMO_CAPTURE_FRAMES];
    bool initialized;
} ec_dds_sweep_demo_t;

extern ec_dds_sweep_demo_t g_dds_sweep_demo;

bool ec_dds_sweep_demo_init(
    ec_signal_hmi_t *display,
    ec_stm32h7_dual_adc_dma_t *adc_stream,
    uint32_t timer_clock_hz,
    float idle_sample_rate_hz);
void ec_dds_sweep_demo_service(void);
/*
 * Returns true when page-2 sweep logic consumed the DMA block. The caller
 * must then skip the normal continuous measurement path for this block.
 */
bool ec_dds_sweep_demo_process_adc_block(
    const uint32_t *packed_frames,
    size_t frame_count,
    float sample_rate_hz,
    unsigned int half_index);

#endif
