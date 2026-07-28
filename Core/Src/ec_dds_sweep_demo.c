#include "ec_dds_sweep_demo.h"

#include "ec_board_ad9850.h"
#include "ec_dual_signal_analysis.h"

#include <stdio.h>
#include <string.h>

#define EC_DDS_SWEEP_START_HZ       200.0
#define EC_DDS_SWEEP_STOP_HZ     200000.0
#define EC_DDS_SWEEP_POINT_COUNT EC_DDS_SWEEP_DEMO_POINT_COUNT
#define EC_DDS_SWEEP_DWELL_MS         50u
#define EC_DDS_SWEEP_WRITE_REPEATS     2u
#define EC_DDS_SWEEP_WRITE_GAP_MS      1u
#define EC_DDS_SWEEP_IDLE_HZ         1000.0
#define EC_DDS_SWEEP_TEXT_PERIOD_MS   100u
#define EC_DDS_SWEEP_SAMPLES_PER_CYCLE  8.0f
#define EC_DDS_SWEEP_MIN_SAMPLE_RATE_HZ 6400.0f
#define EC_DDS_SWEEP_MAX_SAMPLE_RATE_HZ 800000.0f
#define EC_DDS_SWEEP_SETTLE_MS             5u
#define EC_DDS_SWEEP_MIN_RMS_RAW         64.0f
#define EC_DDS_SWEEP_MAX_MEASUREMENT_RETRIES 3u
#define EC_DDS_SWEEP_RETRY_DISCARD_BLOCKS    2u

ec_dds_sweep_demo_t g_dds_sweep_demo;

static bool set_frequency(void *user, double frequency_hz)
{
    ec_dds_sweep_demo_t *demo =
        (ec_dds_sweep_demo_t *)user;
    float requested_rate;
    float difference;
    float actual_rate;

    if (!demo || !ec_board_ad9850_set(frequency_hz, 0u)) {
        return false;
    }

    requested_rate =
        (float)frequency_hz *
        EC_DDS_SWEEP_SAMPLES_PER_CYCLE;
    if (requested_rate <
        EC_DDS_SWEEP_MIN_SAMPLE_RATE_HZ) {
        requested_rate =
            EC_DDS_SWEEP_MIN_SAMPLE_RATE_HZ;
    }
    if (requested_rate >
        EC_DDS_SWEEP_MAX_SAMPLE_RATE_HZ) {
        requested_rate =
            EC_DDS_SWEEP_MAX_SAMPLE_RATE_HZ;
    }

    difference =
        requested_rate - demo->requested_sample_rate_hz;
    if (difference < 0.0f) difference = -difference;
    if (difference < 0.5f) {
        /*
         * Consecutive high-frequency points can share the capped sample
         * rate. The previous measurement paused TIM3, so explicitly resume
         * it even though PSC/ARR do not need to change.
         */
        if (!ec_stm32h7_dual_adc_dma_resume_trigger(
                demo->adc_stream)) {
            demo->sample_rate_error_count++;
            return false;
        }
        return true;
    }

    demo->requested_sample_rate_hz = requested_rate;
    if (!ec_stm32h7_dual_adc_dma_set_sample_rate(
            demo->adc_stream,
            demo->timer_clock_hz,
            requested_rate,
            &actual_rate)) {
        demo->sample_rate_error_count++;
        return false;
    }
    demo->actual_sample_rate_hz = actual_rate;
    demo->sample_rate_update_count++;
    return true;
}

static void restore_idle_output(ec_dds_sweep_demo_t *demo)
{
    float actual_rate;

    ec_dds_sweep_cancel(&demo->sweep);
    if (ec_board_ad9850_start(EC_DDS_SWEEP_IDLE_HZ, 0u)) {
        demo->restore_count++;
    }
    demo->requested_sample_rate_hz =
        demo->idle_sample_rate_hz;
    if (ec_stm32h7_dual_adc_dma_set_sample_rate(
            demo->adc_stream,
            demo->timer_clock_hz,
            demo->idle_sample_rate_hz,
            &actual_rate)) {
        demo->actual_sample_rate_hz = actual_rate;
        demo->sample_rate_update_count++;
    } else {
        demo->sample_rate_error_count++;
    }
}

static void publish_next_text(ec_dds_sweep_demo_t *demo,
                              uint32_t now)
{
    char text[32];
    uint8_t index = demo->text_index;

    if ((uint32_t)(now - demo->last_text_tick) <
        EC_DDS_SWEEP_TEXT_PERIOD_MS) {
        return;
    }

    switch (index) {
    case 0u:
        (void)snprintf(text, sizeof(text), "DDS SWEEP");
        break;
    case 1u:
        (void)snprintf(
            text, sizeof(text), "F=%luHz",
            (unsigned long)(
                demo->sweep.current_frequency_hz + 0.5));
        break;
    case 2u:
        (void)snprintf(
            text, sizeof(text), "P=%u/%u",
            (unsigned int)(demo->sweep.point_index + 1u),
            (unsigned int)demo->sweep.point_count);
        break;
    case 3u:
        (void)snprintf(text, sizeof(text), "200Hz-200kHz");
        break;
    case 4u:
        (void)snprintf(text, sizeof(text), "LOG 320PTS");
        break;
    default:
        if (demo->sweep.state == EC_DDS_SWEEP_COMPLETE) {
            (void)snprintf(text, sizeof(text), "DONE");
        } else if (demo->sweep.state == EC_DDS_SWEEP_ERROR) {
            (void)snprintf(text, sizeof(text), "DDS ERROR");
        } else {
            (void)snprintf(text, sizeof(text), "RUN");
        }
        break;
    }

    if (ec_signal_hmi_set_sweep_text(
            demo->display, index, text)) {
        demo->text_index = (uint8_t)((index + 1u) % 6u);
        demo->last_text_tick = now;
    }
}

static uint16_t gain_curve_y(float gain_db, bool valid)
{
    float y;

    if (!valid) return 199u;
    if (gain_db > 2.5f) gain_db = 2.5f;
    if (gain_db < -22.0f) gain_db = -22.0f;
    /* +2.5 dB -> y=0, 0 dB -> y=20, -22 dB -> y=196. */
    y = 20.0f - gain_db * 8.0f;
    if (y < 0.0f) y = 0.0f;
    if (y > 199.0f) y = 199.0f;
    return (uint16_t)(y + 0.5f);
}

static void plot_measured_curve(ec_dds_sweep_demo_t *demo)
{
    uint16_t x;
    uint16_t y;
    uint16_t previous_x;
    uint16_t previous_y;
    bool valid;

    if (demo->next_plot_index >= demo->measured_point_count ||
        demo->next_plot_index >= demo->sweep.point_count) {
        return;
    }

    x = demo->next_plot_index;
    valid = demo->point_valid[x] != 0u;
    y = gain_curve_y(demo->gain_db[x], valid);
    previous_x = (x > 0u) ? (uint16_t)(x - 1u) : x;
    previous_y = (x > 0u) ? demo->last_plot_y : y;

    if (ec_signal_hmi_draw_sweep_line(
            demo->display,
            (valid && demo->last_plot_valid) ? previous_x : x,
            (valid && demo->last_plot_valid) ? previous_y : y,
            x,
            y,
            valid ? 65535u : 63488u)) {
        demo->last_plot_y = y;
        demo->last_plot_valid = valid;
        demo->next_plot_index++;
        demo->plotted_point_count++;
    } else {
        demo->plot_retry_count++;
    }
}

bool ec_dds_sweep_demo_init(
    ec_signal_hmi_t *display,
    ec_stm32h7_dual_adc_dma_t *adc_stream,
    uint32_t timer_clock_hz,
    float idle_sample_rate_hz)
{
    if (!display || !adc_stream ||
        timer_clock_hz == 0u ||
        idle_sample_rate_hz <= 0.0f ||
        !ec_dds_sweep_init(
            &g_dds_sweep_demo.sweep,
            set_frequency,
            &g_dds_sweep_demo,
            EC_DDS_SWEEP_START_HZ,
            EC_DDS_SWEEP_STOP_HZ,
            EC_DDS_SWEEP_POINT_COUNT,
            EC_DDS_SWEEP_DWELL_MS,
            EC_DDS_SWEEP_WRITE_REPEATS,
            EC_DDS_SWEEP_WRITE_GAP_MS)) {
        return false;
    }

    ec_dds_sweep_set_external_advance(
        &g_dds_sweep_demo.sweep, true);
    g_dds_sweep_demo.display = display;
    g_dds_sweep_demo.adc_stream = adc_stream;
    g_dds_sweep_demo.timer_clock_hz = timer_clock_hz;
    g_dds_sweep_demo.idle_sample_rate_hz =
        idle_sample_rate_hz;
    g_dds_sweep_demo.requested_sample_rate_hz =
        idle_sample_rate_hz;
    g_dds_sweep_demo.actual_sample_rate_hz =
        idle_sample_rate_hz;
    g_dds_sweep_demo.sample_rate_update_count = 0u;
    g_dds_sweep_demo.sample_rate_error_count = 0u;
    g_dds_sweep_demo.previous_page =
        ec_signal_hmi_current_page(display);
    g_dds_sweep_demo.text_index = 0u;
    g_dds_sweep_demo.next_plot_index = 0u;
    g_dds_sweep_demo.last_plot_y = 0u;
    g_dds_sweep_demo.last_plot_valid = false;
    g_dds_sweep_demo.last_text_tick = 0u;
    g_dds_sweep_demo.page_entry_count = 0u;
    g_dds_sweep_demo.restore_count = 0u;
    g_dds_sweep_demo.plotted_point_count = 0u;
    g_dds_sweep_demo.plot_retry_count = 0u;
    memset(g_dds_sweep_demo.gain_db, 0,
           sizeof(g_dds_sweep_demo.gain_db));
    memset(g_dds_sweep_demo.reference_rms_raw, 0,
           sizeof(g_dds_sweep_demo.reference_rms_raw));
    memset(g_dds_sweep_demo.test_rms_raw, 0,
           sizeof(g_dds_sweep_demo.test_rms_raw));
    memset(g_dds_sweep_demo.reference_vpp_raw, 0,
           sizeof(g_dds_sweep_demo.reference_vpp_raw));
    memset(g_dds_sweep_demo.test_vpp_raw, 0,
           sizeof(g_dds_sweep_demo.test_vpp_raw));
    memset(g_dds_sweep_demo.point_valid, 0,
           sizeof(g_dds_sweep_demo.point_valid));
    g_dds_sweep_demo.acquisition_point = UINT16_MAX;
    g_dds_sweep_demo.measurement_not_before_tick = 0u;
    g_dds_sweep_demo.discard_blocks_remaining = 0u;
    g_dds_sweep_demo.measurement_retry_count = 0u;
    g_dds_sweep_demo.waiting_for_measurement = false;
    g_dds_sweep_demo.discarded_block_count = 0u;
    g_dds_sweep_demo.measured_point_count = 0u;
    g_dds_sweep_demo.invalid_point_count = 0u;
    g_dds_sweep_demo.analysis_error_count = 0u;
    g_dds_sweep_demo.measurement_retry_total = 0u;
    g_dds_sweep_demo.retry_exhausted_count = 0u;
    g_dds_sweep_demo.trigger_pause_error_count = 0u;
    g_dds_sweep_demo.valid_attempt_count_by_half[0] = 0u;
    g_dds_sweep_demo.valid_attempt_count_by_half[1] = 0u;
    g_dds_sweep_demo.invalid_attempt_count_by_half[0] = 0u;
    g_dds_sweep_demo.invalid_attempt_count_by_half[1] = 0u;
    g_dds_sweep_demo.last_analysis_half = 0u;
    g_dds_sweep_demo.snapshot_overflow_count = 0u;
    g_dds_sweep_demo.last_reference_rms_raw = 0.0f;
    g_dds_sweep_demo.last_test_rms_raw = 0.0f;
    g_dds_sweep_demo.initialized = true;
    return true;
}

void ec_dds_sweep_demo_service(void)
{
    ec_dds_sweep_demo_t *demo = &g_dds_sweep_demo;
    uint32_t now;
    uint8_t page;

    if (!demo->initialized) return;

    now = HAL_GetTick();
    page = ec_signal_hmi_current_page(demo->display);

    if (page == EC_SIGNAL_HMI_PAGE_SWEEP &&
        demo->previous_page != EC_SIGNAL_HMI_PAGE_SWEEP) {
        demo->page_entry_count++;
        demo->text_index = 0u;
        demo->next_plot_index = 0u;
        demo->last_plot_y = 0u;
        demo->last_plot_valid = false;
        demo->plotted_point_count = 0u;
        demo->plot_retry_count = 0u;
        memset(demo->gain_db, 0, sizeof(demo->gain_db));
        memset(demo->reference_rms_raw, 0,
               sizeof(demo->reference_rms_raw));
        memset(demo->test_rms_raw, 0,
               sizeof(demo->test_rms_raw));
        memset(demo->reference_vpp_raw, 0,
               sizeof(demo->reference_vpp_raw));
        memset(demo->test_vpp_raw, 0,
               sizeof(demo->test_vpp_raw));
        memset(demo->point_valid, 0,
               sizeof(demo->point_valid));
        demo->acquisition_point = UINT16_MAX;
        demo->discard_blocks_remaining = 0u;
        demo->measurement_retry_count = 0u;
        demo->waiting_for_measurement = false;
        demo->discarded_block_count = 0u;
        demo->measured_point_count = 0u;
        demo->invalid_point_count = 0u;
        demo->analysis_error_count = 0u;
        demo->measurement_retry_total = 0u;
        demo->retry_exhausted_count = 0u;
        demo->trigger_pause_error_count = 0u;
        demo->valid_attempt_count_by_half[0] = 0u;
        demo->valid_attempt_count_by_half[1] = 0u;
        demo->invalid_attempt_count_by_half[0] = 0u;
        demo->invalid_attempt_count_by_half[1] = 0u;
        demo->last_analysis_half = 0u;
        demo->snapshot_overflow_count = 0u;
        demo->last_reference_rms_raw = 0.0f;
        demo->last_test_rms_raw = 0.0f;
        demo->last_text_tick = now -
            EC_DDS_SWEEP_TEXT_PERIOD_MS;
        if (ec_board_ad9850_start(
                EC_DDS_SWEEP_START_HZ, 0u)) {
            (void)ec_dds_sweep_start(&demo->sweep,
                                     HAL_GetTick());
        } else {
            demo->sweep.state = EC_DDS_SWEEP_ERROR;
        }
    } else if (page != EC_SIGNAL_HMI_PAGE_SWEEP &&
               demo->previous_page ==
                   EC_SIGNAL_HMI_PAGE_SWEEP) {
        restore_idle_output(demo);
    }

    demo->previous_page = page;
    if (page != EC_SIGNAL_HMI_PAGE_SWEEP) return;

    ec_dds_sweep_service(&demo->sweep, now);
    if (demo->sweep.state == EC_DDS_SWEEP_DWELLING &&
        demo->acquisition_point != demo->sweep.point_index) {
        demo->acquisition_point = demo->sweep.point_index;
        demo->measurement_not_before_tick =
            now + EC_DDS_SWEEP_SETTLE_MS;
        demo->discard_blocks_remaining = 1u;
        demo->measurement_retry_count = 0u;
        demo->waiting_for_measurement = true;
    }
    plot_measured_curve(demo);
    publish_next_text(demo, now);
}

bool ec_dds_sweep_demo_process_adc_block(
    const uint32_t *packed_frames,
    size_t frame_count,
    float sample_rate_hz,
    unsigned int half_index)
{
    ec_dds_sweep_demo_t *demo = &g_dds_sweep_demo;
    ec_dual_signal_result_t result = {0};
    const uint16_t *samples;
    uint16_t point;
    uint16_t reference_min = UINT16_MAX;
    uint16_t reference_max = 0u;
    uint16_t test_min = UINT16_MAX;
    uint16_t test_max = 0u;
    size_t frame;

    if (!demo->initialized ||
        ec_signal_hmi_current_page(demo->display) !=
            EC_SIGNAL_HMI_PAGE_SWEEP) {
        return false;
    }

    /*
     * Page 2 owns ADC blocks. Blocks received while changing frequency,
     * during settling, or after the point result is ready are intentionally
     * consumed without running the expensive continuous analyzer.
     */
    if (!packed_frames || frame_count == 0u ||
        sample_rate_hz <= 0.0f ||
        demo->sweep.state != EC_DDS_SWEEP_DWELLING ||
        !demo->waiting_for_measurement) {
        demo->discarded_block_count++;
        return true;
    }

    if ((int32_t)(HAL_GetTick() -
                  demo->measurement_not_before_tick) < 0) {
        demo->discarded_block_count++;
        return true;
    }
    if (demo->discard_blocks_remaining > 0u) {
        demo->discard_blocks_remaining--;
        demo->discarded_block_count++;
        return true;
    }

    point = demo->sweep.point_index;
    if (frame_count > EC_DDS_SWEEP_DEMO_CAPTURE_FRAMES) {
        demo->snapshot_overflow_count++;
        demo->invalid_point_count++;
        demo->analysis_error_count++;
        demo->gain_db[point] = -60.0f;
        demo->point_valid[point] = 0u;
        demo->measured_point_count++;
        demo->waiting_for_measurement = false;
        (void)ec_dds_sweep_advance(
            &demo->sweep, HAL_GetTick());
        return true;
    }

    if (!ec_stm32h7_dual_adc_dma_pause_trigger(
            demo->adc_stream)) {
        demo->trigger_pause_error_count++;
    }
    memcpy(demo->capture_buffer,
           packed_frames,
           frame_count * sizeof(uint32_t));
    samples = (const uint16_t *)(const void *)
        demo->capture_buffer;
    for (frame = 0u; frame < frame_count; ++frame) {
        const uint16_t reference =
            samples[frame * 2u];
        const uint16_t test =
            samples[frame * 2u + 1u];
        if (reference < reference_min) reference_min = reference;
        if (reference > reference_max) reference_max = reference;
        if (test < test_min) test_min = test;
        if (test > test_max) test_max = test;
    }
    if (point >= EC_DDS_SWEEP_POINT_COUNT ||
        !ec_dual_signal_analyze_interleaved_u16(
            samples,
            frame_count,
            2u,
            0u,
            1u,
            sample_rate_hz,
            (float)demo->sweep.current_frequency_hz,
            EC_DDS_SWEEP_MIN_RMS_RAW,
            &result) ||
        !result.valid) {
        demo->analysis_error_count++;
        if (half_index < 2u) {
            demo->invalid_attempt_count_by_half[half_index]++;
        }
        demo->last_reference_rms_raw =
            result.reference_fundamental_rms_raw;
        demo->last_test_rms_raw =
            result.test_fundamental_rms_raw;

        if (point < EC_DDS_SWEEP_POINT_COUNT &&
            demo->measurement_retry_count <
                EC_DDS_SWEEP_MAX_MEASUREMENT_RETRIES) {
            demo->measurement_retry_count++;
            demo->measurement_retry_total++;
            /*
             * Pausing immediately after one DMA half completes can make a
             * one-block discard return to the same half on every retry.
             * Discard two blocks so the retry uses the opposite half and
             * cannot become phase-locked to a consistently stale half.
             */
            demo->discard_blocks_remaining =
                EC_DDS_SWEEP_RETRY_DISCARD_BLOCKS;
            demo->measurement_not_before_tick =
                HAL_GetTick() + EC_DDS_SWEEP_SETTLE_MS;
            if (!ec_stm32h7_dual_adc_dma_resume_trigger(
                    demo->adc_stream)) {
                demo->trigger_pause_error_count++;
            }
            return true;
        }

        if (point < EC_DDS_SWEEP_POINT_COUNT) {
            demo->gain_db[point] = -60.0f;
            demo->point_valid[point] = 0u;
        }
        demo->invalid_point_count++;
        demo->retry_exhausted_count++;
    } else {
        demo->gain_db[point] = result.gain_db;
        demo->point_valid[point] = 1u;
        if (half_index < 2u) {
            demo->valid_attempt_count_by_half[half_index]++;
        }
    }
    demo->last_analysis_half = half_index;
    demo->last_reference_rms_raw =
        result.reference_fundamental_rms_raw;
    demo->last_test_rms_raw =
        result.test_fundamental_rms_raw;
    if (point < EC_DDS_SWEEP_POINT_COUNT) {
        demo->reference_rms_raw[point] =
            result.reference_fundamental_rms_raw;
        demo->test_rms_raw[point] =
            result.test_fundamental_rms_raw;
        demo->reference_vpp_raw[point] =
            (uint16_t)(reference_max - reference_min);
        demo->test_vpp_raw[point] =
            (uint16_t)(test_max - test_min);
    }

    demo->measured_point_count++;
    demo->waiting_for_measurement = false;
    (void)ec_dds_sweep_advance(&demo->sweep, HAL_GetTick());
    return true;
}
