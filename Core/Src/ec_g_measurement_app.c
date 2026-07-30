#include "ec_g_measurement_app.h"

#include "ec_frontend_calibration.h"
#include "stm32h7xx_hal.h"

#include <math.h>
#include <string.h>

#define EC_G_MINIMUM_FREQUENCY_HZ 10000.0f
#define EC_G_MAXIMUM_FREQUENCY_HZ 500000.0f
/*
 * 16 ADC codes are below 1 mV at the ADC input with the present
 * 3.30 V / 16-bit conversion. The frequency-dependent front-end correction
 * is deliberately applied after this raw-domain noise guard.
 */
#define EC_G_MINIMUM_COMPONENT_PEAK_RAW 16.0f
#define EC_G_FUNDAMENTAL_MATCH_TOLERANCE_HZ 2000.0f
#define EC_G_COMPONENT_MATCH_TOLERANCE_HZ   3000.0f

ec_g_measurement_app_t g_g_measurement_app;

static float median_float(float *values, uint8_t count)
{
    uint8_t index;

    for (index = 1u; index < count; ++index) {
        const float value = values[index];
        uint8_t insert = index;

        while (insert > 0u &&
               values[insert - 1u] > value) {
            values[insert] = values[insert - 1u];
            insert--;
        }
        values[insert] = value;
    }
    if (count == 0u) return 0.0f;
    if ((count & 1u) != 0u) {
        return values[count / 2u];
    }
    return 0.5f *
        (values[count / 2u - 1u] +
         values[count / 2u]);
}

static uint32_t result_signature(
    const ec_periodic_signal_result_t *result)
{
    uint32_t signature;
    uint8_t index;

    if (!result || !result->valid ||
        result->component_count == 0u) {
        return 0u;
    }
    signature = result->component_count;
    for (index = 0u;
         index < result->component_count;
         ++index) {
        signature =
            (signature << 6u) |
            (uint32_t)result->components[index].harmonic_order;
    }
    return signature;
}

static float total_component_peak(
    const ec_periodic_signal_result_t *result)
{
    float total = 0.0f;
    uint8_t index;

    if (!result) return 0.0f;
    for (index = 0u;
         index < result->component_count;
         ++index) {
        total += result->components[index].peak_v;
    }
    return total;
}

static const ec_periodic_component_t *find_component(
    const ec_periodic_signal_result_t *result,
    uint8_t harmonic_order)
{
    uint8_t index;

    if (!result || !result->valid) return NULL;
    for (index = 0u;
         index < result->component_count;
         ++index) {
        if (result->components[index].harmonic_order ==
            harmonic_order) {
            return &result->components[index];
        }
    }
    return NULL;
}

static bool build_rate_consensus(
    const ec_periodic_signal_result_t *captures,
    uint8_t capture_count,
    ec_periodic_signal_result_t *consensus,
    uint8_t *valid_capture_count)
{
    uint32_t best_signature = 0u;
    uint8_t best_signature_count = 0u;
    float best_signature_peak = 0.0f;
    float fundamental_values[EC_G_CAPTURES_PER_RATE];
    uint8_t matching_count = 0u;
    uint8_t template_index = 0u;
    float median_fundamental;
    float closest_distance = INFINITY;
    uint8_t candidate;
    uint8_t component_index;

    if (!captures || !consensus ||
        capture_count == 0u ||
        capture_count > EC_G_CAPTURES_PER_RATE) {
        return false;
    }
    memset(consensus, 0, sizeof(*consensus));
    if (valid_capture_count) *valid_capture_count = 0u;

    for (candidate = 0u;
         candidate < capture_count;
         ++candidate) {
        const uint32_t signature =
            result_signature(&captures[candidate]);
        uint8_t signature_count = 0u;
        float signature_peak = 0.0f;
        uint8_t other;

        if (signature == 0u) continue;
        for (other = 0u; other < capture_count; ++other) {
            if (result_signature(&captures[other]) ==
                signature) {
                signature_count++;
                signature_peak +=
                    total_component_peak(
                        &captures[other]);
            }
        }
        if (signature_count > best_signature_count ||
            (signature_count == best_signature_count &&
             signature_peak > best_signature_peak)) {
            best_signature = signature;
            best_signature_count = signature_count;
            best_signature_peak = signature_peak;
        }
    }
    if (best_signature == 0u ||
        best_signature_count == 0u) {
        return false;
    }

    for (candidate = 0u;
         candidate < capture_count;
         ++candidate) {
        if (result_signature(&captures[candidate]) ==
            best_signature) {
            fundamental_values[matching_count++] =
                captures[candidate].fundamental_hz;
        }
    }
    median_fundamental =
        median_float(fundamental_values, matching_count);

    for (candidate = 0u;
         candidate < capture_count;
         ++candidate) {
        float distance;

        if (result_signature(&captures[candidate]) !=
            best_signature) {
            continue;
        }
        distance = fabsf(
            captures[candidate].fundamental_hz -
            median_fundamental);
        if (distance < closest_distance) {
            closest_distance = distance;
            template_index = candidate;
        }
    }

    *consensus = captures[template_index];
    consensus->fundamental_hz = median_fundamental;
    consensus->sampled_vpp_v = 0.0f;
    consensus->sampled_true_rms_v = 0.0f;

    {
        float values[EC_G_CAPTURES_PER_RATE];
        uint8_t count = 0u;

        for (candidate = 0u;
             candidate < capture_count;
             ++candidate) {
            if (result_signature(&captures[candidate]) ==
                best_signature) {
                values[count++] =
                    captures[candidate].sampled_vpp_v;
            }
        }
        consensus->sampled_vpp_v =
            median_float(values, count);
    }
    {
        float values[EC_G_CAPTURES_PER_RATE];
        uint8_t count = 0u;

        for (candidate = 0u;
             candidate < capture_count;
             ++candidate) {
            if (result_signature(&captures[candidate]) ==
                best_signature) {
                values[count++] =
                    captures[candidate].
                        sampled_true_rms_v;
            }
        }
        consensus->sampled_true_rms_v =
            median_float(values, count);
    }

    for (component_index = 0u;
         component_index < consensus->component_count;
         ++component_index) {
        ec_periodic_component_t *component =
            &consensus->components[component_index];
        float peak_values[EC_G_CAPTURES_PER_RATE];
        float observed_values[EC_G_CAPTURES_PER_RATE];
        uint8_t value_count = 0u;

        for (candidate = 0u;
             candidate < capture_count;
             ++candidate) {
            const ec_periodic_component_t *captured_component;

            if (result_signature(&captures[candidate]) !=
                best_signature) {
                continue;
            }
            captured_component =
                find_component(
                    &captures[candidate],
                    component->harmonic_order);
            if (!captured_component) continue;
            peak_values[value_count] =
                captured_component->peak_v;
            observed_values[value_count] =
                captured_component->observed_frequency_hz;
            value_count++;
        }
        component->peak_v =
            median_float(peak_values, value_count);
        component->observed_frequency_hz =
            median_float(observed_values, value_count);
        component->frequency_hz =
            median_fundamental *
            (float)component->harmonic_order;
    }
    consensus->valid = true;
    ec_frontend_calibration_recalculate(consensus);
    if (valid_capture_count) {
        *valid_capture_count = matching_count;
    }
    return true;
}

static bool merge_cross_rate_consensus(
    const ec_periodic_signal_result_t *rate_results,
    ec_periodic_signal_result_t *merged,
    float *validation_pair_delta_hz)
{
    float best_pair_delta_hz = INFINITY;
    float average_fundamental;
    uint8_t source_rate_index = 0u;
    uint8_t check_rate_index = 0u;
    uint8_t first_rate_index;
    uint8_t second_rate_index;
    uint8_t source_component_index;
    uint8_t merged_component_count = 0u;

    if (!rate_results || !merged) return false;
    memset(merged, 0, sizeof(*merged));
    if (validation_pair_delta_hz) {
        *validation_pair_delta_hz = 0.0f;
    }

    /*
     * Use a two-out-of-three decision. A legitimate high-frequency input can
     * occasionally make one FFT capture choose a wrong peak, but two nearby
     * sample rates still agree. A >=1 MHz alias moves by about 17 kHz between
     * every adjacent rate, so no pair passes the 2 kHz tolerance.
     */
    for (first_rate_index = 0u;
         first_rate_index + 1u <
             EC_G_VALIDATION_RATE_COUNT;
         ++first_rate_index) {
        for (second_rate_index =
                 (uint8_t)(first_rate_index + 1u);
             second_rate_index <
                 EC_G_VALIDATION_RATE_COUNT;
             ++second_rate_index) {
            float delta_hz;

            if (!rate_results[first_rate_index].valid ||
                rate_results[first_rate_index].
                    component_count == 0u ||
                !rate_results[second_rate_index].valid ||
                rate_results[second_rate_index].
                    component_count == 0u) {
                continue;
            }
            delta_hz = fabsf(
                rate_results[first_rate_index].
                    fundamental_hz -
                rate_results[second_rate_index].
                    fundamental_hz);
            if (delta_hz < best_pair_delta_hz) {
                best_pair_delta_hz = delta_hz;
                source_rate_index = first_rate_index;
                check_rate_index = second_rate_index;
            }
        }
    }
    if (!isfinite(best_pair_delta_hz)) {
        return false;
    }
    if (validation_pair_delta_hz) {
        *validation_pair_delta_hz =
            best_pair_delta_hz;
    }
    if (best_pair_delta_hz >
        EC_G_FUNDAMENTAL_MATCH_TOLERANCE_HZ) {
        return false;
    }
    average_fundamental =
        0.5f *
        (rate_results[source_rate_index].fundamental_hz +
         rate_results[check_rate_index].fundamental_hz);

    *merged = rate_results[source_rate_index];
    merged->component_count = 0u;
    merged->fundamental_hz = average_fundamental;

    for (source_component_index = 0u;
         source_component_index <
             rate_results[source_rate_index].
                 component_count;
         ++source_component_index) {
        const ec_periodic_component_t *source_component =
            &rate_results[source_rate_index].
                components[source_component_index];
        const ec_periodic_component_t *check_component =
            find_component(
                &rate_results[check_rate_index],
                source_component->harmonic_order);

        if (!check_component ||
            fabsf(
                source_component->observed_frequency_hz -
                check_component->observed_frequency_hz) >
                EC_G_COMPONENT_MATCH_TOLERANCE_HZ) {
            continue;
        }
        if (merged_component_count >=
            EC_PERIODIC_ANALYZER_MAX_COMPONENTS) {
            break;
        }

        merged->components[merged_component_count] =
            *source_component;
        /*
         * Keep the robust three-capture median amplitude from the source
         * rate. The other rate validates component identity only, avoiding
         * a small sample-rate-dependent ADC gain bias.
         */
        merged->components[merged_component_count].
            observed_frequency_hz =
                0.5f *
                (source_component->observed_frequency_hz +
                 check_component->observed_frequency_hz);
        merged->components[merged_component_count].
            frequency_hz =
                average_fundamental *
                (float)source_component->harmonic_order;
        merged_component_count++;
    }

    merged->component_count = merged_component_count;
    if (merged_component_count == 0u ||
        merged->components[0u].harmonic_order != 1u) {
        memset(merged, 0, sizeof(*merged));
        return false;
    }
    merged->valid = true;
    ec_frontend_calibration_recalculate(merged);
    return true;
}

static bool set_active_rate(
    ec_g_measurement_app_t *app,
    uint8_t rate_index)
{
    if (!app ||
        rate_index >= EC_G_VALIDATION_RATE_COUNT ||
        !ec_stm32h7_dual_adc_dma_set_sample_rate(
            app->adc_stream,
            app->timer_clock_hz,
            app->requested_sample_rates_hz[rate_index],
            NULL)) {
        if (app) app->rate_switch_error_count++;
        return false;
    }
    app->active_rate_index = rate_index;
    app->captures_at_active_rate = 0u;
    /*
     * The DMA stream is continuous. Discard one complete half after changing
     * TIM3 so every accepted sample in the next FFT snapshot has the new,
     * uniform cadence.
     */
    app->discard_blocks_remaining = 1u;
    ec_periodic_signal_analyzer_reset_capture(
        &app->analyzer);
    return true;
}

static bool publish_invalid(
    ec_g_measurement_app_t *app)
{
    memset(&app->result, 0, sizeof(app->result));
    app->sequence_active = false;
    app->completed_analysis_count++;
    return true;
}

bool ec_g_measurement_app_init(
    float raw_to_input_volts,
    size_t channel_count,
    size_t channel_index,
    ec_stm32h7_dual_adc_dma_t *adc_stream,
    uint32_t timer_clock_hz,
    const float *requested_sample_rates_hz,
    size_t sample_rate_count)
{
    ec_g_measurement_app_t *app = &g_g_measurement_app;
    size_t rate_index;

    if (raw_to_input_volts <= 0.0f ||
        channel_count == 0u ||
        channel_index >= channel_count ||
        !adc_stream ||
        timer_clock_hz == 0u ||
        !requested_sample_rates_hz ||
        sample_rate_count != EC_G_VALIDATION_RATE_COUNT) {
        return false;
    }
    for (rate_index = 0u;
         rate_index < sample_rate_count;
         ++rate_index) {
        if (requested_sample_rates_hz[rate_index] <=
            2.0f * EC_G_MAXIMUM_FREQUENCY_HZ) {
            return false;
        }
    }

    memset(app, 0, sizeof(*app));
    if (!ec_periodic_signal_analyzer_init(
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
    app->timer_clock_hz = timer_clock_hz;
    for (rate_index = 0u;
         rate_index < sample_rate_count;
         ++rate_index) {
        app->requested_sample_rates_hz[rate_index] =
            requested_sample_rates_hz[rate_index];
    }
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

    if (!app->initialized || !app->sequence_active ||
        !samples || frame_count == 0u ||
        sample_rate_hz <= 0.0f) {
        return false;
    }
    app->process_call_count++;
    if (app->discard_blocks_remaining > 0u) {
        app->discard_blocks_remaining--;
        return false;
    }

    (void)ec_periodic_signal_analyzer_push_interleaved_u16(
        &app->analyzer,
        samples,
        frame_count,
        app->channel_count,
        app->channel_index);
    if (!ec_periodic_signal_analyzer_ready(&app->analyzer)) {
        return false;
    }

    start_tick = HAL_GetTick();
    if (!ec_periodic_signal_analyzer_analyze(
            &app->analyzer,
            sample_rate_hz,
            app->raw_to_input_volts,
            &next_result)) {
        app->analysis_error_count++;
        ec_stm32h7_dual_adc_dma_discard_ready(
            app->adc_stream);
        ec_periodic_signal_analyzer_reset_capture(
            &app->analyzer);
        return false;
    }
    /*
     * The 4096-point FFT is much longer than one DMA half period. Pending
     * ready bits accumulated during the FFT are stale and their buffers may
     * already be in the next overwrite cycle. Drop those notifications so
     * the next repeat starts only after a new half-complete callback.
     */
    ec_stm32h7_dual_adc_dma_discard_ready(
        app->adc_stream);
    elapsed = HAL_GetTick() - start_tick;
    app->last_analysis_time_ms = elapsed;
    if (elapsed > app->maximum_analysis_time_ms) {
        app->maximum_analysis_time_ms = elapsed;
    }
    app->capture_attempt_count++;

    if (next_result.valid) {
        ec_frontend_calibration_apply(&next_result);
    }
    app->capture_results[app->active_rate_index]
        [app->captures_at_active_rate] = next_result;
    app->captures_at_active_rate++;

    if (app->captures_at_active_rate <
        EC_G_CAPTURES_PER_RATE) {
        return false;
    }

    {
        uint8_t valid_capture_count = 0u;

        (void)build_rate_consensus(
            app->capture_results[app->active_rate_index],
            EC_G_CAPTURES_PER_RATE,
            &app->rate_consensus[
                app->active_rate_index],
            &valid_capture_count);
        app->valid_capture_count_by_rate[
            app->active_rate_index] =
                valid_capture_count;
    }

    if (app->active_rate_index + 1u <
        EC_G_VALIDATION_RATE_COUNT) {
        if (!set_active_rate(
                app,
                (uint8_t)(app->active_rate_index + 1u))) {
            return publish_invalid(app);
        }
        return false;
    }

    {
        ec_periodic_signal_result_t verified_result;
        float maximum_frequency_delta_hz = 0.0f;
        const bool verified =
            merge_cross_rate_consensus(
                app->rate_consensus,
                &verified_result,
                &maximum_frequency_delta_hz);

        app->last_max_frequency_delta_hz =
            maximum_frequency_delta_hz;
        if (!verified) {
            uint8_t valid_rate_count = 0u;
            uint8_t rate_index;

            for (rate_index = 0u;
                 rate_index <
                     EC_G_VALIDATION_RATE_COUNT;
                 ++rate_index) {
                if (app->rate_consensus[
                        rate_index].valid) {
                    valid_rate_count++;
                }
            }
            if (valid_rate_count >= 2u &&
                maximum_frequency_delta_hz >
                    EC_G_FUNDAMENTAL_MATCH_TOLERANCE_HZ) {
                app->alias_rejection_count++;
            } else {
                app->validation_failure_count++;
            }
            memset(
                &verified_result,
                0,
                sizeof(verified_result));
        }

        /*
         * Always restore the primary rate for the next request. A restore
         * failure is recorded, but the just-completed verified result remains
         * useful and is still published.
         */
        (void)set_active_rate(app, 0u);
        app->sequence_active = false;
        app->result = verified_result;
        app->completed_analysis_count++;
        return true;
    }
}

void ec_g_measurement_app_reset(void)
{
    ec_g_measurement_app_t *app = &g_g_measurement_app;

    if (!app->initialized) return;
    memset(
        app->capture_results,
        0,
        sizeof(app->capture_results));
    memset(
        app->rate_consensus,
        0,
        sizeof(app->rate_consensus));
    memset(
        (void *)app->valid_capture_count_by_rate,
        0,
        sizeof(app->valid_capture_count_by_rate));
    app->last_max_frequency_delta_hz = 0.0f;
    app->sequence_active = true;
    if (!set_active_rate(app, 0u)) {
        (void)publish_invalid(app);
    }
}
