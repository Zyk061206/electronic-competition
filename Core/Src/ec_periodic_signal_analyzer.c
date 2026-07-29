#include "ec_periodic_signal_analyzer.h"

#include <math.h>
#include <string.h>

#define EC_PI_F 3.14159265358979323846f
#define EC_TWO_PI_F (2.0f * EC_PI_F)
#define EC_PEAK_GUARD_BINS 6u
#define EC_HARMONIC_SEARCH_BINS 3u
#define EC_HARMONIC_MATCH_BINS 4.0f
#define EC_LOG_EPSILON 1.0e-20f

static void fft_radix2(float *real, float *imag, size_t count)
{
    size_t i;
    size_t j = 0u;
    size_t length;

    for (i = 1u; i < count; ++i) {
        size_t bit = count >> 1u;
        while ((j & bit) != 0u) {
            j ^= bit;
            bit >>= 1u;
        }
        j ^= bit;
        if (i < j) {
            const float real_temp = real[i];
            const float imag_temp = imag[i];
            real[i] = real[j];
            imag[i] = imag[j];
            real[j] = real_temp;
            imag[j] = imag_temp;
        }
    }

    for (length = 2u; length <= count; length <<= 1u) {
        const float angle = -EC_TWO_PI_F / (float)length;
        const float step_real = cosf(angle);
        const float step_imag = sinf(angle);
        const size_t half = length >> 1u;
        size_t base;

        for (base = 0u; base < count; base += length) {
            float twiddle_real = 1.0f;
            float twiddle_imag = 0.0f;

            for (j = 0u; j < half; ++j) {
                const size_t even = base + j;
                const size_t odd = even + half;
                const float odd_real =
                    real[odd] * twiddle_real -
                    imag[odd] * twiddle_imag;
                const float odd_imag =
                    real[odd] * twiddle_imag +
                    imag[odd] * twiddle_real;
                const float next_twiddle_real =
                    twiddle_real * step_real -
                    twiddle_imag * step_imag;
                const float next_twiddle_imag =
                    twiddle_imag * step_real +
                    twiddle_real * step_imag;

                real[odd] = real[even] - odd_real;
                imag[odd] = imag[even] - odd_imag;
                real[even] += odd_real;
                imag[even] += odd_imag;
                twiddle_real = next_twiddle_real;
                twiddle_imag = next_twiddle_imag;
            }
        }
    }
}

static float interpolated_bin(const float *spectrum,
                              uint16_t bin)
{
    const float left =
        logf(spectrum[bin - 1u] + EC_LOG_EPSILON);
    const float center =
        logf(spectrum[bin] + EC_LOG_EPSILON);
    const float right =
        logf(spectrum[bin + 1u] + EC_LOG_EPSILON);
    const float denominator =
        left - 2.0f * center + right;
    float offset;

    if (fabsf(denominator) < 1.0e-12f) {
        return (float)bin;
    }
    offset = 0.5f * (left - right) / denominator;
    if (offset > 0.5f) offset = 0.5f;
    if (offset < -0.5f) offset = -0.5f;
    return (float)bin + offset;
}

static float project_peak_raw(const uint16_t *samples,
                              float mean,
                              float frequency_hz,
                              float sample_rate_hz)
{
    const float carrier_step =
        EC_TWO_PI_F * frequency_hz / sample_rate_hz;
    const float carrier_step_real = cosf(carrier_step);
    const float carrier_step_imag = sinf(carrier_step);
    const float window_step =
        EC_TWO_PI_F /
        (float)(EC_PERIODIC_ANALYZER_FFT_SIZE - 1u);
    const float window_step_real = cosf(window_step);
    const float window_step_imag = sinf(window_step);
    float carrier_real = 1.0f;
    float carrier_imag = 0.0f;
    float window_real = 1.0f;
    float window_imag = 0.0f;
    float sum_real = 0.0f;
    float sum_imag = 0.0f;
    float window_sum = 0.0f;
    size_t index;

    for (index = 0u;
         index < EC_PERIODIC_ANALYZER_FFT_SIZE;
         ++index) {
        const float window = 0.5f - 0.5f * window_real;
        const float centered = (float)samples[index] - mean;
        const float next_carrier_real =
            carrier_real * carrier_step_real -
            carrier_imag * carrier_step_imag;
        const float next_carrier_imag =
            carrier_imag * carrier_step_real +
            carrier_real * carrier_step_imag;
        const float next_window_real =
            window_real * window_step_real -
            window_imag * window_step_imag;
        const float next_window_imag =
            window_imag * window_step_real +
            window_real * window_step_imag;

        sum_real += window * centered * carrier_real;
        sum_imag -= window * centered * carrier_imag;
        window_sum += window;
        carrier_real = next_carrier_real;
        carrier_imag = next_carrier_imag;
        window_real = next_window_real;
        window_imag = next_window_imag;
    }

    if (window_sum <= 0.0f) return 0.0f;
    return 2.0f *
        sqrtf(sum_real * sum_real + sum_imag * sum_imag) /
        window_sum;
}

static uint8_t count_harmonic_matches(
    const float *spectrum,
    const uint16_t *selected_bin,
    uint8_t selected_count,
    uint8_t fundamental_index,
    float *matched_amplitude)
{
    const float fundamental_bin =
        interpolated_bin(
            spectrum, selected_bin[fundamental_index]);
    uint8_t matches = 0u;
    uint8_t index;

    *matched_amplitude = 0.0f;
    for (index = 0u; index < selected_count; ++index) {
        const float bin_position =
            interpolated_bin(spectrum, selected_bin[index]);
        const float ratio = bin_position / fundamental_bin;
        const int harmonic = (int)(ratio + 0.5f);

        if (harmonic >= 1 &&
            harmonic <=
                (int)EC_PERIODIC_ANALYZER_MAX_COMPONENTS &&
            fabsf(bin_position -
                  fundamental_bin * (float)harmonic) <=
                EC_HARMONIC_MATCH_BINS) {
            matches++;
            *matched_amplitude +=
                spectrum[selected_bin[index]];
        }
    }
    return matches;
}

static uint16_t strongest_bin_near(
    const float *spectrum,
    float target_bin,
    uint16_t minimum_bin,
    uint16_t maximum_bin)
{
    int32_t first =
        (int32_t)floorf(target_bin) -
        (int32_t)EC_HARMONIC_SEARCH_BINS;
    int32_t last =
        (int32_t)ceilf(target_bin) +
        (int32_t)EC_HARMONIC_SEARCH_BINS;
    uint16_t best_bin = 0u;
    float best_amplitude = 0.0f;
    int32_t bin;

    if (first < (int32_t)minimum_bin) {
        first = (int32_t)minimum_bin;
    }
    if (last > (int32_t)maximum_bin) {
        last = (int32_t)maximum_bin;
    }
    for (bin = first; bin <= last; ++bin) {
        if (spectrum[bin] > best_amplitude) {
            best_amplitude = spectrum[bin];
            best_bin = (uint16_t)bin;
        }
    }
    return best_bin;
}

bool ec_periodic_signal_analyzer_init(
    ec_periodic_signal_analyzer_t *analyzer,
    float minimum_frequency_hz,
    float maximum_frequency_hz,
    float minimum_component_peak_raw)
{
    if (!analyzer || minimum_frequency_hz <= 0.0f ||
        maximum_frequency_hz <= minimum_frequency_hz ||
        minimum_component_peak_raw < 0.0f) {
        return false;
    }

    memset(analyzer, 0, sizeof(*analyzer));
    analyzer->minimum_frequency_hz = minimum_frequency_hz;
    analyzer->maximum_frequency_hz = maximum_frequency_hz;
    analyzer->minimum_component_peak_raw =
        minimum_component_peak_raw;
    analyzer->initialized = true;
    return true;
}

size_t ec_periodic_signal_analyzer_push_interleaved_u16(
    ec_periodic_signal_analyzer_t *analyzer,
    const uint16_t *samples,
    size_t frame_count,
    size_t channel_count,
    size_t channel_index)
{
    size_t consumed = 0u;

    if (!analyzer || !analyzer->initialized || !samples ||
        channel_count == 0u ||
        channel_index >= channel_count) {
        return 0u;
    }
    if (analyzer->capture_ready) {
        analyzer->dropped_frame_count += (uint32_t)frame_count;
        return 0u;
    }

    while (consumed < frame_count &&
           analyzer->fill_count <
               EC_PERIODIC_ANALYZER_FFT_SIZE) {
        analyzer->samples[analyzer->fill_count] =
            samples[consumed * channel_count + channel_index];
        analyzer->fill_count++;
        consumed++;
    }
    if (analyzer->fill_count ==
        EC_PERIODIC_ANALYZER_FFT_SIZE) {
        analyzer->capture_ready = true;
        analyzer->completed_capture_count++;
    }
    if (consumed < frame_count) {
        analyzer->dropped_frame_count +=
            (uint32_t)(frame_count - consumed);
    }
    return consumed;
}

bool ec_periodic_signal_analyzer_ready(
    const ec_periodic_signal_analyzer_t *analyzer)
{
    return analyzer && analyzer->initialized &&
           analyzer->capture_ready;
}

bool ec_periodic_signal_analyzer_analyze(
    ec_periodic_signal_analyzer_t *analyzer,
    float sample_rate_hz,
    float raw_to_volts,
    ec_periodic_signal_result_t *result)
{
    uint64_t sum = 0u;
    float square_sum = 0.0f;
    float window_sum = 0.0f;
    float window_real = 1.0f;
    float window_imag = 0.0f;
    float window_step_real;
    float window_step_imag;
    float effective_maximum_hz;
    uint16_t minimum_bin;
    uint16_t maximum_bin;
    uint16_t minimum_sample = UINT16_MAX;
    uint16_t maximum_sample = 0u;
    uint16_t selected_bin[EC_PERIODIC_ANALYZER_MAX_COMPONENTS] =
        {0u, 0u, 0u};
    uint8_t selected_count = 0u;
    size_t index;

    if (!analyzer || !analyzer->initialized ||
        !analyzer->capture_ready || !result ||
        sample_rate_hz <= 0.0f || raw_to_volts <= 0.0f) {
        return false;
    }

    memset(result, 0, sizeof(*result));
    result->sample_rate_hz = sample_rate_hz;
    result->bin_spacing_hz =
        sample_rate_hz /
        (float)EC_PERIODIC_ANALYZER_FFT_SIZE;

    for (index = 0u;
         index < EC_PERIODIC_ANALYZER_FFT_SIZE;
         ++index) {
        const uint16_t sample = analyzer->samples[index];
        sum += sample;
        if (sample < minimum_sample) minimum_sample = sample;
        if (sample > maximum_sample) maximum_sample = sample;
    }
    result->mean_raw =
        (float)sum / (float)EC_PERIODIC_ANALYZER_FFT_SIZE;
    result->vpp_raw =
        (float)((uint32_t)maximum_sample -
                (uint32_t)minimum_sample);
    result->vpp_v = result->vpp_raw * raw_to_volts;

    window_step_real = cosf(
        EC_TWO_PI_F /
        (float)(EC_PERIODIC_ANALYZER_FFT_SIZE - 1u));
    window_step_imag = sinf(
        EC_TWO_PI_F /
        (float)(EC_PERIODIC_ANALYZER_FFT_SIZE - 1u));
    for (index = 0u;
         index < EC_PERIODIC_ANALYZER_FFT_SIZE;
         ++index) {
        const float centered =
            (float)analyzer->samples[index] -
            result->mean_raw;
        const float window = 0.5f - 0.5f * window_real;
        const float next_window_real =
            window_real * window_step_real -
            window_imag * window_step_imag;
        const float next_window_imag =
            window_imag * window_step_real +
            window_real * window_step_imag;

        square_sum += centered * centered;
        analyzer->fft_real[index] = centered * window;
        analyzer->fft_imag[index] = 0.0f;
        window_sum += window;
        window_real = next_window_real;
        window_imag = next_window_imag;
    }
    result->true_rms_raw =
        sqrtf(square_sum /
              (float)EC_PERIODIC_ANALYZER_FFT_SIZE);
    result->true_rms_v =
        result->true_rms_raw * raw_to_volts;

    fft_radix2(analyzer->fft_real,
               analyzer->fft_imag,
               EC_PERIODIC_ANALYZER_FFT_SIZE);

    for (index = 0u;
         index < EC_PERIODIC_ANALYZER_SPECTRUM_BINS;
         ++index) {
        const float magnitude = sqrtf(
            analyzer->fft_real[index] *
                analyzer->fft_real[index] +
            analyzer->fft_imag[index] *
                analyzer->fft_imag[index]);
        analyzer->spectrum_peak_raw[index] =
            (window_sum > 0.0f)
                ? 2.0f * magnitude / window_sum
                : 0.0f;
    }

    effective_maximum_hz = analyzer->maximum_frequency_hz;
    if (effective_maximum_hz >
        0.5f * sample_rate_hz -
            result->bin_spacing_hz) {
        effective_maximum_hz =
            0.5f * sample_rate_hz -
            result->bin_spacing_hz;
    }
    minimum_bin = (uint16_t)ceilf(
        analyzer->minimum_frequency_hz /
        result->bin_spacing_hz);
    maximum_bin = (uint16_t)floorf(
        effective_maximum_hz /
        result->bin_spacing_hz);
    if (minimum_bin < 1u) minimum_bin = 1u;
    if (maximum_bin >
        EC_PERIODIC_ANALYZER_SPECTRUM_BINS - 2u) {
        maximum_bin =
            EC_PERIODIC_ANALYZER_SPECTRUM_BINS - 2u;
    }

    while (selected_count <
           EC_PERIODIC_ANALYZER_MAX_COMPONENTS &&
           minimum_bin <= maximum_bin) {
        float best_amplitude =
            analyzer->minimum_component_peak_raw;
        uint16_t best_bin = 0u;
        uint16_t bin;

        for (bin = minimum_bin; bin <= maximum_bin; ++bin) {
            uint8_t selected_index;
            bool guarded = false;

            if (analyzer->spectrum_peak_raw[bin] <
                    analyzer->spectrum_peak_raw[bin - 1u] ||
                analyzer->spectrum_peak_raw[bin] <
                    analyzer->spectrum_peak_raw[bin + 1u]) {
                continue;
            }
            for (selected_index = 0u;
                 selected_index < selected_count;
                 ++selected_index) {
                const int32_t distance =
                    (int32_t)bin -
                    (int32_t)selected_bin[selected_index];
                if (distance >= -(int32_t)EC_PEAK_GUARD_BINS &&
                    distance <= (int32_t)EC_PEAK_GUARD_BINS) {
                    guarded = true;
                    break;
                }
            }
            if (!guarded &&
                analyzer->spectrum_peak_raw[bin] >
                    best_amplitude) {
                best_amplitude =
                    analyzer->spectrum_peak_raw[bin];
                best_bin = bin;
            }
        }
        if (best_bin == 0u) break;
        selected_bin[selected_count] = best_bin;
        selected_count++;
    }

    if (selected_count > 0u) {
        uint8_t best_fundamental_index = 0u;
        uint8_t best_match_count = 0u;
        float best_matched_amplitude = 0.0f;
        float fundamental_bin_position;
        uint8_t candidate;
        uint8_t harmonic;

        /*
         * The G-topic input is f0 plus one or two harmonics.  Test each
         * detected peak as f0 and prefer the one that explains the largest
         * number of peaks at 1*f0, 2*f0 and 3*f0.  This prevents a stronger
         * second/third harmonic from being mistaken for the fundamental.
         */
        for (candidate = 0u;
             candidate < selected_count;
             ++candidate) {
            float matched_amplitude;
            const uint8_t match_count =
                count_harmonic_matches(
                    analyzer->spectrum_peak_raw,
                    selected_bin,
                    selected_count,
                    candidate,
                    &matched_amplitude);

            if (match_count > best_match_count ||
                (match_count == best_match_count &&
                 match_count >= 2u &&
                 selected_bin[candidate] <
                     selected_bin[
                         best_fundamental_index]) ||
                (match_count == best_match_count &&
                 match_count < 2u &&
                 matched_amplitude >
                     best_matched_amplitude)) {
                best_fundamental_index = candidate;
                best_match_count = match_count;
                best_matched_amplitude =
                    matched_amplitude;
            }
        }

        fundamental_bin_position =
            interpolated_bin(
                analyzer->spectrum_peak_raw,
                selected_bin[best_fundamental_index]);

        /*
         * Measure only the legal G-topic components.  Missing harmonics are
         * omitted, while harmonic_order preserves whether a reported entry
         * is f0, 2*f0 or 3*f0.
         */
        for (harmonic = 1u;
             harmonic <=
                 EC_PERIODIC_ANALYZER_MAX_COMPONENTS;
             ++harmonic) {
            const float target_bin =
                fundamental_bin_position *
                (float)harmonic;
            uint16_t bin;
            float bin_position;
            float frequency_hz;
            float peak_raw;
            ec_periodic_component_t *component;

            if (target_bin > (float)maximum_bin) break;
            bin = strongest_bin_near(
                analyzer->spectrum_peak_raw,
                target_bin,
                minimum_bin,
                maximum_bin);
            if (bin == 0u) continue;
            bin_position =
                interpolated_bin(
                    analyzer->spectrum_peak_raw, bin);
            frequency_hz =
                bin_position * result->bin_spacing_hz;
            peak_raw =
                project_peak_raw(
                    analyzer->samples,
                    result->mean_raw,
                    frequency_hz,
                    sample_rate_hz);
            if (harmonic != 1u &&
                peak_raw <
                    analyzer->
                        minimum_component_peak_raw) {
                continue;
            }

            component =
                &result->components[harmonic - 1u];
            component->frequency_hz = frequency_hz;
            component->peak_raw = peak_raw;
            component->peak_v =
                peak_raw * raw_to_volts;
            component->fft_bin = bin;
            component->harmonic_order = harmonic;
            result->component_count++;
        }
    }

    if (result->component_count > 0u) {
        result->fundamental_hz =
            result->components[0u].frequency_hz;
        result->valid = true;
    }

    analyzer->analysis_count++;
    if (!result->valid) analyzer->invalid_analysis_count++;
    analyzer->capture_ready = false;
    analyzer->fill_count = 0u;
    return true;
}

void ec_periodic_signal_analyzer_reset_capture(
    ec_periodic_signal_analyzer_t *analyzer)
{
    if (!analyzer) return;
    analyzer->fill_count = 0u;
    analyzer->capture_ready = false;
}
