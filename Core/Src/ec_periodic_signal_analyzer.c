#include "ec_periodic_signal_analyzer.h"

#include <math.h>
#include <string.h>

#define EC_PI_F 3.14159265358979323846f
#define EC_TWO_PI_F (2.0f * EC_PI_F)
#define EC_PEAK_GUARD_BINS 6u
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

static void sort_components_by_frequency(
    ec_periodic_signal_result_t *result)
{
    uint8_t i;

    for (i = 1u; i < result->component_count; ++i) {
        ec_periodic_component_t value = result->components[i];
        uint8_t position = i;
        while (position > 0u &&
               result->components[position - 1u].frequency_hz >
                   value.frequency_hz) {
            result->components[position] =
                result->components[position - 1u];
            position--;
        }
        result->components[position] = value;
    }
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
    bool selected[EC_PERIODIC_ANALYZER_MAX_COMPONENTS] =
        {false, false, false};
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
        selected[selected_count] = true;
        selected_count++;
    }

    for (index = 0u; index < selected_count; ++index) {
        const uint16_t bin = selected_bin[index];
        const float bin_position =
            interpolated_bin(
                analyzer->spectrum_peak_raw, bin);
        const float frequency_hz =
            bin_position * result->bin_spacing_hz;
        const float peak_raw =
            project_peak_raw(analyzer->samples,
                             result->mean_raw,
                             frequency_hz,
                             sample_rate_hz);

        if (selected[index]) {
            result->components[result->component_count].
                frequency_hz = frequency_hz;
            result->components[result->component_count].
                peak_raw = peak_raw;
            result->components[result->component_count].
                peak_v = peak_raw * raw_to_volts;
            result->components[result->component_count].
                fft_bin = bin;
            result->component_count++;
        }
    }

    sort_components_by_frequency(result);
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
