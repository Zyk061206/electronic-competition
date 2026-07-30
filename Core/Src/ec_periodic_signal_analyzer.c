#include "ec_periodic_signal_analyzer.h"

#include "arm_math.h"

#include <math.h>
#include <string.h>

#define EC_PI_F 3.14159265358979323846f
#define EC_TWO_PI_F (2.0f * EC_PI_F)
#define EC_PEAK_GUARD_BINS 6u
#define EC_PEAK_CANDIDATE_COUNT 8u
#define EC_HARMONIC_MATCH_BINS 4.0f
#define EC_MAX_HARMONIC_ORDER 50u
#define EC_FREQUENCY_EDGE_GUARD_BINS 4u
#define EC_COMPONENT_ENERGY_RADIUS_BINS 4u
#define EC_RECONSTRUCTION_POINTS 2048u
#define EC_LOG_EPSILON 1.0e-20f
#define EC_NOISE_CLIP_MULTIPLIER 4.0f
#define EC_NOISE_THRESHOLD_MULTIPLIER 8.0f
#define EC_FUNDAMENTAL_MIN_STRONGEST_RATIO 0.50f

static arm_rfft_fast_instance_f32 g_rfft_4096;
static bool g_rfft_4096_initialized;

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

static float wrap_phase_radians(float phase)
{
    while (phase > EC_PI_F) {
        phase -= EC_TWO_PI_F;
    }
    while (phase <= -EC_PI_F) {
        phase += EC_TWO_PI_F;
    }
    return phase;
}

static float project_component_raw(
    const uint16_t *samples,
    float mean,
    float frequency_hz,
    float sample_rate_hz,
    float *component_real_raw,
    float *component_imag_raw)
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

    if (window_sum <= 0.0f) {
        *component_real_raw = 0.0f;
        *component_imag_raw = 0.0f;
        return 0.0f;
    }
    *component_real_raw = 2.0f * sum_real / window_sum;
    *component_imag_raw = 2.0f * sum_imag / window_sum;
    return sqrtf(
        *component_real_raw * *component_real_raw +
        *component_imag_raw * *component_imag_raw);
}

static float integrated_peak_raw(
    const float *spectrum,
    uint16_t center_bin,
    float window_energy_factor)
{
    int32_t first =
        (int32_t)center_bin -
        (int32_t)EC_COMPONENT_ENERGY_RADIUS_BINS;
    int32_t last =
        (int32_t)center_bin +
        (int32_t)EC_COMPONENT_ENERGY_RADIUS_BINS;
    float square_sum = 0.0f;
    int32_t bin;

    if (!spectrum || window_energy_factor <= 0.0f) {
        return 0.0f;
    }
    if (first < 1) first = 1;
    if (last >
        (int32_t)EC_PERIODIC_ANALYZER_SPECTRUM_BINS - 2) {
        last =
            (int32_t)EC_PERIODIC_ANALYZER_SPECTRUM_BINS - 2;
    }
    for (bin = first; bin <= last; ++bin) {
        const float magnitude = spectrum[bin];
        square_sum += magnitude * magnitude;
    }
    return sqrtf(square_sum / window_energy_factor);
}

static float reconstruct_vpp_raw(
    const ec_periodic_signal_result_t *result,
    const float *component_real_raw,
    const float *component_imag_raw)
{
    float oscillator_real[
        EC_PERIODIC_ANALYZER_MAX_COMPONENTS];
    float oscillator_imag[
        EC_PERIODIC_ANALYZER_MAX_COMPONENTS];
    float step_real[
        EC_PERIODIC_ANALYZER_MAX_COMPONENTS];
    float step_imag[
        EC_PERIODIC_ANALYZER_MAX_COMPONENTS];
    float minimum = 0.0f;
    float maximum = 0.0f;
    uint16_t point;
    uint8_t component_index;

    if (!result || result->component_count == 0u) {
        return 0.0f;
    }
    for (component_index = 0u;
         component_index < result->component_count;
         ++component_index) {
        const float step =
            EC_TWO_PI_F *
            (float)result->
                components[component_index].harmonic_order /
            (float)EC_RECONSTRUCTION_POINTS;

        oscillator_real[component_index] = 1.0f;
        oscillator_imag[component_index] = 0.0f;
        step_real[component_index] = cosf(step);
        step_imag[component_index] = sinf(step);
    }

    for (point = 0u;
         point < EC_RECONSTRUCTION_POINTS;
         ++point) {
        float value = 0.0f;

        for (component_index = 0u;
             component_index < result->component_count;
             ++component_index) {
            const float next_real =
                oscillator_real[component_index] *
                    step_real[component_index] -
                oscillator_imag[component_index] *
                    step_imag[component_index];
            const float next_imag =
                oscillator_imag[component_index] *
                    step_real[component_index] +
                oscillator_real[component_index] *
                    step_imag[component_index];

            value +=
                component_real_raw[component_index] *
                    oscillator_real[component_index] -
                component_imag_raw[component_index] *
                    oscillator_imag[component_index];
            oscillator_real[component_index] = next_real;
            oscillator_imag[component_index] = next_imag;
        }
        if (point == 0u || value < minimum) minimum = value;
        if (point == 0u || value > maximum) maximum = value;
    }
    return maximum - minimum;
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
            harmonic <= (int)EC_MAX_HARMONIC_ORDER &&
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
    if (!g_rfft_4096_initialized) {
        if (arm_rfft_fast_init_4096_f32(&g_rfft_4096) !=
            ARM_MATH_SUCCESS) {
            return false;
        }
        g_rfft_4096_initialized = true;
    }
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
    float window_square_sum = 0.0f;
    float window_energy_factor;
    float window_real = 1.0f;
    float window_imag = 0.0f;
    float window_step_real;
    float window_step_imag;
    float effective_maximum_hz;
    float peak_detection_threshold_raw;
    uint16_t minimum_bin;
    uint16_t maximum_bin;
    uint16_t minimum_sample = UINT16_MAX;
    uint16_t maximum_sample = 0u;
    uint16_t selected_bin[EC_PEAK_CANDIDATE_COUNT] = {0u};
    float component_real_raw[
        EC_PERIODIC_ANALYZER_MAX_COMPONENTS] =
        {0.0f, 0.0f, 0.0f};
    float component_imag_raw[
        EC_PERIODIC_ANALYZER_MAX_COMPONENTS] =
        {0.0f, 0.0f, 0.0f};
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
    result->sampled_vpp_raw =
        (float)((uint32_t)maximum_sample -
                (uint32_t)minimum_sample);
    result->sampled_vpp_v =
        result->sampled_vpp_raw * raw_to_volts;
    result->vpp_raw = result->sampled_vpp_raw;
    result->vpp_v = result->sampled_vpp_v;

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
        window_sum += window;
        window_square_sum += window * window;
        window_real = next_window_real;
        window_imag = next_window_imag;
    }
    result->sampled_true_rms_raw =
        sqrtf(square_sum /
              (float)EC_PERIODIC_ANALYZER_FFT_SIZE);
    result->sampled_true_rms_v =
        result->sampled_true_rms_raw * raw_to_volts;
    result->true_rms_raw =
        result->sampled_true_rms_raw;
    result->true_rms_v =
        result->sampled_true_rms_v;

    arm_rfft_fast_f32(&g_rfft_4096,
                      analyzer->fft_real,
                      analyzer->fft_imag,
                      0u);

    analyzer->spectrum_peak_raw[0u] =
        (window_sum > 0.0f)
            ? fabsf(analyzer->fft_imag[0u]) / window_sum
            : 0.0f;
    for (index = 1u;
         index < EC_PERIODIC_ANALYZER_FFT_SIZE / 2u;
         ++index) {
        const float real = analyzer->fft_imag[2u * index];
        const float imag =
            analyzer->fft_imag[2u * index + 1u];
        const float magnitude =
            sqrtf(real * real + imag * imag);
        analyzer->spectrum_peak_raw[index] =
            (window_sum > 0.0f)
                ? 2.0f * magnitude / window_sum
                : 0.0f;
    }
    analyzer->spectrum_peak_raw[
        EC_PERIODIC_ANALYZER_FFT_SIZE / 2u] =
        (window_sum > 0.0f)
            ? fabsf(analyzer->fft_imag[1u]) / window_sum
            : 0.0f;
    window_energy_factor =
        (window_sum > 0.0f)
        ? (float)EC_PERIODIC_ANALYZER_FFT_SIZE *
            window_square_sum /
            (window_sum * window_sum)
        : 1.0f;

    /*
     * Include a few bins beyond the nominal limits. A legal component
     * exactly at 10 kHz or 500 kHz can have its largest discrete FFT bin
     * just outside a floor/ceil-truncated range because of clock tolerance
     * and spectral interpolation. The reported frequency remains the
     * interpolated value; this guard only prevents rejecting an edge peak.
     */
    effective_maximum_hz =
        analyzer->maximum_frequency_hz +
        (float)EC_FREQUENCY_EDGE_GUARD_BINS *
            result->bin_spacing_hz;
    if (effective_maximum_hz >
        0.5f * sample_rate_hz -
            result->bin_spacing_hz) {
        effective_maximum_hz =
            0.5f * sample_rate_hz -
            result->bin_spacing_hz;
    }
    if (analyzer->minimum_frequency_hz >
        (float)EC_FREQUENCY_EDGE_GUARD_BINS *
            result->bin_spacing_hz) {
        minimum_bin = (uint16_t)floorf(
            analyzer->minimum_frequency_hz /
                result->bin_spacing_hz -
            (float)EC_FREQUENCY_EDGE_GUARD_BINS);
    } else {
        minimum_bin = 1u;
    }
    maximum_bin = (uint16_t)floorf(
        effective_maximum_hz /
        result->bin_spacing_hz);
    if (minimum_bin < 1u) minimum_bin = 1u;
    if (maximum_bin >
        EC_PERIODIC_ANALYZER_SPECTRUM_BINS - 2u) {
        maximum_bin =
            EC_PERIODIC_ANALYZER_SPECTRUM_BINS - 2u;
    }

    /*
     * Estimate the broadband FFT noise floor without letting a few signal
     * peaks dominate it. The first mean establishes a clipping level; the
     * second mean excludes bins above that level. Random 20 mVpp time-domain
     * noise spreads across many FFT bins, while a real periodic component
     * remains concentrated in a narrow peak.
     */
    {
        float first_sum = 0.0f;
        float clipped_sum = 0.0f;
        float first_mean;
        float clip_limit;
        uint32_t first_count = 0u;
        uint32_t clipped_count = 0u;
        uint16_t bin;

        for (bin = minimum_bin;
             bin <= maximum_bin;
             ++bin) {
            first_sum +=
                analyzer->spectrum_peak_raw[bin];
            first_count++;
        }
        first_mean =
            (first_count > 0u)
                ? first_sum / (float)first_count
                : 0.0f;
        clip_limit =
            EC_NOISE_CLIP_MULTIPLIER * first_mean;
        for (bin = minimum_bin;
             bin <= maximum_bin;
             ++bin) {
            const float magnitude =
                analyzer->spectrum_peak_raw[bin];

            if (magnitude <= clip_limit) {
                clipped_sum += magnitude;
                clipped_count++;
            }
        }
        result->spectrum_noise_floor_raw =
            (clipped_count > 0u)
                ? clipped_sum / (float)clipped_count
                : first_mean;
    }
    peak_detection_threshold_raw =
        EC_NOISE_THRESHOLD_MULTIPLIER *
        result->spectrum_noise_floor_raw;
    if (peak_detection_threshold_raw <
        analyzer->minimum_component_peak_raw) {
        peak_detection_threshold_raw =
            analyzer->minimum_component_peak_raw;
    }
    result->peak_detection_threshold_raw =
        peak_detection_threshold_raw;

    while (selected_count < EC_PEAK_CANDIDATE_COUNT &&
           minimum_bin <= maximum_bin) {
        float best_amplitude =
            peak_detection_threshold_raw;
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
        result->strongest_peak_raw =
            analyzer->spectrum_peak_raw[selected_bin[0u]];
    }

    if (selected_count > 0u) {
        uint8_t best_fundamental_index = 0u;
        uint8_t best_match_count = 0u;
        float best_matched_amplitude = 0.0f;
        float fundamental_bin_position;
        float fundamental_frequency_hz;
        uint16_t component_bin[
            EC_PERIODIC_ANALYZER_MAX_COMPONENTS] =
            {0u, 0u, 0u};
        uint8_t component_harmonic[
            EC_PERIODIC_ANALYZER_MAX_COMPONENTS] =
            {0u, 0u, 0u};
        uint8_t legal_component_count = 0u;
        uint8_t candidate;
        uint8_t selected_index;

        /*
         * The G-topic input is f0 plus one or two harmonics.  Test each
         * detected peak as f0 and prefer the one that explains the largest
         * number of peaks at integer multiples of f0. The number of signal
         * components is at most three, but their harmonic orders may be
         * non-consecutive (for example 1*f0, 3*f0 and 4*f0).
         */
        for (candidate = 0u;
             candidate < selected_count;
             ++candidate) {
            float matched_amplitude;
            const float candidate_amplitude =
                analyzer->spectrum_peak_raw[
                    selected_bin[candidate]];
            const uint8_t match_count =
                count_harmonic_matches(
                    analyzer->spectrum_peak_raw,
                    selected_bin,
                    selected_count,
                    candidate,
                    &matched_amplitude);

            /*
             * A weak low-frequency noise spur can accidentally be close to
             * an integer submultiple of a strong 350...500 kHz component.
             * Without this guard it wins solely because it "explains" two
             * peaks and reports f/10 as the fundamental. The problem source
             * and our generator tests keep the real fundamental at least
             * half as large as the strongest harmonic.
             */
            if (candidate != 0u &&
                candidate_amplitude <
                    EC_FUNDAMENTAL_MIN_STRONGEST_RATIO *
                    result->strongest_peak_raw) {
                continue;
            }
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
        fundamental_frequency_hz =
            fundamental_bin_position *
            result->bin_spacing_hz;

        /*
         * Convert the selected spectral peaks to harmonic orders, then keep
         * them sorted by order so components[0] remains the fundamental.
         */
        for (selected_index = 0u;
             selected_index < selected_count;
             ++selected_index) {
            float bin_position;
            float ratio;
            int harmonic;
            uint8_t insert_at;
            uint8_t existing_index;
            bool duplicate_harmonic = false;

            bin_position =
                interpolated_bin(
                    analyzer->spectrum_peak_raw,
                    selected_bin[selected_index]);
            ratio =
                bin_position / fundamental_bin_position;
            harmonic = (int)(ratio + 0.5f);
            if (harmonic < 1 ||
                harmonic > (int)EC_MAX_HARMONIC_ORDER ||
                fabsf(bin_position -
                      fundamental_bin_position *
                          (float)harmonic) >
                    EC_HARMONIC_MATCH_BINS) {
                continue;
            }

            for (existing_index = 0u;
                 existing_index < legal_component_count;
                 ++existing_index) {
                if (component_harmonic[existing_index] ==
                    (uint8_t)harmonic) {
                    duplicate_harmonic = true;
                    break;
                }
            }
            if (duplicate_harmonic ||
                legal_component_count >=
                    EC_PERIODIC_ANALYZER_MAX_COMPONENTS) {
                continue;
            }

            insert_at = legal_component_count;
            while (insert_at > 0u &&
                   component_harmonic[insert_at - 1u] >
                       (uint8_t)harmonic) {
                component_harmonic[insert_at] =
                    component_harmonic[insert_at - 1u];
                component_bin[insert_at] =
                    component_bin[insert_at - 1u];
                insert_at--;
            }
            component_harmonic[insert_at] =
                (uint8_t)harmonic;
            component_bin[insert_at] =
                selected_bin[selected_index];
            legal_component_count++;
        }

        for (selected_index = 0u;
             selected_index < legal_component_count;
             ++selected_index) {
            const uint16_t bin = component_bin[selected_index];
            const uint8_t harmonic =
                component_harmonic[selected_index];
            const float observed_bin_position =
                interpolated_bin(
                    analyzer->spectrum_peak_raw, bin);
            const float observed_frequency_hz =
                observed_bin_position *
                result->bin_spacing_hz;
            /*
             * The input definition guarantees periodic harmonic
             * components. Use the independently detected peak only to
             * identify and measure the component; publish and project it
             * at the integer multiple of the refined fundamental. This
             * prevents separate FFT interpolation errors from making a
             * third harmonic appear at (for example) 155 kHz instead of
             * 3 * 50 kHz.
             */
            const float frequency_hz =
                (harmonic == 1u)
                    ? observed_frequency_hz
                    : fundamental_frequency_hz *
                        (float)harmonic;
            float projected_real_raw;
            float projected_imag_raw;
            float peak_raw;
            float projected_peak_raw;
            float projection_scale;
            projected_peak_raw =
                project_component_raw(
                    analyzer->samples,
                    result->mean_raw,
                    frequency_hz,
                    sample_rate_hz,
                    &projected_real_raw,
                    &projected_imag_raw);
            peak_raw =
                integrated_peak_raw(
                    analyzer->spectrum_peak_raw,
                    bin,
                    window_energy_factor);
            if (peak_raw <= 0.0f) {
                peak_raw = projected_peak_raw;
            }
            if (projected_peak_raw > EC_LOG_EPSILON) {
                projection_scale =
                    peak_raw / projected_peak_raw;
                projected_real_raw *= projection_scale;
                projected_imag_raw *= projection_scale;
            } else {
                projected_real_raw = peak_raw;
                projected_imag_raw = 0.0f;
            }
            ec_periodic_component_t *component;

            if (result->component_count >=
                EC_PERIODIC_ANALYZER_MAX_COMPONENTS) {
                break;
            }
            if (harmonic != 1u &&
                peak_raw <
                    peak_detection_threshold_raw) {
                continue;
            }

            component =
                &result->components[
                    result->component_count];
            component->frequency_hz = frequency_hz;
            component->observed_frequency_hz =
                observed_frequency_hz;
            component->peak_raw = peak_raw;
            component->peak_v =
                peak_raw * raw_to_volts;
            /*
             * project_component_raw() accumulates -x*sin(wt). For
             * x=A*cos(wt+phase), that accumulator is +A*sin(phase);
             * atan2(imaginary, real) is therefore the cosine-reference
             * phase required for waveform reconstruction.
             */
            component->phase_rad =
                atan2f(projected_imag_raw,
                       projected_real_raw);
            component->fft_bin = bin;
            component->harmonic_order = harmonic;
            component_real_raw[result->component_count] =
                projected_real_raw;
            component_imag_raw[result->component_count] =
                projected_imag_raw;
            result->component_count++;
        }
    }

    if (result->component_count > 0u) {
        float component_square_sum = 0.0f;
        const float fundamental_phase =
            result->components[0u].phase_rad;
        uint8_t component_index;

        for (component_index = 0u;
             component_index < result->component_count;
             ++component_index) {
            ec_periodic_component_t *component =
                &result->components[component_index];
            const float relative_phase =
                wrap_phase_radians(
                    component->phase_rad -
                    (float)component->harmonic_order *
                        fundamental_phase -
                    ((float)component->harmonic_order -
                     1.0f) *
                        (0.5f * EC_PI_F));

            component->relative_phase_deg =
                relative_phase *
                (180.0f / EC_PI_F);
        }
        result->vpp_raw =
            reconstruct_vpp_raw(
                result,
                component_real_raw,
                component_imag_raw);
        result->vpp_v =
            result->vpp_raw * raw_to_volts;
        for (component_index = 0u;
             component_index < result->component_count;
             ++component_index) {
            const float peak_raw =
                result->
                    components[component_index].peak_raw;
            component_square_sum += peak_raw * peak_raw;
        }
        result->true_rms_raw =
            sqrtf(0.5f * component_square_sum);
        result->true_rms_v =
            result->true_rms_raw * raw_to_volts;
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
