#include "ec_dual_signal_analysis.h"

#include <math.h>

#define EC_PI_F          3.14159265358979323846f
#define EC_RAD_TO_DEG_F  57.2957795130823208768f
#define EC_SQRT2_F       1.4142135623730950488f

static float normalize_degrees(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle <= -180.0f) angle += 360.0f;
    return angle;
}

bool ec_dual_signal_analyze_interleaved_u16(
    const uint16_t *samples,
    size_t frame_count,
    size_t channel_count,
    size_t reference_channel_index,
    size_t test_channel_index,
    float sample_rate_hz,
    float frequency_hz,
    float minimum_fundamental_rms_raw,
    ec_dual_signal_result_t *result)
{
    size_t frame;
    uint64_t reference_sum = 0u;
    uint64_t test_sum = 0u;
    float reference_mean;
    float test_mean;
    float reference_real = 0.0f;
    float reference_imaginary = 0.0f;
    float test_real = 0.0f;
    float test_imaginary = 0.0f;
    float window_sum = 0.0f;
    float carrier_cos = 1.0f;
    float carrier_sin = 0.0f;
    float window_cos = 1.0f;
    float window_sin = 0.0f;
    float carrier_step_cos;
    float carrier_step_sin;
    float window_step_cos;
    float window_step_sin;
    float reference_magnitude;
    float test_magnitude;
    float reference_rms;
    float test_rms;
    float reference_phase;
    float test_phase;

    if (!result) return false;

    result->frequency_hz = frequency_hz;
    result->reference_fundamental_rms_raw = 0.0f;
    result->test_fundamental_rms_raw = 0.0f;
    result->gain_ratio = 0.0f;
    result->gain_db = 0.0f;
    result->phase_difference_deg = 0.0f;
    result->valid = false;

    if (!samples || frame_count < 8u || channel_count == 0u ||
        reference_channel_index >= channel_count ||
        test_channel_index >= channel_count ||
        reference_channel_index == test_channel_index ||
        sample_rate_hz <= 0.0f || frequency_hz <= 0.0f ||
        frequency_hz >= 0.5f * sample_rate_hz ||
        minimum_fundamental_rms_raw < 0.0f) {
        return false;
    }

    for (frame = 0u; frame < frame_count; ++frame) {
        reference_sum +=
            samples[frame * channel_count + reference_channel_index];
        test_sum += samples[frame * channel_count + test_channel_index];
    }
    reference_mean = (float)reference_sum / (float)frame_count;
    test_mean = (float)test_sum / (float)frame_count;

    {
        const float carrier_step =
            2.0f * EC_PI_F * frequency_hz / sample_rate_hz;
        const float window_step =
            2.0f * EC_PI_F / (float)(frame_count - 1u);

        carrier_step_cos = cosf(carrier_step);
        carrier_step_sin = sinf(carrier_step);
        window_step_cos = cosf(window_step);
        window_step_sin = sinf(window_step);
    }

    for (frame = 0u; frame < frame_count; ++frame) {
        const float window = 0.5f - 0.5f * window_cos;
        const float reference_centered =
            (float)samples[
                frame * channel_count + reference_channel_index] -
            reference_mean;
        const float test_centered =
            (float)samples[frame * channel_count + test_channel_index] -
            test_mean;
        const float next_carrier_cos =
            carrier_cos * carrier_step_cos -
            carrier_sin * carrier_step_sin;
        const float next_carrier_sin =
            carrier_sin * carrier_step_cos +
            carrier_cos * carrier_step_sin;
        const float next_window_cos =
            window_cos * window_step_cos -
            window_sin * window_step_sin;
        const float next_window_sin =
            window_sin * window_step_cos +
            window_cos * window_step_sin;

        reference_real +=
            window * reference_centered * carrier_cos;
        reference_imaginary -=
            window * reference_centered * carrier_sin;
        test_real += window * test_centered * carrier_cos;
        test_imaginary -= window * test_centered * carrier_sin;
        window_sum += window;

        carrier_cos = next_carrier_cos;
        carrier_sin = next_carrier_sin;
        window_cos = next_window_cos;
        window_sin = next_window_sin;
    }

    if (window_sum <= 0.0f) return true;

    reference_magnitude =
        sqrtf(reference_real * reference_real +
              reference_imaginary * reference_imaginary);
    test_magnitude =
        sqrtf(test_real * test_real +
              test_imaginary * test_imaginary);
    reference_rms =
        2.0f * reference_magnitude / (window_sum * EC_SQRT2_F);
    test_rms =
        2.0f * test_magnitude / (window_sum * EC_SQRT2_F);

    result->reference_fundamental_rms_raw = reference_rms;
    result->test_fundamental_rms_raw = test_rms;

    if (reference_rms < minimum_fundamental_rms_raw ||
        test_rms < minimum_fundamental_rms_raw ||
        reference_magnitude <= 0.0f ||
        test_magnitude <= 0.0f) {
        return true;
    }

    reference_phase =
        atan2f(reference_imaginary, reference_real);
    test_phase = atan2f(test_imaginary, test_real);

    result->gain_ratio = test_rms / reference_rms;
    result->gain_db = 20.0f * log10f(result->gain_ratio);
    result->phase_difference_deg = normalize_degrees(
        (test_phase - reference_phase) * EC_RAD_TO_DEG_F);
    result->valid = true;
    return true;
}
