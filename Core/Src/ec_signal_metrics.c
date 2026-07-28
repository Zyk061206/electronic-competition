#include "ec_signal_metrics.h"

#include <math.h>

bool ec_signal_metrics_analyze_interleaved_u16(
    const uint16_t *samples,
    size_t frame_count,
    size_t channel_count,
    size_t channel_index,
    float sample_rate_hz,
    uint32_t full_scale_code,
    float reference_voltage,
    float minimum_p2p_raw,
    ec_signal_metrics_t *result)
{
    size_t frame;
    uint16_t minimum;
    uint16_t maximum;
    uint64_t sum = 0u;
    float mean;
    float scale;
    float square_sum = 0.0f;
    float first_crossing = 0.0f;
    float last_crossing = 0.0f;
    uint32_t crossing_count = 0u;

    if (!samples || !result || frame_count < 2u || channel_count == 0u ||
        channel_index >= channel_count || sample_rate_hz <= 0.0f ||
        full_scale_code == 0u || reference_voltage <= 0.0f) {
        return false;
    }

    minimum = samples[channel_index];
    maximum = minimum;
    for (frame = 0u; frame < frame_count; ++frame) {
        const uint16_t raw =
            samples[frame * channel_count + channel_index];
        sum += raw;
        if (raw < minimum) minimum = raw;
        if (raw > maximum) maximum = raw;
    }

    mean = (float)sum / (float)frame_count;
    scale = reference_voltage / (float)full_scale_code;

    for (frame = 0u; frame < frame_count; ++frame) {
        const float centered =
            (float)samples[frame * channel_count + channel_index] - mean;
        square_sum += centered * centered;
    }

    result->mean_raw = mean;
    result->minimum_raw = (float)minimum;
    result->maximum_raw = (float)maximum;
    result->dc_voltage = mean * scale;
    result->minimum_voltage = (float)minimum * scale;
    result->maximum_voltage = (float)maximum * scale;
    result->peak_to_peak_voltage = (float)(maximum - minimum) * scale;
    result->ac_rms_voltage =
        sqrtf(square_sum / (float)frame_count) * scale;
    result->frequency_hz = 0.0f;
    result->positive_crossing_count = 0u;
    result->frequency_valid = false;

    if ((float)(maximum - minimum) < minimum_p2p_raw) {
        return true;
    }

    for (frame = 1u; frame < frame_count; ++frame) {
        const float previous =
            (float)samples[(frame - 1u) * channel_count + channel_index] -
            mean;
        const float current =
            (float)samples[frame * channel_count + channel_index] - mean;

        if (previous <= 0.0f && current > 0.0f) {
            const float difference = current - previous;
            const float fraction =
                difference > 0.0f ? -previous / difference : 0.0f;
            const float crossing = (float)(frame - 1u) + fraction;

            if (crossing_count == 0u) first_crossing = crossing;
            last_crossing = crossing;
            crossing_count++;
        }
    }

    result->positive_crossing_count = crossing_count;
    if (crossing_count >= 2u && last_crossing > first_crossing) {
        result->frequency_hz =
            (float)(crossing_count - 1u) * sample_rate_hz /
            (last_crossing - first_crossing);
        result->frequency_valid = true;
    }

    return true;
}
