#include "ec_adc_multichannel.h"

float ec_adc_raw_to_voltage(uint32_t raw, uint32_t full_scale_code,
                            float reference_v)
{
    if (full_scale_code == 0u || reference_v <= 0.0f) return 0.0f;
    if (raw > full_scale_code) raw = full_scale_code;
    return reference_v * (float)raw / (float)full_scale_code;
}

static bool valid_channel(const uint16_t *input, size_t frame_count,
                          size_t channel_count, size_t channel_index)
{
    return input && frame_count > 0u && channel_count > 0u &&
           channel_index < channel_count;
}

bool ec_adc_deinterleave_u16(const uint16_t *interleaved,
                             size_t frame_count, size_t channel_count,
                             size_t channel_index, uint16_t *output)
{
    size_t frame;
    if (!output || !valid_channel(interleaved, frame_count, channel_count,
                                  channel_index)) return false;
    for (frame = 0u; frame < frame_count; ++frame) {
        output[frame] = interleaved[frame * channel_count + channel_index];
    }
    return true;
}

bool ec_adc_channel_to_voltage_f32(const uint16_t *interleaved,
                                   size_t frame_count,
                                   size_t channel_count,
                                   size_t channel_index,
                                   uint32_t full_scale_code,
                                   float reference_v,
                                   float *output)
{
    size_t frame;
    if (!output || full_scale_code == 0u || reference_v <= 0.0f ||
        !valid_channel(interleaved, frame_count, channel_count,
                       channel_index)) return false;
    for (frame = 0u; frame < frame_count; ++frame) {
        output[frame] = ec_adc_raw_to_voltage(
            interleaved[frame * channel_count + channel_index],
            full_scale_code, reference_v);
    }
    return true;
}

bool ec_adc_channel_mean_u16(const uint16_t *interleaved,
                             size_t frame_count, size_t channel_count,
                             size_t channel_index, float *mean_raw)
{
    size_t frame;
    uint64_t sum = 0u;
    if (!mean_raw || !valid_channel(interleaved, frame_count, channel_count,
                                    channel_index)) return false;
    for (frame = 0u; frame < frame_count; ++frame) {
        sum += interleaved[frame * channel_count + channel_index];
    }
    *mean_raw = (float)sum / (float)frame_count;
    return true;
}

bool ec_adc_deinterleave_u32(const uint32_t *interleaved,
                             size_t frame_count, size_t channel_count,
                             size_t channel_index, uint32_t *output)
{
    size_t frame;
    if (!interleaved || !output || frame_count == 0u ||
        channel_count == 0u || channel_index >= channel_count) return false;
    for (frame = 0u; frame < frame_count; ++frame) {
        output[frame] = interleaved[frame * channel_count + channel_index];
    }
    return true;
}

bool ec_adc_channel_mean_u32(const uint32_t *interleaved,
                             size_t frame_count, size_t channel_count,
                             size_t channel_index, double *mean_raw)
{
    size_t frame;
    uint64_t sum = 0u;
    if (!interleaved || !mean_raw || frame_count == 0u ||
        channel_count == 0u || channel_index >= channel_count) return false;
    for (frame = 0u; frame < frame_count; ++frame) {
        sum += interleaved[frame * channel_count + channel_index];
    }
    *mean_raw = (double)sum / (double)frame_count;
    return true;
}
