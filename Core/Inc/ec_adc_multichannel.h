#ifndef EC_ADC_MULTICHANNEL_H
#define EC_ADC_MULTICHANNEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

float ec_adc_raw_to_voltage(uint32_t raw, uint32_t full_scale_code,
                            float reference_v);
bool ec_adc_deinterleave_u16(const uint16_t *interleaved,
                             size_t frame_count, size_t channel_count,
                             size_t channel_index, uint16_t *output);
bool ec_adc_channel_to_voltage_f32(const uint16_t *interleaved,
                                   size_t frame_count,
                                   size_t channel_count,
                                   size_t channel_index,
                                   uint32_t full_scale_code,
                                   float reference_v,
                                   float *output);
bool ec_adc_channel_mean_u16(const uint16_t *interleaved,
                             size_t frame_count, size_t channel_count,
                             size_t channel_index, float *mean_raw);
bool ec_adc_deinterleave_u32(const uint32_t *interleaved,
                             size_t frame_count, size_t channel_count,
                             size_t channel_index, uint32_t *output);
bool ec_adc_channel_mean_u32(const uint32_t *interleaved,
                             size_t frame_count, size_t channel_count,
                             size_t channel_index, double *mean_raw);

#endif
