#ifndef EC_DUAL_SIGNAL_ANALYSIS_H
#define EC_DUAL_SIGNAL_ANALYSIS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * The phase convention is:
 *   phase_difference_deg = phase(test channel) - phase(reference channel)
 * The result is normalized to [-180, 180] degrees.
 */
typedef struct {
    float frequency_hz;
    float reference_fundamental_rms_raw;
    float test_fundamental_rms_raw;
    float gain_ratio;
    float gain_db;
    float phase_difference_deg;
    bool valid;
} ec_dual_signal_result_t;

/*
 * Analyze two simultaneously sampled channels at one known frequency.
 *
 * DC is removed independently from each channel. A Hann window and a
 * single-frequency complex projection are then used to reject noise and
 * spectral leakage. minimum_fundamental_rms_raw is expressed in ADC codes.
 */
bool ec_dual_signal_analyze_interleaved_u16(
    const uint16_t *samples,
    size_t frame_count,
    size_t channel_count,
    size_t reference_channel_index,
    size_t test_channel_index,
    float sample_rate_hz,
    float frequency_hz,
    float minimum_fundamental_rms_raw,
    ec_dual_signal_result_t *result);

#endif
