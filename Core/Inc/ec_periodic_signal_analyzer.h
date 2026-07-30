#ifndef EC_PERIODIC_SIGNAL_ANALYZER_H
#define EC_PERIODIC_SIGNAL_ANALYZER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define EC_PERIODIC_ANALYZER_FFT_SIZE       4096u
#define EC_PERIODIC_ANALYZER_SPECTRUM_BINS  (EC_PERIODIC_ANALYZER_FFT_SIZE / 2u + 1u)
#define EC_PERIODIC_ANALYZER_MAX_COMPONENTS 3u

typedef struct {
    /* Published harmonic-locked frequency used by the UI/reconstruction. */
    float frequency_hz;
    /* Independent FFT peak estimate retained for diagnostics. */
    float observed_frequency_hz;
    float peak_raw;
    float peak_v;
    /*
     * Cosine-reference phase of this component at samples[0].
     * Keeping phase in the published result lets display/application code
     * reconstruct the measured waveform without resampling a 500 kHz input
     * from only about 2.7 ADC samples per period.
     */
    float phase_rad;
    /*
     * Time-origin-independent sine-reference phase relative to the
     * fundamental, in [-180, 180] degrees. This convention directly
     * matches the harmonic-phase setting used by typical generators.
     */
    float relative_phase_deg;
    uint16_t fft_bin;
    uint8_t harmonic_order;
} ec_periodic_component_t;

typedef struct {
    bool valid;
    uint8_t component_count;
    float sample_rate_hz;
    float bin_spacing_hz;
    float spectrum_noise_floor_raw;
    float peak_detection_threshold_raw;
    float strongest_peak_raw;
    float mean_raw;
    float sampled_vpp_raw;
    float sampled_vpp_v;
    float vpp_raw;
    float vpp_v;
    float sampled_true_rms_raw;
    float sampled_true_rms_v;
    float true_rms_raw;
    float true_rms_v;
    float fundamental_hz;
    ec_periodic_component_t
        components[EC_PERIODIC_ANALYZER_MAX_COMPONENTS];
} ec_periodic_signal_result_t;

typedef struct {
    uint16_t samples[EC_PERIODIC_ANALYZER_FFT_SIZE];
    float fft_real[EC_PERIODIC_ANALYZER_FFT_SIZE];
    float fft_imag[EC_PERIODIC_ANALYZER_FFT_SIZE];
    float spectrum_peak_raw[EC_PERIODIC_ANALYZER_SPECTRUM_BINS];
    size_t fill_count;
    float minimum_frequency_hz;
    float maximum_frequency_hz;
    float minimum_component_peak_raw;
    volatile uint32_t completed_capture_count;
    volatile uint32_t analysis_count;
    volatile uint32_t invalid_analysis_count;
    volatile uint32_t dropped_frame_count;
    bool capture_ready;
    bool initialized;
} ec_periodic_signal_analyzer_t;

bool ec_periodic_signal_analyzer_init(
    ec_periodic_signal_analyzer_t *analyzer,
    float minimum_frequency_hz,
    float maximum_frequency_hz,
    float minimum_component_peak_raw);

/*
 * Appends one selected channel from an interleaved unsigned-16 stream.
 * Returns the number of source frames consumed. Once capture_ready is true,
 * additional frames are counted as dropped until analyze() consumes the
 * completed capture.
 */
size_t ec_periodic_signal_analyzer_push_interleaved_u16(
    ec_periodic_signal_analyzer_t *analyzer,
    const uint16_t *samples,
    size_t frame_count,
    size_t channel_count,
    size_t channel_index);

bool ec_periodic_signal_analyzer_ready(
    const ec_periodic_signal_analyzer_t *analyzer);

/*
 * raw_to_volts is the input-referred voltage represented by one ADC code.
 * It must include the analog front-end gain calibration, not only VDDA/FS.
 */
bool ec_periodic_signal_analyzer_analyze(
    ec_periodic_signal_analyzer_t *analyzer,
    float sample_rate_hz,
    float raw_to_volts,
    ec_periodic_signal_result_t *result);

void ec_periodic_signal_analyzer_reset_capture(
    ec_periodic_signal_analyzer_t *analyzer);

#endif
