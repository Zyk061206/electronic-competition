#include "ec_g_vgus_display.h"

#include <math.h>
#include <string.h>

#define EC_G_VGUS_PI_F             3.14159265358979323846f
#define EC_G_VGUS_TWO_PI_F         (2.0f * EC_G_VGUS_PI_F)

#define EC_G_VGUS_ADDR_VPP         0x1000u
#define EC_G_VGUS_ADDR_RMS         0x1001u
#define EC_G_VGUS_ADDR_FUNDAMENTAL 0x1002u
#define EC_G_VGUS_ADDR_PERIOD      0x1004u
#define EC_G_VGUS_ADDR_STATUS      0x1010u
#define EC_G_VGUS_ADDR_C1_FREQ     0x1020u
#define EC_G_VGUS_ADDR_C2_FREQ     0x1022u
#define EC_G_VGUS_ADDR_C3_FREQ     0x1024u
#define EC_G_VGUS_ADDR_C1_AMP      0x1026u
#define EC_G_VGUS_ADDR_C2_AMP      0x1027u
#define EC_G_VGUS_ADDR_C3_AMP      0x1028u

#define EC_G_VGUS_STATUS_BYTES     12u
#define EC_G_VGUS_WAVE_CENTER      110.0f
#define EC_G_VGUS_WAVE_MIN_VALUE   10.0f
#define EC_G_VGUS_WAVE_MAX_VALUE   210.0f
#define EC_G_VGUS_SPECTRUM_MAX     150.0f
#define EC_G_VGUS_SPECTRUM_MAX_HZ  500000.0f
#define EC_G_VGUS_CURVE_FRAME_COUNT \
    (EC_G_VGUS_CURVE_POINTS / EC_VGUS_CURVE_MAX_WORDS)

static uint16_t volts_to_mv_x10(float volts)
{
    float scaled;

    if (!isfinite(volts) || volts <= 0.0f) return 0u;
    scaled = volts * 10000.0f;
    if (scaled >= 65535.0f) return UINT16_MAX;
    return (uint16_t)(scaled + 0.5f);
}

static uint16_t hz_to_khz_x100(float frequency_hz)
{
    float scaled;

    if (!isfinite(frequency_hz) ||
        frequency_hz <= 0.0f) {
        return 0u;
    }
    /*
     * Every VGUS frequency control is configured as kHz with two decimal
     * places. The transmitted integer is therefore:
     *
     *     frequency_hz / 1000 * 100 = frequency_hz * 0.1
     */
    scaled = frequency_hz * 0.1f;
    if (scaled >= 65535.0f) return UINT16_MAX;
    return (uint16_t)(scaled + 0.5f);
}

static uint16_t clamp_curve_value(float value,
                                  float maximum)
{
    if (!isfinite(value) || value <= 0.0f) return 0u;
    if (value >= maximum) return (uint16_t)maximum;
    return (uint16_t)(value + 0.5f);
}

static void prepare_waveform(ec_g_vgus_display_t *display)
{
    const ec_periodic_signal_result_t *result =
        &display->snapshot;
    float phase_offset = 0.0f;
    float minimum_voltage = INFINITY;
    float maximum_voltage = -INFINITY;
    float voltage_span;
    uint16_t x;

    display->prepared_period_count =
        display->period_count;
    if (!result->valid || result->component_count == 0u) {
        for (x = 0u; x < EC_G_VGUS_CURVE_POINTS; ++x) {
            display->waveform[x] =
                (uint16_t)EC_G_VGUS_WAVE_CENTER;
        }
        return;
    }

    /*
     * Align the fundamental to a rising zero crossing. Relative harmonic
     * phase is preserved, while repeated measurements no longer make the
     * displayed trace drift horizontally with the ADC capture boundary.
     */
    if (result->components[0].harmonic_order != 0u) {
        phase_offset =
            (-0.5f * EC_G_VGUS_PI_F -
             result->components[0].phase_rad) /
            (float)result->components[0].harmonic_order;
    }

    /*
     * First find the reconstructed AC waveform range. Plot scaling is
     * independent from the numeric voltage result, so both low-level and
     * high-level inputs use the curve height without clipping.
     */
    for (x = 0u; x < EC_G_VGUS_CURVE_POINTS; ++x) {
        const float base_phase =
            EC_G_VGUS_TWO_PI_F *
            (float)display->prepared_period_count *
            (float)x /
            (float)(EC_G_VGUS_CURVE_POINTS - 1u);
        float ac_voltage = 0.0f;
        uint8_t component_index;

        for (component_index = 0u;
             component_index < result->component_count;
             ++component_index) {
            const ec_periodic_component_t *component =
                &result->components[component_index];
            const float harmonic =
                (float)component->harmonic_order;

            ac_voltage += component->peak_v * cosf(
                harmonic * base_phase +
                component->phase_rad +
                harmonic * phase_offset);
        }
        if (ac_voltage < minimum_voltage) {
            minimum_voltage = ac_voltage;
        }
        if (ac_voltage > maximum_voltage) {
            maximum_voltage = ac_voltage;
        }
    }

    voltage_span = maximum_voltage - minimum_voltage;
    if (!isfinite(voltage_span) || voltage_span <= 1.0e-9f) {
        for (x = 0u; x < EC_G_VGUS_CURVE_POINTS; ++x) {
            display->waveform[x] =
                (uint16_t)EC_G_VGUS_WAVE_CENTER;
        }
        return;
    }

    for (x = 0u; x < EC_G_VGUS_CURVE_POINTS; ++x) {
        const float base_phase =
            EC_G_VGUS_TWO_PI_F *
            (float)display->prepared_period_count *
            (float)x /
            (float)(EC_G_VGUS_CURVE_POINTS - 1u);
        float ac_voltage = 0.0f;
        float curve_value;
        uint8_t component_index;

        for (component_index = 0u;
             component_index < result->component_count;
             ++component_index) {
            const ec_periodic_component_t *component =
                &result->components[component_index];
            const float harmonic =
                (float)component->harmonic_order;

            ac_voltage += component->peak_v * cosf(
                harmonic * base_phase +
                component->phase_rad +
                harmonic * phase_offset);
        }
        curve_value =
            EC_G_VGUS_WAVE_MIN_VALUE +
            (ac_voltage - minimum_voltage) *
            (EC_G_VGUS_WAVE_MAX_VALUE -
             EC_G_VGUS_WAVE_MIN_VALUE) /
            voltage_span;
        display->waveform[x] =
            clamp_curve_value(curve_value, 220.0f);
    }
}

static void add_spectrum_peak(uint16_t *spectrum,
                              uint16_t center,
                              float height)
{
    static const float shape[3] = {1.0f, 0.55f, 0.20f};
    uint8_t distance;

    for (distance = 0u; distance < 3u; ++distance) {
        const uint16_t value =
            clamp_curve_value(
                height * shape[distance],
                EC_G_VGUS_SPECTRUM_MAX);
        const int32_t left =
            (int32_t)center - (int32_t)distance;
        const int32_t right =
            (int32_t)center + (int32_t)distance;

        if (left >= 0 &&
            value > spectrum[(uint16_t)left]) {
            spectrum[(uint16_t)left] = value;
        }
        if (right < (int32_t)EC_G_VGUS_CURVE_POINTS &&
            value > spectrum[(uint16_t)right]) {
            spectrum[(uint16_t)right] = value;
        }
    }
}

static void prepare_spectrum(ec_g_vgus_display_t *display)
{
    const ec_periodic_signal_result_t *result =
        &display->snapshot;
    float maximum_peak_v = 0.0f;
    uint8_t component_index;

    memset(display->spectrum, 0, sizeof(display->spectrum));
    if (!result->valid || result->component_count == 0u) {
        return;
    }
    for (component_index = 0u;
         component_index < result->component_count;
         ++component_index) {
        if (result->components[component_index].peak_v >
            maximum_peak_v) {
            maximum_peak_v =
                result->components[component_index].peak_v;
        }
    }
    if (maximum_peak_v <= 0.0f) return;

    for (component_index = 0u;
         component_index < result->component_count;
         ++component_index) {
        const ec_periodic_component_t *component =
            &result->components[component_index];
        float x_position =
            component->frequency_hz *
            (float)(EC_G_VGUS_CURVE_POINTS - 1u) /
            EC_G_VGUS_SPECTRUM_MAX_HZ;
        const float height =
            10.0f +
            140.0f * component->peak_v / maximum_peak_v;

        if (x_position < 0.0f) x_position = 0.0f;
        if (x_position >
            (float)(EC_G_VGUS_CURVE_POINTS - 1u)) {
            x_position =
                (float)(EC_G_VGUS_CURVE_POINTS - 1u);
        }
        add_spectrum_peak(
            display->spectrum,
            (uint16_t)(x_position + 0.5f),
            height);
    }
}

static void prepare_snapshot(ec_g_vgus_display_t *display)
{
    uint8_t component_index;

    display->snapshot = display->measurement->result;
    display->has_snapshot = true;
    display->displayed_result_valid =
        display->snapshot.valid;
    if (!display->snapshot.valid) {
        display->invalid_result_count++;
    }
    display->last_vpp_mv_x10 =
        display->snapshot.valid
            ? volts_to_mv_x10(display->snapshot.vpp_v)
            : 0u;
    display->last_rms_mv_x10 =
        display->snapshot.valid
            ? volts_to_mv_x10(display->snapshot.true_rms_v)
            : 0u;
    display->last_fundamental_khz_x100 =
        display->snapshot.valid
            ? hz_to_khz_x100(
                display->snapshot.fundamental_hz)
            : 0u;
    display->last_component_count =
        display->snapshot.valid
            ? display->snapshot.component_count
            : 0u;
    for (component_index = 0u;
         component_index < 3u;
         ++component_index) {
        const bool present =
            display->snapshot.valid &&
            component_index <
                display->snapshot.component_count;

        display->last_component_khz_x100[component_index] =
            present
                ? hz_to_khz_x100(
                    display->snapshot
                        .components[component_index]
                        .frequency_hz)
                : 0u;
        display->last_component_mv_x10[component_index] =
            present
                ? volts_to_mv_x10(
                    display->snapshot
                        .components[component_index]
                        .peak_v)
                : 0u;
    }
    prepare_waveform(display);
    prepare_spectrum(display);
    display->curve_frame_index = 0u;
}

static bool write_summary(
    ec_g_vgus_display_t *display)
{
    const uint16_t frequency =
        display->snapshot.valid
            ? display->last_fundamental_khz_x100
            : 0u;
    const uint16_t words[5] = {
        display->snapshot.valid
            ? display->last_vpp_mv_x10 : 0u,
        display->snapshot.valid
            ? display->last_rms_mv_x10 : 0u,
        frequency,
        0u,
        display->prepared_period_count
    };

    return ec_vgus_write_words(
        display->vgus,
        EC_G_VGUS_ADDR_VPP,
        words,
        5u);
}

static bool write_components(
    ec_g_vgus_display_t *display)
{
    uint16_t words[9] = {0u};
    uint8_t component_index;

    for (component_index = 0u;
         component_index < 3u;
         ++component_index) {
        const uint16_t frequency =
            display->last_component_khz_x100[
                component_index];

        words[2u * component_index] =
            frequency;
        words[2u * component_index + 1u] =
            0u;
        words[6u + component_index] =
            display->last_component_mv_x10[
                component_index];
    }
    return ec_vgus_write_words(
        display->vgus,
        EC_G_VGUS_ADDR_C1_FREQ,
        words,
        9u);
}

static bool send_curve_frame(ec_g_vgus_display_t *display,
                             uint8_t channel_mask,
                             const uint16_t *curve)
{
    const size_t offset =
        (size_t)display->curve_frame_index *
        EC_VGUS_CURVE_MAX_WORDS;

    return ec_vgus_write_curve(
        display->vgus,
        channel_mask,
        &curve[offset],
        EC_VGUS_CURVE_MAX_WORDS);
}

bool ec_g_vgus_display_init(
    ec_g_vgus_display_t *display,
    ec_vgus_t *vgus,
    ec_g_measurement_app_t *measurement)
{
    if (!display || !vgus || !measurement ||
        !vgus->initialized || !measurement->initialized) {
        return false;
    }
    memset(display, 0, sizeof(*display));
    display->vgus = vgus;
    display->measurement = measurement;
    display->period_count = 1u;
    display->prepared_period_count = 1u;
    display->state = EC_G_VGUS_BOOT_CLEAR_WAVEFORM;
    display->initialized = true;
    return true;
}

void ec_g_vgus_display_request_measurement(
    ec_g_vgus_display_t *display)
{
    if (!display || !display->initialized) return;
    display->start_pending = true;
    display->start_request_count++;
}

void ec_g_vgus_display_toggle_period(
    ec_g_vgus_display_t *display)
{
    if (!display || !display->initialized) return;
    display->period_count =
        (display->period_count == 1u) ? 3u : 1u;
    display->period_dirty = true;
    display->period_toggle_count++;
}

bool ec_g_vgus_display_analysis_requested(
    const ec_g_vgus_display_t *display)
{
    return display && display->initialized &&
           display->state == EC_G_VGUS_WAIT_ANALYSIS;
}

void ec_g_vgus_display_service(
    ec_g_vgus_display_t *display)
{
    if (!display || !display->initialized) return;
    /*
     * Advancing to the next state happens when a frame is accepted for
     * transmission. Wait for its TX-complete interrupt before allowing the
     * next state to reuse the single VGUS transmit buffer.
     */
    if (!ec_vgus_tx_idle(display->vgus) &&
        display->state != EC_G_VGUS_IDLE &&
        display->state != EC_G_VGUS_WAIT_ANALYSIS) {
        return;
    }

    switch (display->state) {
    case EC_G_VGUS_BOOT_CLEAR_WAVEFORM:
        if (ec_vgus_clear_curve(display->vgus, 0u)) {
            display->state =
                EC_G_VGUS_BOOT_CLEAR_SPECTRUM;
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_BOOT_CLEAR_SPECTRUM:
        if (ec_vgus_clear_curve(display->vgus, 1u)) {
            display->state = EC_G_VGUS_BOOT_PERIOD;
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_BOOT_PERIOD:
        if (ec_vgus_write_u16(
                display->vgus,
                EC_G_VGUS_ADDR_PERIOD,
                display->period_count)) {
            display->prepared_period_count =
                display->period_count;
            display->last_sent_period_count =
                display->period_count;
            display->period_dirty = false;
            display->state = EC_G_VGUS_BOOT_STATUS;
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_BOOT_STATUS:
        if (ec_vgus_write_fixed_text(
                display->vgus,
                EC_G_VGUS_ADDR_STATUS,
                "READY",
                EC_G_VGUS_STATUS_BYTES)) {
            display->state = EC_G_VGUS_IDLE;
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_IDLE:
        if (display->start_pending) {
            display->start_pending = false;
            display->requested_analysis_count =
                display->measurement->
                    completed_analysis_count;
            ec_g_measurement_app_reset();
            display->state = EC_G_VGUS_SEND_ANALYZING;
        } else if (display->period_dirty) {
            display->state =
                EC_G_VGUS_WRITE_PERIOD_ONLY;
        }
        break;

    case EC_G_VGUS_SEND_ANALYZING:
        if (ec_vgus_write_fixed_text(
                display->vgus,
                EC_G_VGUS_ADDR_STATUS,
                "ANALYZING",
                EC_G_VGUS_STATUS_BYTES)) {
            display->state = EC_G_VGUS_WAIT_ANALYSIS;
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_WAIT_ANALYSIS:
        if (display->measurement->
                completed_analysis_count !=
            display->requested_analysis_count) {
            prepare_snapshot(display);
            display->last_displayed_analysis_count =
                display->measurement->
                    completed_analysis_count;
            display->waveform_only = false;
            display->state = EC_G_VGUS_WRITE_SUMMARY;
        }
        break;

    case EC_G_VGUS_WRITE_SUMMARY:
        if (write_summary(display)) {
            display->last_sent_period_count =
                display->prepared_period_count;
            display->state =
                EC_G_VGUS_WRITE_COMPONENTS;
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_WRITE_COMPONENTS:
        if (write_components(display)) {
            display->state =
                EC_G_VGUS_CLEAR_WAVEFORM;
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_CLEAR_WAVEFORM:
        if (ec_vgus_clear_curve(display->vgus, 0u)) {
            display->curve_frame_index = 0u;
            display->state =
                EC_G_VGUS_WRITE_WAVEFORM;
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_WRITE_WAVEFORM:
        if (send_curve_frame(
                display, 0x01u, display->waveform)) {
            display->curve_frame_index++;
            if (display->curve_frame_index >=
                EC_G_VGUS_CURVE_FRAME_COUNT) {
                if (display->waveform_only) {
                    display->
                        completed_waveform_redraw_count++;
                    if (display->prepared_period_count ==
                        display->period_count) {
                        display->period_dirty = false;
                    }
                    display->state = EC_G_VGUS_IDLE;
                } else {
                    display->state =
                        EC_G_VGUS_CLEAR_SPECTRUM;
                }
            }
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_CLEAR_SPECTRUM:
        if (ec_vgus_clear_curve(display->vgus, 1u)) {
            display->curve_frame_index = 0u;
            display->state =
                EC_G_VGUS_WRITE_SPECTRUM;
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_WRITE_SPECTRUM:
        if (send_curve_frame(
                display, 0x02u, display->spectrum)) {
            display->curve_frame_index++;
            if (display->curve_frame_index >=
                EC_G_VGUS_CURVE_FRAME_COUNT) {
                display->state =
                    EC_G_VGUS_WRITE_RESULT_STATUS;
            }
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_WRITE_RESULT_STATUS:
        if (ec_vgus_write_fixed_text(
                display->vgus,
                EC_G_VGUS_ADDR_STATUS,
                display->snapshot.valid
                    ? "VALID" : "NO SIGNAL",
                EC_G_VGUS_STATUS_BYTES)) {
            display->completed_refresh_count++;
            if (display->prepared_period_count ==
                display->period_count) {
                display->period_dirty = false;
            }
            display->state = EC_G_VGUS_IDLE;
        } else {
            display->command_retry_count++;
        }
        break;

    case EC_G_VGUS_WRITE_PERIOD_ONLY:
        if (ec_vgus_write_u16(
                display->vgus,
                EC_G_VGUS_ADDR_PERIOD,
                display->period_count)) {
            display->last_sent_period_count =
                display->period_count;
            if (display->has_snapshot) {
                prepare_waveform(display);
                display->waveform_only = true;
                display->state =
                    EC_G_VGUS_CLEAR_WAVEFORM;
            } else {
                display->prepared_period_count =
                    display->period_count;
                display->period_dirty = false;
                display->state = EC_G_VGUS_IDLE;
            }
        } else {
            display->command_retry_count++;
        }
        break;

    default:
        display->state = EC_G_VGUS_IDLE;
        break;
    }
}
