#include "ec_frontend_calibration.h"

#include <math.h>
#include <stddef.h>

#define EC_FRONTEND_PI_F 3.14159265358979323846f
#define EC_FRONTEND_RECONSTRUCTION_POINTS 2048u

typedef struct {
    float frequency_hz;
    float input_over_adc;
} ec_frontend_calibration_point_t;

/*
 * Derived from 工作簿1.xlsx (2026-07-30).
 *
 * At every frequency, the measured ADC-side Vpp values for nominal
 * 50/100/250 mV inputs were fitted with:
 *
 *     adc_vpp = gain(f) * input_vpp
 *
 * constrained through zero. input_over_adc is 1/gain(f). The worst residual
 * of all 45 measurements after this conversion is about 2.49 mV.
 */
static const ec_frontend_calibration_point_t
    g_frontend_calibration[] = {
        { 10000.0f, 0.309291105f },
        { 25000.0f, 0.310122395f },
        { 50000.0f, 0.311779011f },
        { 75000.0f, 0.314090081f },
        {100000.0f, 0.316015674f },
        {125000.0f, 0.317958284f },
        {150000.0f, 0.318958918f },
        {175000.0f, 0.319434388f },
        {200000.0f, 0.317884163f },
        {250000.0f, 0.312539067f },
        {300000.0f, 0.306516542f },
        {350000.0f, 0.303674461f },
        {400000.0f, 0.305916424f },
        {450000.0f, 0.310642616f },
        {500000.0f, 0.318511912f }
    };

float ec_frontend_calibration_scale(float frequency_hz)
{
    const size_t count =
        sizeof(g_frontend_calibration) /
        sizeof(g_frontend_calibration[0]);
    size_t index;

    if (!isfinite(frequency_hz) ||
        frequency_hz <=
            g_frontend_calibration[0].frequency_hz) {
        return g_frontend_calibration[0].input_over_adc;
    }
    if (frequency_hz >=
        g_frontend_calibration[count - 1u].frequency_hz) {
        return
            g_frontend_calibration[count - 1u].input_over_adc;
    }

    for (index = 1u; index < count; ++index) {
        const ec_frontend_calibration_point_t *upper =
            &g_frontend_calibration[index];

        if (frequency_hz <= upper->frequency_hz) {
            const ec_frontend_calibration_point_t *lower =
                &g_frontend_calibration[index - 1u];
            const float position =
                (frequency_hz - lower->frequency_hz) /
                (upper->frequency_hz -
                 lower->frequency_hz);

            return lower->input_over_adc +
                position *
                (upper->input_over_adc -
                 lower->input_over_adc);
        }
    }
    return g_frontend_calibration[count - 1u].input_over_adc;
}

void ec_frontend_calibration_recalculate(
    ec_periodic_signal_result_t *result)
{
    float square_sum = 0.0f;
    float minimum = 0.0f;
    float maximum = 0.0f;
    uint16_t point;
    uint8_t component_index;

    if (!result || !result->valid ||
        result->component_count == 0u) {
        return;
    }

    for (component_index = 0u;
         component_index < result->component_count;
         ++component_index) {
        const float peak_v =
            result->components[component_index].peak_v;

        square_sum += peak_v * peak_v;
    }
    result->true_rms_v = sqrtf(0.5f * square_sum);

    for (point = 0u;
         point < EC_FRONTEND_RECONSTRUCTION_POINTS;
         ++point) {
        const float base_phase =
            2.0f * EC_FRONTEND_PI_F *
            (float)point /
            (float)EC_FRONTEND_RECONSTRUCTION_POINTS;
        float voltage = 0.0f;

        for (component_index = 0u;
             component_index < result->component_count;
             ++component_index) {
            const ec_periodic_component_t *component =
                &result->components[component_index];

            voltage += component->peak_v *
                cosf(
                    (float)component->harmonic_order *
                        base_phase +
                    component->phase_rad);
        }
        if (point == 0u || voltage < minimum) {
            minimum = voltage;
        }
        if (point == 0u || voltage > maximum) {
            maximum = voltage;
        }
    }
    result->vpp_v = maximum - minimum;
}

void ec_frontend_calibration_apply(
    ec_periodic_signal_result_t *result)
{
    float fundamental_scale;
    uint8_t component_index;

    if (!result || !result->valid ||
        result->component_count == 0u) {
        return;
    }

    fundamental_scale =
        ec_frontend_calibration_scale(
            result->fundamental_hz);
    /*
     * These two values are direct time-domain diagnostics and cannot be
     * exactly frequency-equalized for a multi-tone waveform. Scaling them by
     * the fundamental is exact for a pure sine and remains a useful check.
     * The published vpp_v/true_rms_v below are rebuilt component by component.
     */
    result->sampled_vpp_v *= fundamental_scale;
    result->sampled_true_rms_v *= fundamental_scale;

    for (component_index = 0u;
         component_index < result->component_count;
         ++component_index) {
        ec_periodic_component_t *component =
            &result->components[component_index];

        component->peak_v *=
            ec_frontend_calibration_scale(
                component->frequency_hz);
    }
    ec_frontend_calibration_recalculate(result);
}
