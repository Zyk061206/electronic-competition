#include "ec_measurement_filter.h"

#include <math.h>

#define EC_DEG_TO_RAD_F  0.01745329251994329577f
#define EC_RAD_TO_DEG_F  57.2957795130823208768f

static float blend(float previous, float current, float alpha)
{
    return previous + alpha * (current - previous);
}

bool ec_measurement_filter_init(ec_measurement_filter_t *filter,
                                float alpha)
{
    if (!filter || alpha <= 0.0f || alpha > 1.0f) return false;

    filter->alpha = alpha;
    filter->frequency_hz = 0.0f;
    filter->reference_rms_raw = 0.0f;
    filter->test_rms_raw = 0.0f;
    filter->gain_ratio = 0.0f;
    filter->phase_vector_x = 0.0f;
    filter->phase_vector_y = 0.0f;
    filter->initialized = false;
    return true;
}

void ec_measurement_filter_reset(ec_measurement_filter_t *filter)
{
    if (!filter) return;
    filter->initialized = false;
}

bool ec_measurement_filter_update(
    ec_measurement_filter_t *filter,
    const ec_dual_signal_result_t *input,
    ec_filtered_measurement_t *output)
{
    float phase_radians;
    float phase_x;
    float phase_y;
    float vector_length;

    if (!filter || !input || !output) return false;

    output->valid = false;
    if (!input->valid || input->frequency_hz <= 0.0f ||
        input->reference_fundamental_rms_raw <= 0.0f ||
        input->test_fundamental_rms_raw <= 0.0f ||
        input->gain_ratio <= 0.0f) {
        return true;
    }

    phase_radians =
        input->phase_difference_deg * EC_DEG_TO_RAD_F;
    phase_x = cosf(phase_radians);
    phase_y = sinf(phase_radians);

    if (!filter->initialized) {
        filter->frequency_hz = input->frequency_hz;
        filter->reference_rms_raw =
            input->reference_fundamental_rms_raw;
        filter->test_rms_raw =
            input->test_fundamental_rms_raw;
        filter->gain_ratio = input->gain_ratio;
        filter->phase_vector_x = phase_x;
        filter->phase_vector_y = phase_y;
        filter->initialized = true;
    } else {
        filter->frequency_hz =
            blend(filter->frequency_hz,
                  input->frequency_hz,
                  filter->alpha);
        filter->reference_rms_raw =
            blend(filter->reference_rms_raw,
                  input->reference_fundamental_rms_raw,
                  filter->alpha);
        filter->test_rms_raw =
            blend(filter->test_rms_raw,
                  input->test_fundamental_rms_raw,
                  filter->alpha);
        filter->gain_ratio =
            blend(filter->gain_ratio,
                  input->gain_ratio,
                  filter->alpha);
        filter->phase_vector_x =
            blend(filter->phase_vector_x,
                  phase_x,
                  filter->alpha);
        filter->phase_vector_y =
            blend(filter->phase_vector_y,
                  phase_y,
                  filter->alpha);
    }

    vector_length =
        sqrtf(filter->phase_vector_x * filter->phase_vector_x +
              filter->phase_vector_y * filter->phase_vector_y);
    if (vector_length <= 0.000001f ||
        filter->gain_ratio <= 0.0f) {
        return true;
    }

    /* Renormalization prevents the circular state shrinking over time. */
    filter->phase_vector_x /= vector_length;
    filter->phase_vector_y /= vector_length;

    output->frequency_hz = filter->frequency_hz;
    output->reference_rms_raw = filter->reference_rms_raw;
    output->test_rms_raw = filter->test_rms_raw;
    output->gain_ratio = filter->gain_ratio;
    output->gain_db = 20.0f * log10f(filter->gain_ratio);
    output->phase_difference_deg =
        atan2f(filter->phase_vector_y,
               filter->phase_vector_x) *
        EC_RAD_TO_DEG_F;
    output->valid = true;
    return true;
}
