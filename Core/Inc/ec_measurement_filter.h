#ifndef EC_MEASUREMENT_FILTER_H
#define EC_MEASUREMENT_FILTER_H

#include <stdbool.h>

#include "ec_dual_signal_analysis.h"

typedef struct {
    float alpha;
    float frequency_hz;
    float reference_rms_raw;
    float test_rms_raw;
    float gain_ratio;
    float phase_vector_x;
    float phase_vector_y;
    bool initialized;
} ec_measurement_filter_t;

typedef struct {
    float frequency_hz;
    float reference_rms_raw;
    float test_rms_raw;
    float gain_ratio;
    float gain_db;
    float phase_difference_deg;
    bool valid;
} ec_filtered_measurement_t;

/*
 * alpha is the weight of the newest measurement:
 *   1.0 = no smoothing
 *   0.1 = a useful default for display
 *   smaller values = steadier but slower response
 */
bool ec_measurement_filter_init(ec_measurement_filter_t *filter,
                                float alpha);

void ec_measurement_filter_reset(ec_measurement_filter_t *filter);

bool ec_measurement_filter_update(
    ec_measurement_filter_t *filter,
    const ec_dual_signal_result_t *input,
    ec_filtered_measurement_t *output);

#endif
