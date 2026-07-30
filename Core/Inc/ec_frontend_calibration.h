#ifndef EC_FRONTEND_CALIBRATION_H
#define EC_FRONTEND_CALIBRATION_H

#include "ec_periodic_signal_analyzer.h"

/*
 * Returns the input-referred voltage multiplier for a component measured at
 * the STM32 ADC input. The table is linearly interpolated by frequency and
 * clamped to its 10 kHz ... 500 kHz calibration range.
 */
float ec_frontend_calibration_scale(float frequency_hz);

/*
 * Converts every detected spectral component from ADC-input volts to the
 * voltage before the analog front end. Vpp and RMS are then rebuilt from the
 * individually corrected component amplitudes and phases.
 */
void ec_frontend_calibration_apply(
    ec_periodic_signal_result_t *result);

/*
 * Rebuilds Vpp/RMS after already input-referred component amplitudes have
 * been combined or filtered by another module.
 */
void ec_frontend_calibration_recalculate(
    ec_periodic_signal_result_t *result);

#endif
