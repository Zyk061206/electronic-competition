#include "ec_dds_sweep.h"

#include <math.h>
#include <stddef.h>

static bool tick_reached(uint32_t now, uint32_t target)
{
    return (int32_t)(now - target) >= 0;
}

double ec_dds_sweep_frequency_at(const ec_dds_sweep_t *sweep,
                                 uint16_t point_index)
{
    double exponent;
    double ratio;

    if (!sweep || sweep->point_count < 2u) return 0.0;
    if (point_index >= sweep->point_count - 1u) {
        return sweep->stop_frequency_hz;
    }
    exponent = (double)point_index /
               (double)(sweep->point_count - 1u);
    ratio = sweep->stop_frequency_hz /
            sweep->start_frequency_hz;
    return sweep->start_frequency_hz * pow(ratio, exponent);
}

bool ec_dds_sweep_init(ec_dds_sweep_t *sweep,
                       ec_dds_sweep_set_frequency_fn set_frequency,
                       void *user,
                       double start_frequency_hz,
                       double stop_frequency_hz,
                       uint16_t point_count,
                       uint16_t dwell_ms,
                       uint8_t write_repeats,
                       uint8_t write_gap_ms)
{
    if (!sweep || !set_frequency ||
        start_frequency_hz <= 0.0 ||
        stop_frequency_hz <= start_frequency_hz ||
        point_count < 2u || dwell_ms == 0u ||
        write_repeats == 0u) {
        return false;
    }

    sweep->set_frequency = set_frequency;
    sweep->user = user;
    sweep->start_frequency_hz = start_frequency_hz;
    sweep->stop_frequency_hz = stop_frequency_hz;
    sweep->current_frequency_hz = start_frequency_hz;
    sweep->point_count = point_count;
    sweep->dwell_ms = dwell_ms;
    sweep->write_repeats = write_repeats;
    sweep->write_gap_ms = write_gap_ms;
    sweep->point_index = 0u;
    sweep->repeat_index = 0u;
    sweep->completed_sweep_count = 0u;
    sweep->write_error_count = 0u;
    sweep->next_action_tick = 0u;
    sweep->state = EC_DDS_SWEEP_IDLE;
    sweep->external_advance = false;
    sweep->initialized = true;
    return true;
}

bool ec_dds_sweep_start(ec_dds_sweep_t *sweep, uint32_t now_ms)
{
    if (!sweep || !sweep->initialized) return false;

    sweep->point_index = 0u;
    sweep->repeat_index = 0u;
    sweep->current_frequency_hz =
        ec_dds_sweep_frequency_at(sweep, 0u);
    sweep->next_action_tick = now_ms;
    sweep->state = EC_DDS_SWEEP_WRITING;
    return true;
}

void ec_dds_sweep_set_external_advance(ec_dds_sweep_t *sweep,
                                       bool enabled)
{
    if (!sweep) return;
    sweep->external_advance = enabled;
}

bool ec_dds_sweep_advance(ec_dds_sweep_t *sweep,
                          uint32_t now_ms)
{
    if (!sweep || !sweep->initialized ||
        sweep->state != EC_DDS_SWEEP_DWELLING) {
        return false;
    }

    if (sweep->point_index + 1u >= sweep->point_count) {
        sweep->completed_sweep_count++;
        sweep->state = EC_DDS_SWEEP_COMPLETE;
        return true;
    }

    sweep->point_index++;
    sweep->repeat_index = 0u;
    sweep->current_frequency_hz =
        ec_dds_sweep_frequency_at(
            sweep, sweep->point_index);
    sweep->state = EC_DDS_SWEEP_WRITING;
    sweep->next_action_tick = now_ms;
    return true;
}

void ec_dds_sweep_cancel(ec_dds_sweep_t *sweep)
{
    if (!sweep || !sweep->initialized) return;
    sweep->state = EC_DDS_SWEEP_IDLE;
}

void ec_dds_sweep_service(ec_dds_sweep_t *sweep, uint32_t now_ms)
{
    if (!sweep || !sweep->initialized ||
        !tick_reached(now_ms, sweep->next_action_tick)) {
        return;
    }

    if (sweep->state == EC_DDS_SWEEP_WRITING) {
        if (!sweep->set_frequency(
                sweep->user, sweep->current_frequency_hz)) {
            sweep->write_error_count++;
            sweep->state = EC_DDS_SWEEP_ERROR;
            return;
        }

        sweep->repeat_index++;
        if (sweep->repeat_index < sweep->write_repeats) {
            sweep->next_action_tick =
                now_ms + sweep->write_gap_ms;
        } else {
            sweep->state = EC_DDS_SWEEP_DWELLING;
            sweep->next_action_tick =
                now_ms + sweep->dwell_ms;
        }
        return;
    }

    if (sweep->state == EC_DDS_SWEEP_DWELLING) {
        if (sweep->external_advance) return;
        (void)ec_dds_sweep_advance(sweep, now_ms);
    }
}
