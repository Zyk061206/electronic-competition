#ifndef EC_DDS_SWEEP_H
#define EC_DDS_SWEEP_H

#include <stdbool.h>
#include <stdint.h>

typedef bool (*ec_dds_sweep_set_frequency_fn)(void *user,
                                               double frequency_hz);

typedef enum {
    EC_DDS_SWEEP_IDLE = 0,
    EC_DDS_SWEEP_WRITING,
    EC_DDS_SWEEP_DWELLING,
    EC_DDS_SWEEP_COMPLETE,
    EC_DDS_SWEEP_ERROR
} ec_dds_sweep_state_t;

typedef struct {
    ec_dds_sweep_set_frequency_fn set_frequency;
    void *user;
    double start_frequency_hz;
    double stop_frequency_hz;
    volatile double current_frequency_hz;
    uint16_t point_count;
    uint16_t dwell_ms;
    uint8_t write_repeats;
    uint8_t write_gap_ms;
    volatile uint16_t point_index;
    volatile uint8_t repeat_index;
    volatile uint32_t completed_sweep_count;
    volatile uint32_t write_error_count;
    uint32_t next_action_tick;
    volatile ec_dds_sweep_state_t state;
    bool external_advance;
    bool initialized;
} ec_dds_sweep_t;

bool ec_dds_sweep_init(ec_dds_sweep_t *sweep,
                       ec_dds_sweep_set_frequency_fn set_frequency,
                       void *user,
                       double start_frequency_hz,
                       double stop_frequency_hz,
                       uint16_t point_count,
                       uint16_t dwell_ms,
                       uint8_t write_repeats,
                       uint8_t write_gap_ms);
bool ec_dds_sweep_start(ec_dds_sweep_t *sweep, uint32_t now_ms);
void ec_dds_sweep_set_external_advance(ec_dds_sweep_t *sweep,
                                       bool enabled);
bool ec_dds_sweep_advance(ec_dds_sweep_t *sweep,
                          uint32_t now_ms);
void ec_dds_sweep_cancel(ec_dds_sweep_t *sweep);
void ec_dds_sweep_service(ec_dds_sweep_t *sweep, uint32_t now_ms);
double ec_dds_sweep_frequency_at(const ec_dds_sweep_t *sweep,
                                 uint16_t point_index);

#endif
