#ifndef EC_SIGNAL_METRICS_H
#define EC_SIGNAL_METRICS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    float mean_raw;
    float minimum_raw;
    float maximum_raw;
    float dc_voltage;
    float minimum_voltage;
    float maximum_voltage;
    float peak_to_peak_voltage;
    float ac_rms_voltage;
    float frequency_hz;
    uint32_t positive_crossing_count;
    bool frequency_valid;
} ec_signal_metrics_t;

/*
 * 分析规则排列的多通道ADC数据。
 * frequency_hz使用“穿过本块平均值的正向过零点”估算，因此输入可以带直流偏置。
 * 当峰峰值低于minimum_p2p_raw或本块不足两个正向过零点时，频率无效。
 */
bool ec_signal_metrics_analyze_interleaved_u16(
    const uint16_t *samples,
    size_t frame_count,
    size_t channel_count,
    size_t channel_index,
    float sample_rate_hz,
    uint32_t full_scale_code,
    float reference_voltage,
    float minimum_p2p_raw,
    ec_signal_metrics_t *result);

#endif
