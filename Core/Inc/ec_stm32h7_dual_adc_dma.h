#ifndef EC_STM32H7_DUAL_ADC_DMA_H
#define EC_STM32H7_DUAL_ADC_DMA_H

#include "stm32h7xx_hal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define EC_STM32H7_DUAL_ADC_TIMER_BASE_TRIGGER UINT32_MAX

typedef struct {
    ADC_HandleTypeDef *master;
    ADC_HandleTypeDef *slave;
    TIM_HandleTypeDef *trigger_timer;
    uint32_t trigger_channel;
    uint32_t *buffer;
    size_t frame_count;
    bool manage_dcache;
    volatile uint32_t ready_mask;
    volatile uint32_t dropped_half_count;
    volatile uint32_t error_count;
    volatile uint32_t sample_rate_change_count;
    volatile float sample_rate_hz;
    bool running;
    bool trigger_paused;
} ec_stm32h7_dual_adc_dma_t;

/*
 * Each DMA word contains one simultaneous sample frame:
 * bits 15:0  = ADC master conversion
 * bits 31:16 = ADC slave conversion
 */
bool ec_stm32h7_dual_adc_dma_bind(
    ec_stm32h7_dual_adc_dma_t *stream,
    ADC_HandleTypeDef *master,
    ADC_HandleTypeDef *slave,
    TIM_HandleTypeDef *trigger_timer,
    uint32_t trigger_channel,
    uint32_t *buffer,
    size_t frame_count,
    bool manage_dcache);
bool ec_stm32h7_dual_adc_dma_start(
    ec_stm32h7_dual_adc_dma_t *stream);
void ec_stm32h7_dual_adc_dma_stop(
    ec_stm32h7_dual_adc_dma_t *stream);
/*
 * Pause only the external conversion trigger. ADC and circular DMA state are
 * kept intact, so sampling can resume without another ADC calibration.
 */
bool ec_stm32h7_dual_adc_dma_pause_trigger(
    ec_stm32h7_dual_adc_dma_t *stream);
bool ec_stm32h7_dual_adc_dma_resume_trigger(
    ec_stm32h7_dual_adc_dma_t *stream);
/*
 * Change a base-trigger timer rate without stopping or recalibrating the
 * ADCs. timer_clock_hz is the actual timer input clock after clock-tree
 * calibration. The timer is paused, PSC/ARR/CNT are updated, stale DMA-ready
 * flags are discarded, then triggering resumes.
 */
bool ec_stm32h7_dual_adc_dma_set_sample_rate(
    ec_stm32h7_dual_adc_dma_t *stream,
    uint32_t timer_clock_hz,
    float requested_sample_rate_hz,
    float *actual_sample_rate_hz);
bool ec_stm32h7_dual_adc_dma_take_ready(
    ec_stm32h7_dual_adc_dma_t *stream,
    const uint32_t **frames,
    size_t *frame_count,
    unsigned int *half_index);
/*
 * Atomically forget every pending half-buffer notification. This is useful
 * after a long foreground calculation: the DMA may have wrapped several
 * times, so an old ready bit no longer proves that its half is not currently
 * being overwritten. The next take_ready() then waits for a fresh callback.
 */
void ec_stm32h7_dual_adc_dma_discard_ready(
    ec_stm32h7_dual_adc_dma_t *stream);
bool ec_stm32h7_dual_adc_dma_half_callback(
    ec_stm32h7_dual_adc_dma_t *stream,
    ADC_HandleTypeDef *hadc);
bool ec_stm32h7_dual_adc_dma_full_callback(
    ec_stm32h7_dual_adc_dma_t *stream,
    ADC_HandleTypeDef *hadc);
bool ec_stm32h7_dual_adc_dma_error_callback(
    ec_stm32h7_dual_adc_dma_t *stream,
    ADC_HandleTypeDef *hadc);

#endif
