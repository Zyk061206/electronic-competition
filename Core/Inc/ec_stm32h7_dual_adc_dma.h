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
    bool running;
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
bool ec_stm32h7_dual_adc_dma_take_ready(
    ec_stm32h7_dual_adc_dma_t *stream,
    const uint32_t **frames,
    size_t *frame_count,
    unsigned int *half_index);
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
