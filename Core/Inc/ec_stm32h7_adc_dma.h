#ifndef EC_STM32H7_ADC_DMA_H
#define EC_STM32H7_ADC_DMA_H

#include "stm32h7xx_hal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define EC_STM32H7_TIMER_BASE_TRIGGER UINT32_MAX

typedef struct {
    ADC_HandleTypeDef *hadc;
    TIM_HandleTypeDef *trigger_timer;
    uint32_t trigger_channel;
    void *buffer;
    uint8_t element_size;
    size_t sample_count;
    size_t channel_count;
    bool manage_dcache;
    bool calibrate_on_start;
    volatile uint32_t ready_mask;
    volatile uint32_t dropped_half_count;
    volatile uint32_t error_count;
    bool running;
} ec_stm32h7_adc_dma_t;

bool ec_stm32h7_adc_dma_bind(ec_stm32h7_adc_dma_t *stream,
                              ADC_HandleTypeDef *hadc,
                              TIM_HandleTypeDef *trigger_timer,
                              uint32_t trigger_channel,
                              uint16_t *buffer,
                              size_t sample_count,
                              size_t channel_count,
                              bool manage_dcache);
bool ec_stm32h7_adc_dma_bind_u32(ec_stm32h7_adc_dma_t *stream,
                                  ADC_HandleTypeDef *hadc,
                                  TIM_HandleTypeDef *trigger_timer,
                                  uint32_t trigger_channel,
                                  uint32_t *buffer,
                                  size_t sample_count,
                                  size_t channel_count,
                                  bool manage_dcache);
bool ec_stm32h7_adc_dma_start(ec_stm32h7_adc_dma_t *stream);
void ec_stm32h7_adc_dma_stop(ec_stm32h7_adc_dma_t *stream);
bool ec_stm32h7_adc_dma_take_ready(ec_stm32h7_adc_dma_t *stream,
                                   const uint16_t **samples,
                                   size_t *sample_count,
                                   unsigned int *half_index);
bool ec_stm32h7_adc_dma_take_ready_u32(ec_stm32h7_adc_dma_t *stream,
                                       const uint32_t **samples,
                                       size_t *sample_count,
                                       unsigned int *half_index);
bool ec_stm32h7_adc_dma_half_callback(ec_stm32h7_adc_dma_t *stream,
                                      ADC_HandleTypeDef *hadc);
bool ec_stm32h7_adc_dma_full_callback(ec_stm32h7_adc_dma_t *stream,
                                      ADC_HandleTypeDef *hadc);
bool ec_stm32h7_adc_dma_error_callback(ec_stm32h7_adc_dma_t *stream,
                                       ADC_HandleTypeDef *hadc);
size_t ec_stm32h7_adc_dma_frames_per_half(
    const ec_stm32h7_adc_dma_t *stream);

#endif
