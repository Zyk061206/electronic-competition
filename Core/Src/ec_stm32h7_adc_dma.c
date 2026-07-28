#include "ec_stm32h7_adc_dma.h"

#define EC_CACHE_LINE_SIZE 32u

static bool take_ready_buffer(ec_stm32h7_adc_dma_t *stream,
                              const void **samples,
                              size_t *sample_count,
                              unsigned int *half_index);

static bool cache_layout_valid(const void *buffer, size_t half_bytes)
{
    return ((uintptr_t)buffer % EC_CACHE_LINE_SIZE) == 0u &&
           (half_bytes % EC_CACHE_LINE_SIZE) == 0u;
}

static HAL_StatusTypeDef trigger_start(ec_stm32h7_adc_dma_t *stream)
{
    if (!stream->trigger_timer) return HAL_OK;
    if (stream->trigger_channel == EC_STM32H7_TIMER_BASE_TRIGGER) {
        return HAL_TIM_Base_Start(stream->trigger_timer);
    }
    return HAL_TIM_OC_Start(stream->trigger_timer, stream->trigger_channel);
}

static void trigger_stop(ec_stm32h7_adc_dma_t *stream)
{
    if (!stream->trigger_timer) return;
    if (stream->trigger_channel == EC_STM32H7_TIMER_BASE_TRIGGER) {
        (void)HAL_TIM_Base_Stop(stream->trigger_timer);
    } else {
        (void)HAL_TIM_OC_Stop(stream->trigger_timer,
                              stream->trigger_channel);
    }
}

static bool bind_buffer(ec_stm32h7_adc_dma_t *stream,
                        ADC_HandleTypeDef *hadc,
                        TIM_HandleTypeDef *trigger_timer,
                        uint32_t trigger_channel,
                        void *buffer,
                        size_t sample_count,
                        size_t channel_count,
                        uint8_t element_size,
                        bool manage_dcache)
{
    size_t half_samples;
    if (!stream || !hadc || !buffer || sample_count < 2u ||
        (sample_count & 1u) != 0u || channel_count == 0u) return false;
    half_samples = sample_count / 2u;
    if ((half_samples % channel_count) != 0u ||
        sample_count > UINT32_MAX) return false;
    if (manage_dcache &&
        !cache_layout_valid(buffer, half_samples * element_size)) {
        return false;
    }
    stream->hadc = hadc;
    stream->trigger_timer = trigger_timer;
    stream->trigger_channel = trigger_channel;
    stream->buffer = buffer;
    stream->element_size = element_size;
    stream->sample_count = sample_count;
    stream->channel_count = channel_count;
    stream->manage_dcache = manage_dcache;
    stream->calibrate_on_start = true;
    stream->ready_mask = 0u;
    stream->dropped_half_count = 0u;
    stream->error_count = 0u;
    stream->running = false;
    return true;
}

bool ec_stm32h7_adc_dma_bind(ec_stm32h7_adc_dma_t *stream,
                              ADC_HandleTypeDef *hadc,
                              TIM_HandleTypeDef *trigger_timer,
                              uint32_t trigger_channel,
                              uint16_t *buffer,
                              size_t sample_count,
                              size_t channel_count,
                              bool manage_dcache)
{
    return bind_buffer(stream, hadc, trigger_timer, trigger_channel, buffer,
                       sample_count, channel_count, sizeof(uint16_t),
                       manage_dcache);
}

bool ec_stm32h7_adc_dma_bind_u32(ec_stm32h7_adc_dma_t *stream,
                                  ADC_HandleTypeDef *hadc,
                                  TIM_HandleTypeDef *trigger_timer,
                                  uint32_t trigger_channel,
                                  uint32_t *buffer,
                                  size_t sample_count,
                                  size_t channel_count,
                                  bool manage_dcache)
{
    return bind_buffer(stream, hadc, trigger_timer, trigger_channel, buffer,
                       sample_count, channel_count, sizeof(uint32_t),
                       manage_dcache);
}

bool ec_stm32h7_adc_dma_start(ec_stm32h7_adc_dma_t *stream)
{
    size_t byte_count;
    if (!stream || !stream->hadc || !stream->buffer || stream->running) {
        return false;
    }
    stream->ready_mask = 0u;
    byte_count = stream->sample_count * stream->element_size;
    if (stream->manage_dcache) {
        SCB_CleanInvalidateDCache_by_Addr(
            (uint32_t *)(void *)stream->buffer, (int32_t)byte_count);
    }
    if (stream->calibrate_on_start &&
        HAL_ADCEx_Calibration_Start(stream->hadc,
                                    ADC_CALIB_OFFSET_LINEARITY,
                                    ADC_SINGLE_ENDED) != HAL_OK) {
        return false;
    }
    stream->running = true;
    if (HAL_ADC_Start_DMA(stream->hadc, (uint32_t *)stream->buffer,
                          (uint32_t)stream->sample_count) != HAL_OK) {
        stream->running = false;
        return false;
    }
    if (trigger_start(stream) != HAL_OK) {
        (void)HAL_ADC_Stop_DMA(stream->hadc);
        stream->running = false;
        return false;
    }
    return true;
}

void ec_stm32h7_adc_dma_stop(ec_stm32h7_adc_dma_t *stream)
{
    if (!stream || !stream->hadc) return;
    stream->running = false;
    trigger_stop(stream);
    (void)HAL_ADC_Stop_DMA(stream->hadc);
}

static bool mark_ready(ec_stm32h7_adc_dma_t *stream, unsigned int half)
{
    uint32_t bit;
    uint8_t *start;
    size_t half_samples;
    if (!stream || !stream->running || half > 1u) return false;
    bit = (uint32_t)1u << half;
    half_samples = stream->sample_count / 2u;
    start = (uint8_t *)stream->buffer +
            half * half_samples * stream->element_size;
    if (stream->manage_dcache) {
        SCB_InvalidateDCache_by_Addr(
            (uint32_t *)(void *)start,
            (int32_t)(half_samples * stream->element_size));
    }
    if ((stream->ready_mask & bit) != 0u) {
        ++stream->dropped_half_count;
    }
    stream->ready_mask |= bit;
    return true;
}

bool ec_stm32h7_adc_dma_half_callback(ec_stm32h7_adc_dma_t *stream,
                                      ADC_HandleTypeDef *hadc)
{
    return stream && hadc == stream->hadc && mark_ready(stream, 0u);
}

bool ec_stm32h7_adc_dma_full_callback(ec_stm32h7_adc_dma_t *stream,
                                      ADC_HandleTypeDef *hadc)
{
    return stream && hadc == stream->hadc && mark_ready(stream, 1u);
}

bool ec_stm32h7_adc_dma_error_callback(ec_stm32h7_adc_dma_t *stream,
                                       ADC_HandleTypeDef *hadc)
{
    if (!stream || hadc != stream->hadc) return false;
    ++stream->error_count;
    return true;
}

bool ec_stm32h7_adc_dma_take_ready(ec_stm32h7_adc_dma_t *stream,
                                   const uint16_t **samples,
                                   size_t *sample_count,
                                   unsigned int *half_index)
{
    const void *generic_samples;
    if (!stream || !samples ||
        stream->element_size != sizeof(uint16_t)) return false;
    if (!take_ready_buffer(stream, &generic_samples, sample_count,
                           half_index)) return false;
    *samples = generic_samples;
    return true;
}

bool ec_stm32h7_adc_dma_take_ready_u32(ec_stm32h7_adc_dma_t *stream,
                                       const uint32_t **samples,
                                       size_t *sample_count,
                                       unsigned int *half_index)
{
    const void *generic_samples;
    if (!stream || !samples ||
        stream->element_size != sizeof(uint32_t)) return false;
    if (!take_ready_buffer(stream, &generic_samples, sample_count,
                           half_index)) return false;
    *samples = generic_samples;
    return true;
}

static bool take_ready_buffer(ec_stm32h7_adc_dma_t *stream,
                              const void **samples,
                              size_t *sample_count,
                              unsigned int *half_index)
{
    uint32_t primask;
    unsigned int half;
    uint32_t bit;
    size_t half_samples;
    if (!stream || !samples || !sample_count || !half_index) return false;
    primask = __get_PRIMASK();
    __disable_irq();
    if ((stream->ready_mask & 1u) != 0u) {
        half = 0u;
    } else if ((stream->ready_mask & 2u) != 0u) {
        half = 1u;
    } else {
        if (primask == 0u) __enable_irq();
        return false;
    }
    bit = (uint32_t)1u << half;
    stream->ready_mask &= ~bit;
    if (primask == 0u) __enable_irq();
    half_samples = stream->sample_count / 2u;
    *samples = (const uint8_t *)stream->buffer +
               half * half_samples * stream->element_size;
    *sample_count = half_samples;
    *half_index = half;
    return true;
}

size_t ec_stm32h7_adc_dma_frames_per_half(
    const ec_stm32h7_adc_dma_t *stream)
{
    if (!stream || stream->channel_count == 0u) return 0u;
    return stream->sample_count / 2u / stream->channel_count;
}
