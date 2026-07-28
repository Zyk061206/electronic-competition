#include "ec_stm32h7_dual_adc_dma.h"

#define EC_CACHE_LINE_SIZE 32u

static HAL_StatusTypeDef trigger_start(
    ec_stm32h7_dual_adc_dma_t *stream)
{
    if (!stream->trigger_timer) return HAL_OK;
    if (stream->trigger_channel ==
        EC_STM32H7_DUAL_ADC_TIMER_BASE_TRIGGER) {
        return HAL_TIM_Base_Start(stream->trigger_timer);
    }
    return HAL_TIM_OC_Start(stream->trigger_timer,
                            stream->trigger_channel);
}

static void trigger_stop(ec_stm32h7_dual_adc_dma_t *stream)
{
    if (!stream->trigger_timer) return;
    if (stream->trigger_channel ==
        EC_STM32H7_DUAL_ADC_TIMER_BASE_TRIGGER) {
        (void)HAL_TIM_Base_Stop(stream->trigger_timer);
    } else {
        (void)HAL_TIM_OC_Stop(stream->trigger_timer,
                              stream->trigger_channel);
    }
}

bool ec_stm32h7_dual_adc_dma_bind(
    ec_stm32h7_dual_adc_dma_t *stream,
    ADC_HandleTypeDef *master,
    ADC_HandleTypeDef *slave,
    TIM_HandleTypeDef *trigger_timer,
    uint32_t trigger_channel,
    uint32_t *buffer,
    size_t frame_count,
    bool manage_dcache)
{
    const size_t half_bytes = frame_count / 2u * sizeof(uint32_t);

    if (!stream || !master || !slave || !buffer ||
        master == slave || frame_count < 2u ||
        (frame_count & 1u) != 0u || frame_count > UINT32_MAX) {
        return false;
    }
    if (manage_dcache &&
        ((((uintptr_t)buffer % EC_CACHE_LINE_SIZE) != 0u) ||
         ((half_bytes % EC_CACHE_LINE_SIZE) != 0u))) {
        return false;
    }

    stream->master = master;
    stream->slave = slave;
    stream->trigger_timer = trigger_timer;
    stream->trigger_channel = trigger_channel;
    stream->buffer = buffer;
    stream->frame_count = frame_count;
    stream->manage_dcache = manage_dcache;
    stream->ready_mask = 0u;
    stream->dropped_half_count = 0u;
    stream->error_count = 0u;
    stream->running = false;
    return true;
}

bool ec_stm32h7_dual_adc_dma_start(
    ec_stm32h7_dual_adc_dma_t *stream)
{
    const size_t bytes =
        stream ? stream->frame_count * sizeof(uint32_t) : 0u;

    if (!stream || !stream->master || !stream->slave ||
        !stream->buffer || stream->running) {
        return false;
    }

    stream->ready_mask = 0u;
    if (stream->manage_dcache) {
        SCB_CleanInvalidateDCache_by_Addr(
            stream->buffer, (int32_t)bytes);
    }

    if (HAL_ADCEx_Calibration_Start(
            stream->slave,
            ADC_CALIB_OFFSET_LINEARITY,
            ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(
            stream->master,
            ADC_CALIB_OFFSET_LINEARITY,
            ADC_SINGLE_ENDED) != HAL_OK) {
        return false;
    }

    /*
     * HAL_ADCEx_MultiModeStart_DMA() starts the DMA stream but does not enable
     * ADC DMA request generation.  Enforce unlimited requests here so this
     * reusable module remains safe if CubeMX leaves DMNGT at its DR-only
     * default while a circular DMA stream is configured.
     */
    MODIFY_REG(stream->master->Instance->CFGR,
               ADC_CFGR_DMNGT,
               ADC_CONVERSIONDATA_DMA_CIRCULAR);

    stream->running = true;
    if (HAL_ADCEx_MultiModeStart_DMA(
            stream->master,
            stream->buffer,
            (uint32_t)stream->frame_count) != HAL_OK) {
        stream->running = false;
        return false;
    }

    if (trigger_start(stream) != HAL_OK) {
        (void)HAL_ADCEx_MultiModeStop_DMA(stream->master);
        stream->running = false;
        return false;
    }
    return true;
}

void ec_stm32h7_dual_adc_dma_stop(
    ec_stm32h7_dual_adc_dma_t *stream)
{
    if (!stream || !stream->master) return;
    stream->running = false;
    trigger_stop(stream);
    (void)HAL_ADCEx_MultiModeStop_DMA(stream->master);
}

static bool mark_ready(ec_stm32h7_dual_adc_dma_t *stream,
                       unsigned int half)
{
    uint32_t bit;
    uint32_t *start;
    const size_t half_frames =
        stream ? stream->frame_count / 2u : 0u;

    if (!stream || !stream->running || half > 1u) return false;
    bit = (uint32_t)1u << half;
    start = stream->buffer + half * half_frames;

    if (stream->manage_dcache) {
        SCB_InvalidateDCache_by_Addr(
            start, (int32_t)(half_frames * sizeof(uint32_t)));
    }
    if ((stream->ready_mask & bit) != 0u) {
        stream->dropped_half_count++;
    }
    stream->ready_mask |= bit;
    return true;
}

bool ec_stm32h7_dual_adc_dma_half_callback(
    ec_stm32h7_dual_adc_dma_t *stream,
    ADC_HandleTypeDef *hadc)
{
    return stream && hadc == stream->master &&
           mark_ready(stream, 0u);
}

bool ec_stm32h7_dual_adc_dma_full_callback(
    ec_stm32h7_dual_adc_dma_t *stream,
    ADC_HandleTypeDef *hadc)
{
    return stream && hadc == stream->master &&
           mark_ready(stream, 1u);
}

bool ec_stm32h7_dual_adc_dma_error_callback(
    ec_stm32h7_dual_adc_dma_t *stream,
    ADC_HandleTypeDef *hadc)
{
    if (!stream ||
        (hadc != stream->master && hadc != stream->slave)) {
        return false;
    }
    stream->error_count++;
    return true;
}

bool ec_stm32h7_dual_adc_dma_take_ready(
    ec_stm32h7_dual_adc_dma_t *stream,
    const uint32_t **frames,
    size_t *frame_count,
    unsigned int *half_index)
{
    uint32_t primask;
    uint32_t bit;
    unsigned int half;
    size_t half_frames;

    if (!stream || !frames || !frame_count || !half_index) {
        return false;
    }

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

    half_frames = stream->frame_count / 2u;
    *frames = stream->buffer + half * half_frames;
    *frame_count = half_frames;
    *half_index = half;
    return true;
}
