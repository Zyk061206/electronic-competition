/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ec_g_measurement_app.h"
#include "ec_g_vgus_display.h"
#include "ec_stm32h7_dual_adc_dma.h"
#include "ec_two_button.h"
#include "ec_vgus.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define APP_ADC_CHANNEL_COUNT    2u
/*
 * Each DMA half contains one complete 4096-frame FFT capture.  A smaller
 * half-buffer forced the foreground task to concatenate blocks separated by
 * many dropped DMA intervals while the previous FFT was running.  Those
 * phase discontinuities preserved time-domain RMS/Vpp but corrupted the FFT
 * amplitude in a frequency-dependent way.
 */
#define APP_ADC_BUFFER_FRAMES    8192u
/*
 * Board VREF+ measured at 3.30 V with the final independent 5 V supply.
 * All ADC voltage and spectrum-amplitude results are input-referred through
 * this value, so it must track the actual VREF+ rather than USB-only power.
 */
#define APP_ADC_REFERENCE_V      3.30f
#define APP_ADC_FULL_SCALE       65535u
/*
 * Oscilloscope-referenced two-point amplitude calibration. Before the
 * final scale, 50.0 mVpp produced 49.3 mVpp and a 250.0 mVpp check
 * produced 247.8 mVpp after the former one-point correction. A
 * least-squares gain constrained through zero gives 1.02285072 and keeps
 * both levels close without introducing a false nonzero amplitude.
 */
#define APP_ADC_AMPLITUDE_CALIBRATION 1.02285072f
/*
 * Board measurements show that this generated RCC/TIM3 configuration counts
 * at 100 MHz. The ADC delivered about 1.344 MS/s when overdriven by a 2 MHz
 * request, which means triggers were being lost. ARR=74 requests a uniform
 * 1.333 MS/s, just below that measured throughput limit, and still provides
 * about 2.67 samples per cycle at the G-topic 500 kHz upper limit.
 */
#define APP_ADC_SAMPLE_RATE_HZ   1333333.0f
#define APP_ADC_VERIFY_RATE_1_HZ 1315789.0f
#define APP_ADC_VERIFY_RATE_2_HZ 1298701.0f
#define APP_TIM3_EFFECTIVE_CLOCK_HZ 100000000u
/*
 * The timer clock is derived from the board's HSI. A four-point calibration
 * against 50/100/300/500 kHz references showed a stable -0.237 % frequency
 * scale error. Correct the effective sample cadence without changing ARR.
 */
#define APP_ADC_FREQUENCY_CALIBRATION 1.00236984f
#define APP_ADC_VREF_SETTLE_MS   1000u

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart7;

/* USER CODE BEGIN PV */
/*
 * ADC1 DMA数据顺序由CubeMX中的Rank决定：
 *   [PC0/ADC1_INP10, PA1/ADC1_INP17, PC0, PA1, ...]
 *
 * STM32H743的D-Cache当前没有启用，因此DMA模块的manage_dcache参数使用false。
 * 如果以后启用D-Cache，需要重新检查DMA缓冲区所在RAM以及Cache一致性。
 */
static uint32_t g_adc_dma_buffer[APP_ADC_BUFFER_FRAMES]
    __attribute__((aligned(32)));
static ec_stm32h7_dual_adc_dma_t g_adc_stream;
/*
 * Three nearby, pairwise-distinct TIM3 dividers (75/76/77) retain at least
 * 2.6 samples per 500 kHz cycle. A real 10...500 kHz component stays at the
 * same frequency in all three captures, whereas a >=1 MHz component aliases
 * to a different apparent frequency at each rate and can be rejected.
 */
static const float g_adc_validation_sample_rates_hz[
    EC_G_VALIDATION_RATE_COUNT] = {
        APP_ADC_SAMPLE_RATE_HZ,
        APP_ADC_VERIFY_RATE_1_HZ,
        APP_ADC_VERIFY_RATE_2_HZ
    };
ec_vgus_t g_vgus;
ec_g_vgus_display_t g_g_vgus_display;
ec_two_button_t g_board_buttons;

volatile float g_adc_pc4_raw = 0.0f;
volatile float g_adc_pa6_raw = 0.0f;
volatile float g_adc_pc4_v = 0.0f;
volatile float g_adc_pa6_v = 0.0f;
volatile uint32_t g_adc_block_count = 0u;
volatile uint32_t g_adc_last_half = 0u;
volatile uint32_t g_adc_dropped_half_count = 0u;
volatile uint32_t g_adc_error_count = 0u;
volatile uint32_t g_adc_start_status = 0u;
volatile uint32_t g_adc_first_packed = 0u;
volatile uint32_t g_adc_dual_ccr = 0u;
volatile uint32_t g_adc_kernel_clock_hz = 0u;
volatile uint32_t g_adc_clock_hz = 0u;
volatile uint32_t g_tim3_prescaler = 0u;
volatile uint32_t g_tim3_autoreload = 0u;
volatile float g_adc_analysis_sample_rate_hz = 0.0f;
volatile uint32_t g_adc_dma_callback_count = 0u;
volatile uint32_t g_adc_dma_interval_cycles = 0u;
volatile uint32_t g_adc_dma_min_interval_cycles = UINT32_MAX;
volatile float g_adc_dma_measured_max_sample_rate_hz = 0.0f;
static uint32_t g_adc_dma_previous_callback_cycle = 0u;

volatile float g_pc4_min_v = 0.0f;
volatile float g_pc4_max_v = 0.0f;
volatile float g_pc4_vpp = 0.0f;
volatile float g_pc4_ac_rms_v = 0.0f;
volatile float g_pc4_frequency_hz = 0.0f;
volatile uint32_t g_pc4_frequency_valid = 0u;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC2_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
static void MX_UART7_Init(void);
/* USER CODE BEGIN PFP */
static void App_ProcessAdc(void);
static void App_RecordAdcDmaTiming(ADC_HandleTypeDef *hadc);
static void App_ServiceUi(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void App_RecordAdcDmaTiming(ADC_HandleTypeDef *hadc)
{
  uint32_t now;
  uint32_t interval;
  float expected_interval;

  if (hadc != g_adc_stream.master ||
      (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u ||
      g_adc_stream.sample_rate_hz <= 0.0f)
  {
    return;
  }

  now = DWT->CYCCNT;
  if (g_adc_dma_callback_count > 0u)
  {
    interval = now - g_adc_dma_previous_callback_cycle;
    expected_interval =
        ((float)(APP_ADC_BUFFER_FRAMES / 2u) *
         (float)SystemCoreClock) /
        g_adc_stream.sample_rate_hz;

    /*
     * Halting the core does not necessarily halt DMA. On resume, pending
     * half/full callbacks can run almost back-to-back. Reject both those
     * short intervals and the long debugger halt; neither represents the
     * ADC sample cadence.
     */
    if ((float)interval >= 0.75f * expected_interval &&
        (float)interval <= 1.25f * expected_interval)
    {
      g_adc_dma_interval_cycles = interval;
      if (interval < g_adc_dma_min_interval_cycles)
      {
        g_adc_dma_min_interval_cycles = interval;
      }
      g_adc_dma_measured_max_sample_rate_hz =
          ((float)(APP_ADC_BUFFER_FRAMES / 2u) *
           (float)SystemCoreClock) /
          (float)interval;
    }
  }
  g_adc_dma_previous_callback_cycle = now;
  g_adc_dma_callback_count++;
}

static void App_ProcessAdc(void)
{
  const uint32_t *packed_frames;
  size_t frame_count;
  unsigned int half_index;

  /*
   * Process at most one DMA half per main-loop pass. At high dynamic sample
   * rates the producer can outrun the O0/debug signal analysis; draining in
   * a while-loop would then starve the DDS sweep and HMI services forever.
   * A later DMA callback may replace an unprocessed half and records that in
   * dropped_half_count, which is preferable to freezing all control logic.
   */
  if (ec_stm32h7_dual_adc_dma_take_ready(&g_adc_stream,
                                         &packed_frames,
                                         &frame_count,
                                         &half_index))
  {
    /*
     * FFT analysis is deliberately one-shot. While the display is sending
     * its complete 320-point curves, discard ready DMA halves instead of
     * running another 20-30 ms FFT between every serial frame.
     */
    if (!ec_g_vgus_display_analysis_requested(
            &g_g_vgus_display))
    {
      g_adc_last_half = half_index;
      g_adc_block_count++;
      g_adc_dropped_half_count =
          g_adc_stream.dropped_half_count;
      g_adc_error_count = g_adc_stream.error_count;
      return;
    }

    /*
     * Cortex-M7 is little-endian, so each packed 32-bit frame appears as
     * [ADC1 low half-word, ADC2 high half-word] to the interleaved analyzer.
     */
    const uint16_t *samples =
        (const uint16_t *)(const void *)packed_frames;
    const float raw_to_voltage =
        APP_ADC_REFERENCE_V / (float)APP_ADC_FULL_SCALE;
    /*
     * The timer rate is now deliberately below the measured ADC throughput,
     * so every trigger is accepted and samples are uniform. Use that stable
     * rate for analysis. A DWT callback interval is only diagnostic because
     * debugger halt/resume can bunch pending DMA callbacks together.
     */
    const float analysis_sample_rate_hz =
        (g_adc_stream.sample_rate_hz > 0.0f)
        ? g_adc_stream.sample_rate_hz *
            APP_ADC_FREQUENCY_CALIBRATION
        : APP_ADC_SAMPLE_RATE_HZ *
            APP_ADC_FREQUENCY_CALIBRATION;
    bool completed;

    g_adc_analysis_sample_rate_hz =
        analysis_sample_rate_hz;

    if (frame_count > 0u)
    {
      g_adc_first_packed = packed_frames[0];
    }
    g_adc_dual_ccr = ADC12_COMMON->CCR;

    completed =
        ec_g_measurement_app_process_interleaved_u16(
            samples,
            frame_count,
            analysis_sample_rate_hz);

    /*
     * G-topic uses PC4/ADC1 from the simultaneous stream. ADC DMA remains
     * continuous, but the physical START key requests exactly one FFT
     * analysis and one complete display refresh.
     */
    if (completed && g_g_measurement_app.result.valid)
    {
      g_adc_pc4_raw = g_g_measurement_app.result.mean_raw;
      g_adc_pc4_v =
          g_g_measurement_app.result.mean_raw * raw_to_voltage;
      g_pc4_vpp = g_g_measurement_app.result.vpp_v;
      g_pc4_ac_rms_v =
          g_g_measurement_app.result.true_rms_v;
      g_pc4_frequency_hz =
          g_g_measurement_app.result.fundamental_hz;
      g_pc4_frequency_valid = 1u;
    }
    else if (completed)
    {
      g_pc4_frequency_valid = 0u;
    }
    g_adc_last_half = half_index;
    g_adc_block_count++;
  }

  g_adc_dropped_half_count = g_adc_stream.dropped_half_count;
  g_adc_error_count = g_adc_stream.error_count;
}

static void App_ServiceUi(void)
{
  ec_two_button_service(&g_board_buttons);
  if (ec_two_button_take_period_press(&g_board_buttons))
  {
    ec_g_vgus_display_toggle_period(&g_g_vgus_display);
  }
  if (ec_two_button_take_start_press(&g_board_buttons))
  {
    ec_g_vgus_display_request_measurement(
        &g_g_vgus_display);
  }
  ec_g_vgus_display_service(&g_g_vgus_display);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0u;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC2_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_UART7_Init();
  /* USER CODE BEGIN 2 */
  g_adc_kernel_clock_hz =
      HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_ADC);
  g_adc_clock_hz = g_adc_kernel_clock_hz / 2u;

  /*
   * 本板VREF+上电后存在可测的建立过程。RM0433建议VREF+变化超过10%后
   * 重新校准ADC，因此应等待参考电压稳定，再由采集模块执行完整校准。
   */
  HAL_Delay(APP_ADC_VREF_SETTLE_MS);

  if (!ec_vgus_init(&g_vgus, &huart7))
  {
    g_adc_start_status = 0xE3u;
    Error_Handler();
  }

  if (!ec_two_button_init(
          &g_board_buttons,
          PERIOD_KEY_GPIO_Port,
          PERIOD_KEY_Pin,
          START_KEY_GPIO_Port,
          START_KEY_Pin))
  {
    g_adc_start_status = 0xE4u;
    Error_Handler();
  }

  if (!ec_stm32h7_dual_adc_dma_bind(
          &g_adc_stream,
          &hadc1,
          &hadc2,
          &htim3,
          EC_STM32H7_DUAL_ADC_TIMER_BASE_TRIGGER,
          g_adc_dma_buffer,
          APP_ADC_BUFFER_FRAMES,
          false))
  {
    g_adc_start_status = 0xE1u;
    Error_Handler();
  }

  if (!ec_g_measurement_app_init(
          APP_ADC_REFERENCE_V /
              (float)APP_ADC_FULL_SCALE *
              APP_ADC_AMPLITUDE_CALIBRATION,
          APP_ADC_CHANNEL_COUNT,
          0u,
          &g_adc_stream,
          APP_TIM3_EFFECTIVE_CLOCK_HZ,
          g_adc_validation_sample_rates_hz,
          EC_G_VALIDATION_RATE_COUNT))
  {
    g_adc_start_status = 0xE7u;
    Error_Handler();
  }

  if (!ec_g_vgus_display_init(
          &g_g_vgus_display,
          &g_vgus,
          &g_g_measurement_app))
  {
    g_adc_start_status = 0xE5u;
    Error_Handler();
  }

  if (!ec_stm32h7_dual_adc_dma_set_sample_rate(
          &g_adc_stream,
          APP_TIM3_EFFECTIVE_CLOCK_HZ,
          APP_ADC_SAMPLE_RATE_HZ,
          NULL))
  {
    g_adc_start_status = 0xE6u;
    Error_Handler();
  }
  g_tim3_prescaler = TIM3->PSC;
  g_tim3_autoreload = TIM3->ARR;

  if (!ec_stm32h7_dual_adc_dma_start(&g_adc_stream))
  {
    g_adc_start_status = 0xE2u;
    Error_Handler();
  }

  g_adc_start_status = 1u;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    App_ServiceUi();
    App_ProcessAdc();
    App_ServiceUi();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 50;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInitStruct.PLL2.PLL2M = 32;
  PeriphClkInitStruct.PLL2.PLL2N = 144;
  PeriphClkInitStruct.PLL2.PLL2P = 4;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_1;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_16B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T3_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.Oversampling.Ratio = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_DUALMODE_REGSIMULT;
  multimode.DualModeData = ADC_DUALMODEDATAFORMAT_32_10_BITS;
  multimode.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_1CYCLE;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV2;
  hadc2.Init.Resolution = ADC_RESOLUTION_16B;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc2.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc2.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc2.Init.OversamplingMode = DISABLE;
  hadc2.Init.Oversampling.Ratio = 1;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 74;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief UART7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART7_Init(void)
{

  /* USER CODE BEGIN UART7_Init 0 */

  /* USER CODE END UART7_Init 0 */

  /* USER CODE BEGIN UART7_Init 1 */

  /* USER CODE END UART7_Init 1 */
  huart7.Instance = UART7;
  huart7.Init.BaudRate = 115200;
  huart7.Init.WordLength = UART_WORDLENGTH_8B;
  huart7.Init.StopBits = UART_STOPBITS_1;
  huart7.Init.Parity = UART_PARITY_NONE;
  huart7.Init.Mode = UART_MODE_TX;
  huart7.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart7.Init.OverSampling = UART_OVERSAMPLING_16;
  huart7.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart7.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart7.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart7) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart7, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart7, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart7) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART7_Init 2 */

  /* USER CODE END UART7_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /*Configure GPIO pins : PERIOD_KEY_Pin START_KEY_Pin */
  GPIO_InitStruct.Pin = PERIOD_KEY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(PERIOD_KEY_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = START_KEY_Pin;
  HAL_GPIO_Init(START_KEY_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  App_RecordAdcDmaTiming(hadc);
  ec_stm32h7_dual_adc_dma_half_callback(&g_adc_stream, hadc);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  App_RecordAdcDmaTiming(hadc);
  ec_stm32h7_dual_adc_dma_full_callback(&g_adc_stream, hadc);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
  ec_stm32h7_dual_adc_dma_error_callback(&g_adc_stream, hadc);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  ec_vgus_uart_tx_complete_callback(&g_vgus, huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  ec_vgus_uart_error_callback(&g_vgus, huart);
}

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
