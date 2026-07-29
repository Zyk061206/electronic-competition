#include "ec_g_waveform_hmi.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define EC_G_WAVEFORM_MINIMUM_REDRAW_MS 500u

ec_g_waveform_hmi_t g_g_waveform_hmi;

static uint32_t positive_x10(float value)
{
    if (!isfinite(value) || value <= 0.0f) return 0u;
    if (value >= 429496704.0f) return UINT32_MAX;
    return (uint32_t)(value * 10.0f + 0.5f);
}

static void format_mv(char *destination,
                      size_t size,
                      const char *label,
                      float volts)
{
    const uint32_t millivolts_x10 =
        positive_x10(volts * 1000.0f);
    (void)snprintf(destination, size,
                   "%s=%lu.%lumV",
                   label,
                   (unsigned long)(millivolts_x10 / 10u),
                   (unsigned long)(millivolts_x10 % 10u));
}

static void format_component(
    char *destination,
    size_t size,
    uint8_t number,
    const ec_periodic_component_t *component)
{
    const uint32_t frequency_x10 =
        positive_x10(component->frequency_hz / 1000.0f);
    const uint32_t peak_mv_x10 =
        positive_x10(component->peak_v * 1000.0f);

    (void)snprintf(
        destination, size,
        "U%u=%lu.%lumV@%lu.%luk",
        (unsigned int)number,
        (unsigned long)(peak_mv_x10 / 10u),
        (unsigned long)(peak_mv_x10 % 10u),
        (unsigned long)(frequency_x10 / 10u),
        (unsigned long)(frequency_x10 % 10u));
}

static size_t find_rising_crossing(
    const uint16_t *samples,
    float mean,
    size_t maximum_start)
{
    size_t index;

    for (index = 1u; index <= maximum_start; ++index) {
        if ((float)samples[index - 1u] < mean &&
            (float)samples[index] >= mean) {
            return index;
        }
    }
    return 0u;
}

static bool prepare_snapshot(ec_g_waveform_hmi_t *view)
{
    const ec_periodic_signal_result_t *result =
        &view->measurement->result;
    const uint16_t *samples =
        view->measurement->analyzer.samples;
    float samples_per_period;
    float span;
    float half_vpp;
    size_t maximum_start;
    size_t start;
    uint16_t x;

    memset(view->text, 0, sizeof(view->text));
    if (!result->valid || result->fundamental_hz <= 0.0f ||
        result->sample_rate_hz <= 0.0f ||
        result->vpp_raw <= 0.0f) {
        (void)snprintf(view->text[0],
                       EC_G_WAVEFORM_TEXT_LENGTH,
                       "NO SIGNAL");
        (void)snprintf(view->text[6],
                       EC_G_WAVEFORM_TEXT_LENGTH,
                       "VIEW=%uT",
                       (unsigned int)view->period_count);
        view->invalid_result_count++;
        for (x = 0u; x < EC_G_WAVEFORM_SCREEN_WIDTH; ++x) {
            view->y[x] = EC_G_WAVEFORM_SCREEN_HEIGHT / 2u;
        }
        return false;
    }

    samples_per_period =
        result->sample_rate_hz / result->fundamental_hz;
    span = samples_per_period * (float)view->period_count;
    if (span < 2.0f) span = 2.0f;
    if (span >
        (float)(EC_PERIODIC_ANALYZER_FFT_SIZE - 1u)) {
        span =
            (float)(EC_PERIODIC_ANALYZER_FFT_SIZE - 1u);
    }
    maximum_start =
        EC_PERIODIC_ANALYZER_FFT_SIZE -
        (size_t)ceilf(span) - 1u;
    start = find_rising_crossing(
        samples, result->mean_raw, maximum_start);
    half_vpp = 0.5f * result->vpp_raw;

    for (x = 0u; x < EC_G_WAVEFORM_SCREEN_WIDTH; ++x) {
        const float source_position =
            (float)start +
            span * (float)x /
                (float)(EC_G_WAVEFORM_SCREEN_WIDTH - 1u);
        size_t left = (size_t)source_position;
        float fraction = source_position - (float)left;
        float sample;
        float normalized;
        float screen_y;

        if (left >= EC_PERIODIC_ANALYZER_FFT_SIZE - 1u) {
            left = EC_PERIODIC_ANALYZER_FFT_SIZE - 2u;
            fraction = 1.0f;
        }
        sample =
            (float)samples[left] * (1.0f - fraction) +
            (float)samples[left + 1u] * fraction;
        normalized =
            (sample - result->mean_raw) / half_vpp;
        if (normalized > 1.0f) normalized = 1.0f;
        if (normalized < -1.0f) normalized = -1.0f;
        screen_y =
            100.0f - normalized * 88.0f;
        if (screen_y < 0.0f) screen_y = 0.0f;
        if (screen_y >
            (float)(EC_G_WAVEFORM_SCREEN_HEIGHT - 1u)) {
            screen_y =
                (float)(EC_G_WAVEFORM_SCREEN_HEIGHT - 1u);
        }
        view->y[x] = (uint16_t)(screen_y + 0.5f);
    }

    format_mv(view->text[0], EC_G_WAVEFORM_TEXT_LENGTH,
              "Upp", result->vpp_v);
    format_mv(view->text[1], EC_G_WAVEFORM_TEXT_LENGTH,
              "Urms", result->true_rms_v);
    (void)snprintf(
        view->text[2], EC_G_WAVEFORM_TEXT_LENGTH,
        "F1=%luHz",
        (unsigned long)(result->fundamental_hz + 0.5f));
    for (x = 0u; x < EC_PERIODIC_ANALYZER_MAX_COMPONENTS; ++x) {
        if (x < result->component_count) {
            format_component(
                view->text[3u + x],
                EC_G_WAVEFORM_TEXT_LENGTH,
                (uint8_t)(x + 1u),
                &result->components[x]);
        } else {
            (void)snprintf(
                view->text[3u + x],
                EC_G_WAVEFORM_TEXT_LENGTH,
                "U%u=--",
                (unsigned int)(x + 1u));
        }
    }
    (void)snprintf(
        view->text[6], EC_G_WAVEFORM_TEXT_LENGTH,
        "VIEW=%uT",
        (unsigned int)view->period_count);
    (void)snprintf(
        view->text[7], EC_G_WAVEFORM_TEXT_LENGTH,
        "Fs=%lu.%lukS",
        (unsigned long)(
            positive_x10(result->sample_rate_hz / 1000.0f) /
            10u),
        (unsigned long)(
            positive_x10(result->sample_rate_hz / 1000.0f) %
            10u));
    (void)snprintf(
        view->text[8], EC_G_WAVEFORM_TEXT_LENGTH,
        "COMP=%u",
        (unsigned int)result->component_count);
    return true;
}

bool ec_g_waveform_hmi_init(
    ec_signal_hmi_t *display,
    ec_g_measurement_app_t *measurement)
{
    ec_g_waveform_hmi_t *view = &g_g_waveform_hmi;

    if (!display || !measurement) return false;
    memset(view, 0, sizeof(*view));
    view->display = display;
    view->measurement = measurement;
    view->period_count = 1u;
    view->previous_page =
        ec_signal_hmi_current_page(display);
    view->state = EC_G_WAVEFORM_IDLE;
    view->initialized = true;
    return true;
}

void ec_g_waveform_hmi_service(void)
{
    ec_g_waveform_hmi_t *view = &g_g_waveform_hmi;
    uint8_t page;
    uint8_t requested_periods;

    if (!view->initialized) return;
    page = ec_signal_hmi_current_page(view->display);

    if (ec_signal_hmi_take_waveform_period_request(
            view->display, &requested_periods)) {
        view->period_count = requested_periods;
        view->force_redraw = true;
        view->redraw_request_count++;
    }

    if (page != EC_SIGNAL_HMI_PAGE_G_WAVEFORM) {
        view->state = EC_G_WAVEFORM_IDLE;
        view->previous_page = page;
        return;
    }
    if (view->previous_page !=
        EC_SIGNAL_HMI_PAGE_G_WAVEFORM) {
        if (view->measurement->completed_analysis_count > 0u) {
            view->force_redraw = true;
        }
    }
    view->previous_page = page;

    if (view->state == EC_G_WAVEFORM_IDLE &&
        view->measurement->completed_analysis_count > 0u &&
        (view->force_redraw ||
         (view->last_analysis_count !=
              view->measurement->completed_analysis_count &&
          (uint32_t)(HAL_GetTick() - view->last_draw_tick) >=
              EC_G_WAVEFORM_MINIMUM_REDRAW_MS))) {
        view->last_analysis_count =
            view->measurement->completed_analysis_count;
        view->force_redraw = false;
        (void)prepare_snapshot(view);
        view->line_index = 1u;
        view->text_index = 0u;
        view->state = EC_G_WAVEFORM_CLEAR;
    }

    switch (view->state) {
    case EC_G_WAVEFORM_IDLE:
        break;

    case EC_G_WAVEFORM_CLEAR:
        if (ec_signal_hmi_clear_sweep_curve(view->display)) {
            view->state = EC_G_WAVEFORM_DRAW_LINES;
        } else {
            view->command_retry_count++;
        }
        break;

    case EC_G_WAVEFORM_DRAW_LINES:
        if (view->line_index >=
            EC_G_WAVEFORM_SCREEN_WIDTH) {
            view->state = EC_G_WAVEFORM_WRITE_TEXT;
            break;
        }
        if (ec_signal_hmi_draw_sweep_line(
                view->display,
                (uint16_t)(view->line_index - 1u),
                view->y[view->line_index - 1u],
                view->line_index,
                view->y[view->line_index],
                65535u)) {
            view->line_index++;
        } else {
            view->command_retry_count++;
        }
        break;

    case EC_G_WAVEFORM_WRITE_TEXT:
        if (view->text_index >=
            EC_G_WAVEFORM_TEXT_COUNT) {
            view->state = EC_G_WAVEFORM_IDLE;
            view->completed_draw_count++;
            view->last_analysis_count =
                view->measurement->completed_analysis_count;
            view->last_draw_tick = HAL_GetTick();
            break;
        }
        if (ec_signal_hmi_set_sweep_text(
                view->display,
                view->text_index,
                view->text[view->text_index])) {
            view->text_index++;
        } else {
            view->command_retry_count++;
        }
        break;

    default:
        view->state = EC_G_WAVEFORM_IDLE;
        break;
    }
}
