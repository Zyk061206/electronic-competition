#include "ec_signal_hmi.h"

#include <math.h>

#define EC_SIGNAL_HMI_PAGE1_COMMAND_COUNT  4u
#define EC_SIGNAL_HMI_PAGE0_REBUILD_MS     120u
#define EC_SIGNAL_HMI_TARGET_LOAD_MS       250u
#define EC_SIGNAL_HMI_TEXT_CLEAR_MS         15u
#define EC_SIGNAL_HMI_TEXT_REFRESH_MS       10u
#define EC_SIGNAL_HMI_REBUILD_FINISH_MS     50u

#define EC_SIGNAL_HMI_TRANSITION_IDLE       0u
#define EC_SIGNAL_HMI_TRANSITION_SEND_MENU  1u
#define EC_SIGNAL_HMI_TRANSITION_MENU_TX    2u
#define EC_SIGNAL_HMI_TRANSITION_WAIT_MENU  3u
#define EC_SIGNAL_HMI_TRANSITION_SEND_PAGE  4u
#define EC_SIGNAL_HMI_TRANSITION_PAGE_TX    5u
#define EC_SIGNAL_HMI_TRANSITION_WAIT_PAGE  6u
#define EC_SIGNAL_HMI_TRANSITION_CLEAR_TEXT 7u
#define EC_SIGNAL_HMI_TRANSITION_CLEAR_TX   8u
#define EC_SIGNAL_HMI_TRANSITION_WAIT_CLEAR 9u
#define EC_SIGNAL_HMI_TRANSITION_REF_TEXT  10u
#define EC_SIGNAL_HMI_TRANSITION_REF_TX    11u
#define EC_SIGNAL_HMI_TRANSITION_WAIT_REF  12u
#define EC_SIGNAL_HMI_TRANSITION_FINISH    13u

static int32_t round_signed(float value)
{
    return (int32_t)(value >= 0.0f ?
                     value + 0.5f :
                     value - 0.5f);
}

static uint32_t absolute_i32(int32_t value)
{
    if (value >= 0) return (uint32_t)value;
    return (uint32_t)(-(int64_t)value);
}

static bool tick_reached(uint32_t now, uint32_t target)
{
    return (int32_t)(now - target) >= 0;
}

static void enter_page(ec_signal_hmi_t *display,
                       uint8_t page,
                       uint32_t now)
{
    display->current_page = page;
    display->page_ready_tick = now;
    display->last_refresh_tick = now;
    display->page1_force_refresh =
        page == EC_SIGNAL_HMI_PAGE_MEASUREMENT;
    display->page2_clear_pending =
        page == EC_SIGNAL_HMI_PAGE_SWEEP;
}

static void start_page_rebuild(ec_signal_hmi_t *display,
                               uint8_t target_page)
{
    /*
     * Preserve the verified HMI recovery sequence:
     * page0 -> wait 120 ms -> target page -> wait 250 ms -> write data.
     * It is implemented as a state machine so ADC processing never blocks.
     */
    display->current_page = EC_SIGNAL_HMI_PAGE_MENU;
    display->page1_force_refresh = false;
    display->page2_clear_pending = false;
    ec_hmi_reset_parser(&display->hmi);
    ec_hmi_discard_pending_tx(&display->hmi);
    display->transition_target_page = target_page;
    display->transition_phase =
        EC_SIGNAL_HMI_TRANSITION_SEND_MENU;
}

static bool service_page_rebuild(ec_signal_hmi_t *display,
                                 uint32_t now)
{
    switch (display->transition_phase) {
    case EC_SIGNAL_HMI_TRANSITION_IDLE:
        return false;

    case EC_SIGNAL_HMI_TRANSITION_SEND_MENU:
        if (ec_hmi_switch_page(
                &display->hmi, EC_SIGNAL_HMI_PAGE_MENU)) {
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_MENU_TX;
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_MENU_TX:
        if (ec_hmi_tx_idle(&display->hmi)) {
            display->transition_tick = now;
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_WAIT_MENU;
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_WAIT_MENU:
        if ((uint32_t)(now - display->transition_tick) >=
            EC_SIGNAL_HMI_PAGE0_REBUILD_MS) {
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_SEND_PAGE;
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_SEND_PAGE:
        if (ec_hmi_switch_page(
                &display->hmi,
                display->transition_target_page)) {
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_PAGE_TX;
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_PAGE_TX:
        if (ec_hmi_tx_idle(&display->hmi)) {
            display->transition_tick = now;
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_WAIT_PAGE;
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_WAIT_PAGE:
        if ((uint32_t)(now - display->transition_tick) >=
            EC_SIGNAL_HMI_TARGET_LOAD_MS) {
            const uint8_t target =
                display->transition_target_page;
            if (target == EC_SIGNAL_HMI_PAGE_MEASUREMENT) {
                /*
                 * Match lcd_demo/HMI_BeginBaseMeasure(): page1 objects can
                 * retain stale runtime text unless every text component is
                 * cleared and explicitly refreshed after page reconstruction.
                 */
                display->rebuild_text_index = 0u;
                display->transition_phase =
                    EC_SIGNAL_HMI_TRANSITION_CLEAR_TEXT;
            } else {
                display->transition_phase =
                    EC_SIGNAL_HMI_TRANSITION_IDLE;
                enter_page(display, target, now);
            }
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_CLEAR_TEXT:
        if (ec_hmi_send_command(
                &display->hmi,
                "t%u.txt=\"\"",
                (unsigned int)display->rebuild_text_index)) {
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_CLEAR_TX;
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_CLEAR_TX:
        if (ec_hmi_tx_idle(&display->hmi)) {
            display->transition_tick = now;
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_WAIT_CLEAR;
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_WAIT_CLEAR:
        if ((uint32_t)(now - display->transition_tick) >=
            EC_SIGNAL_HMI_TEXT_CLEAR_MS) {
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_REF_TEXT;
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_REF_TEXT:
        if (ec_hmi_send_command(
                &display->hmi,
                "ref t%u",
                (unsigned int)display->rebuild_text_index)) {
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_REF_TX;
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_REF_TX:
        if (ec_hmi_tx_idle(&display->hmi)) {
            display->transition_tick = now;
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_WAIT_REF;
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_WAIT_REF:
        if ((uint32_t)(now - display->transition_tick) >=
            EC_SIGNAL_HMI_TEXT_REFRESH_MS) {
            display->rebuild_text_index++;
            if (display->rebuild_text_index <
                EC_SIGNAL_HMI_PAGE1_COMMAND_COUNT) {
                display->transition_phase =
                    EC_SIGNAL_HMI_TRANSITION_CLEAR_TEXT;
            } else {
                display->transition_tick = now;
                display->transition_phase =
                    EC_SIGNAL_HMI_TRANSITION_FINISH;
            }
        }
        return true;

    case EC_SIGNAL_HMI_TRANSITION_FINISH:
        if ((uint32_t)(now - display->transition_tick) >=
            EC_SIGNAL_HMI_REBUILD_FINISH_MS) {
            display->transition_phase =
                EC_SIGNAL_HMI_TRANSITION_IDLE;
            enter_page(
                display, EC_SIGNAL_HMI_PAGE_MEASUREMENT, now);
        }
        return true;

    default:
        display->transition_phase =
            EC_SIGNAL_HMI_TRANSITION_IDLE;
        enter_page(
            display, EC_SIGNAL_HMI_PAGE_MENU, now);
        return false;
    }
}

bool ec_signal_hmi_init(ec_signal_hmi_t *display,
                        UART_HandleTypeDef *uart,
                        uint32_t refresh_period_ms)
{
    if (!display || !uart || refresh_period_ms == 0u) {
        return false;
    }
    if (!ec_hmi_init(&display->hmi, uart)) return false;

    display->refresh_period_ms = refresh_period_ms;
    display->frequency_hz = 0.0f;
    display->gain_db = 0.0f;
    display->phase_deg = 0.0f;
    display->reference_rms_v = 0.0f;
    display->test_rms_v = 0.0f;
    display->measurement_valid = false;
    display->transition_phase =
        EC_SIGNAL_HMI_TRANSITION_IDLE;
    display->waveform_period_request = 0u;
    display->initialized = true;

    enter_page(display, EC_SIGNAL_HMI_PAGE_MENU, HAL_GetTick());
    return ec_hmi_switch_page(
        &display->hmi, EC_SIGNAL_HMI_PAGE_MENU);
}

void ec_signal_hmi_publish(ec_signal_hmi_t *display,
                           float frequency_hz,
                           float gain_db,
                           float phase_deg,
                           float reference_rms_v,
                           float test_rms_v,
                           bool valid)
{
    if (!display) return;

    display->frequency_hz = frequency_hz;
    display->gain_db = gain_db;
    display->phase_deg = phase_deg;
    display->reference_rms_v = reference_rms_v;
    display->test_rms_v = test_rms_v;
    display->measurement_valid = valid;
}

static void queue_valid_measurement(ec_signal_hmi_t *display)
{
    const uint32_t frequency_x100 =
        (uint32_t)(display->frequency_hz * 100.0f + 0.5f);
    const int32_t gain_millidb =
        round_signed(display->gain_db * 1000.0f);
    const int32_t phase_x100 =
        round_signed(display->phase_deg * 100.0f);
    const uint32_t gain_abs = absolute_i32(gain_millidb);
    const uint32_t phase_abs = absolute_i32(phase_x100);
    const uint32_t reference_mv =
        (uint32_t)(display->reference_rms_v * 1000.0f + 0.5f);
    const uint32_t test_mv =
        (uint32_t)(display->test_rms_v * 1000.0f + 0.5f);

    (void)ec_hmi_send_command(
        &display->hmi,
        "t0.txt=\"F=%lu.%02luHz\"",
        (unsigned long)(frequency_x100 / 100u),
        (unsigned long)(frequency_x100 % 100u));
    (void)ec_hmi_send_command(
        &display->hmi,
        "t1.txt=\"G=%c%lu.%03ludB\"",
        gain_millidb < 0 ? '-' : '+',
        (unsigned long)(gain_abs / 1000u),
        (unsigned long)(gain_abs % 1000u));
    (void)ec_hmi_send_command(
        &display->hmi,
        "t2.txt=\"P=%c%lu.%02ludeg\"",
        phase_x100 < 0 ? '-' : '+',
        (unsigned long)(phase_abs / 100u),
        (unsigned long)(phase_abs % 100u));
    (void)ec_hmi_send_command(
        &display->hmi,
        "t3.txt=\"A=%lu/%lumV\"",
        (unsigned long)reference_mv,
        (unsigned long)test_mv);
}

static void queue_invalid_measurement(ec_signal_hmi_t *display)
{
    (void)ec_hmi_send_command(
        &display->hmi, "t0.txt=\"F=--\"");
    (void)ec_hmi_send_command(
        &display->hmi, "t1.txt=\"G=--\"");
    (void)ec_hmi_send_command(
        &display->hmi, "t2.txt=\"P=--\"");
    (void)ec_hmi_send_command(
        &display->hmi, "t3.txt=\"NO SIGNAL\"");
}

static bool valid_measurement(const ec_signal_hmi_t *display)
{
    return display->measurement_valid &&
           isfinite(display->frequency_hz) &&
           isfinite(display->gain_db) &&
           isfinite(display->phase_deg) &&
           isfinite(display->reference_rms_v) &&
           isfinite(display->test_rms_v) &&
           display->frequency_hz >= 0.0f &&
           display->reference_rms_v >= 0.0f &&
           display->test_rms_v >= 0.0f;
}

static void handle_page_commands(ec_signal_hmi_t *display,
                                 uint32_t now)
{
    bool page1_requested =
        ec_hmi_take_b0_request(&display->hmi);

    /*
     * Keep compatibility with the verified lcd_demo: some revisions of
     * the page-0 b0 event send ASCII "start" instead of "b0".
     */
    if (ec_hmi_take_start_request(&display->hmi)) {
        page1_requested = true;
    }

    if (page1_requested) {
        start_page_rebuild(
            display, EC_SIGNAL_HMI_PAGE_MEASUREMENT);
    }

    if (ec_hmi_take_b1_request(&display->hmi)) {
        if (display->current_page ==
                EC_SIGNAL_HMI_PAGE_G_WAVEFORM &&
            display->transition_phase ==
                EC_SIGNAL_HMI_TRANSITION_IDLE) {
            display->waveform_period_request = 1u;
        } else if (display->current_page ==
                       EC_SIGNAL_HMI_PAGE_MENU) {
            start_page_rebuild(
                display, EC_SIGNAL_HMI_PAGE_G_WAVEFORM);
        }
    }

    if (ec_hmi_take_b2_request(&display->hmi) &&
        display->current_page ==
            EC_SIGNAL_HMI_PAGE_G_WAVEFORM &&
        display->transition_phase ==
            EC_SIGNAL_HMI_TRANSITION_IDLE) {
        display->waveform_period_request = 3u;
    }

    if (ec_hmi_take_back_request(&display->hmi)) {
        display->transition_phase =
            EC_SIGNAL_HMI_TRANSITION_IDLE;
        enter_page(display, EC_SIGNAL_HMI_PAGE_MENU, now);
        ec_hmi_discard_pending_tx(&display->hmi);
        /*
         * The HMI event already returns to page0; send page0 once more to
         * retain the verified recovery behavior if its local jump failed.
         */
        (void)ec_hmi_switch_page(
            &display->hmi, EC_SIGNAL_HMI_PAGE_MENU);
    }
}

void ec_signal_hmi_service(ec_signal_hmi_t *display)
{
    uint32_t now;

    if (!display || !display->initialized) return;

    ec_hmi_service(&display->hmi);
    now = HAL_GetTick();
    handle_page_commands(display, now);

    if (service_page_rebuild(display, now)) {
        return;
    }

    if (!tick_reached(now, display->page_ready_tick)) {
        return;
    }

    if (display->current_page == EC_SIGNAL_HMI_PAGE_SWEEP &&
        display->page2_clear_pending) {
        if (ec_signal_hmi_clear_sweep_curve(display)) {
            display->page2_clear_pending = false;
        }
        return;
    }

    if (display->current_page !=
        EC_SIGNAL_HMI_PAGE_MEASUREMENT) {
        return;
    }

    if (!display->page1_force_refresh &&
        (uint32_t)(now - display->last_refresh_tick) <
            display->refresh_period_ms) {
        return;
    }
    if (ec_hmi_queue_free(&display->hmi) <
        EC_SIGNAL_HMI_PAGE1_COMMAND_COUNT) {
        return;
    }

    display->last_refresh_tick = now;
    display->page1_force_refresh = false;
    if (valid_measurement(display)) {
        queue_valid_measurement(display);
    } else {
        queue_invalid_measurement(display);
    }
}

uint8_t ec_signal_hmi_current_page(
    const ec_signal_hmi_t *display)
{
    if (!display || !display->initialized) {
        return EC_SIGNAL_HMI_PAGE_MENU;
    }
    return display->current_page;
}

bool ec_signal_hmi_take_waveform_period_request(
    ec_signal_hmi_t *display,
    uint8_t *period_count)
{
    uint32_t primask;
    uint8_t requested;

    if (!display || !period_count) return false;
    primask = __get_PRIMASK();
    __disable_irq();
    requested = display->waveform_period_request;
    display->waveform_period_request = 0u;
    if (primask == 0u) __enable_irq();
    if (requested != 1u && requested != 3u) return false;
    *period_count = requested;
    return true;
}

bool ec_signal_hmi_set_sweep_text(ec_signal_hmi_t *display,
                                  uint8_t text_index,
                                  const char *text)
{
    if (!display || !display->initialized || !text ||
        text_index >= EC_SIGNAL_HMI_SWEEP_TEXT_COUNT ||
        display->current_page != EC_SIGNAL_HMI_PAGE_SWEEP ||
        !tick_reached(HAL_GetTick(), display->page_ready_tick)) {
        return false;
    }

    return ec_hmi_send_command(
        &display->hmi,
        "t%u.txt=\"%s\"",
        (unsigned int)text_index,
        text);
}

bool ec_signal_hmi_clear_sweep_curve(ec_signal_hmi_t *display)
{
    if (!display || !display->initialized ||
        display->current_page != EC_SIGNAL_HMI_PAGE_SWEEP ||
        !tick_reached(HAL_GetTick(), display->page_ready_tick)) {
        return false;
    }

    return ec_hmi_send_command(
        &display->hmi,
        "cle %u,%u",
        EC_SIGNAL_HMI_WAVEFORM_ID,
        EC_SIGNAL_HMI_WAVEFORM_CHANNEL);
}

bool ec_signal_hmi_add_sweep_point(ec_signal_hmi_t *display,
                                   uint8_t value)
{
    if (!display || !display->initialized ||
        display->current_page != EC_SIGNAL_HMI_PAGE_SWEEP ||
        display->page2_clear_pending ||
        !tick_reached(HAL_GetTick(), display->page_ready_tick)) {
        return false;
    }

    return ec_hmi_send_command(
        &display->hmi,
        "add %u,%u,%u",
        EC_SIGNAL_HMI_WAVEFORM_ID,
        EC_SIGNAL_HMI_WAVEFORM_CHANNEL,
        (unsigned int)value);
}

bool ec_signal_hmi_draw_sweep_line(ec_signal_hmi_t *display,
                                   uint16_t x1,
                                   uint16_t y1,
                                   uint16_t x2,
                                   uint16_t y2,
                                   uint16_t color)
{
    if (!display || !display->initialized ||
        display->current_page != EC_SIGNAL_HMI_PAGE_SWEEP ||
        display->page2_clear_pending ||
        x1 >= 320u || x2 >= 320u ||
        y1 >= 200u || y2 >= 200u ||
        !tick_reached(HAL_GetTick(), display->page_ready_tick)) {
        return false;
    }

    return ec_hmi_send_command(
        &display->hmi,
        "line %u,%u,%u,%u,%u",
        (unsigned int)x1,
        (unsigned int)y1,
        (unsigned int)x2,
        (unsigned int)y2,
        (unsigned int)color);
}

void ec_signal_hmi_uart_tx_complete_callback(
    ec_signal_hmi_t *display,
    UART_HandleTypeDef *uart)
{
    if (display) {
        ec_hmi_uart_tx_complete_callback(&display->hmi, uart);
    }
}

void ec_signal_hmi_uart_rx_complete_callback(
    ec_signal_hmi_t *display,
    UART_HandleTypeDef *uart)
{
    if (display) {
        ec_hmi_uart_rx_complete_callback(&display->hmi, uart);
    }
}

void ec_signal_hmi_uart_error_callback(
    ec_signal_hmi_t *display,
    UART_HandleTypeDef *uart)
{
    if (display) {
        ec_hmi_uart_error_callback(&display->hmi, uart);
    }
}
