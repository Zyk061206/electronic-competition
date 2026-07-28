#include "ec_board_ad9850.h"

#include "main.h"

#define EC_BOARD_AD9850_REFERENCE_HZ 125000000u
#define EC_BOARD_AD9850_STARTUP_DELAY_MS 10u
#define EC_BOARD_AD9850_WRITE_GAP_MS 2u
#define EC_BOARD_AD9850_STARTUP_WRITES 3u

ec_board_ad9850_t g_board_ad9850;

bool ec_board_ad9850_init(void)
{
    g_board_ad9850.pins.reset_port = DDS_RST_GPIO_Port;
    g_board_ad9850.pins.reset_pin = DDS_RST_Pin;
    g_board_ad9850.pins.clock_port = DDS_CLK_GPIO_Port;
    g_board_ad9850.pins.clock_pin = DDS_CLK_Pin;
    g_board_ad9850.pins.update_port = DDS_FQ_UD_GPIO_Port;
    g_board_ad9850.pins.update_pin = DDS_FQ_UD_Pin;
    g_board_ad9850.pins.data_port = DDS_D7_GPIO_Port;
    g_board_ad9850.pins.data_pin = DDS_D7_Pin;

    ec_stm32h7_ad9850_bind(&g_board_ad9850.device,
                           &g_board_ad9850.pins,
                           EC_BOARD_AD9850_REFERENCE_HZ);
    g_board_ad9850.init_ok =
        ec_ad9850_init(&g_board_ad9850.device) ? 1u : 0u;
    g_board_ad9850.write_ok = 0u;
    g_board_ad9850.write_count = 0u;
    g_board_ad9850.frequency_word = 0u;
    g_board_ad9850.frequency_hz = 0.0;
    g_board_ad9850.phase_5bit = 0u;
    return g_board_ad9850.init_ok != 0u;
}

bool ec_board_ad9850_start(double frequency_hz, uint8_t phase_5bit)
{
    uint32_t attempt;

    if (!ec_board_ad9850_init()) {
        return false;
    }

    /*
     * Keep the startup sequence used by the verified 19D firmware:
     * allow the module clock to settle after serial-mode reset, then repeat
     * the complete frame to tolerate one corrupted jumper-wire edge.
     */
    HAL_Delay(EC_BOARD_AD9850_STARTUP_DELAY_MS);
    for (attempt = 0u; attempt < EC_BOARD_AD9850_STARTUP_WRITES; ++attempt) {
        if (!ec_board_ad9850_set(frequency_hz, phase_5bit)) {
            return false;
        }
        if ((attempt + 1u) < EC_BOARD_AD9850_STARTUP_WRITES) {
            HAL_Delay(EC_BOARD_AD9850_WRITE_GAP_MS);
        }
    }
    return true;
}

bool ec_board_ad9850_set(double frequency_hz, uint8_t phase_5bit)
{
    bool ok = ec_ad9850_set_frequency(&g_board_ad9850.device,
                                      frequency_hz,
                                      phase_5bit);

    g_board_ad9850.write_ok = ok ? 1u : 0u;
    if (ok) {
        g_board_ad9850.write_count++;
        g_board_ad9850.frequency_hz = frequency_hz;
        g_board_ad9850.phase_5bit = phase_5bit & 0x1fu;
        g_board_ad9850.frequency_word =
            ec_ad9850_frequency_word(&g_board_ad9850.device,
                                     frequency_hz);
    }
    return ok;
}

bool ec_board_ad9850_stop(void)
{
    bool ok = ec_ad9850_power_down(&g_board_ad9850.device);

    g_board_ad9850.write_ok = ok ? 1u : 0u;
    if (ok) {
        g_board_ad9850.frequency_hz = 0.0;
        g_board_ad9850.frequency_word = 0u;
    }
    return ok;
}
