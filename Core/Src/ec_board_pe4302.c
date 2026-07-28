#include "ec_board_pe4302.h"

#include "main.h"

ec_board_pe4302_t g_board_pe4302;

bool ec_board_pe4302_init(float initial_attenuation_db)
{
    g_board_pe4302.pins.latch_port = PE4302_LE_GPIO_Port;
    g_board_pe4302.pins.latch_pin = PE4302_LE_Pin;
    g_board_pe4302.pins.clock_port = PE4302_CLK_GPIO_Port;
    g_board_pe4302.pins.clock_pin = PE4302_CLK_Pin;
    g_board_pe4302.pins.data_port = PE4302_DATA_GPIO_Port;
    g_board_pe4302.pins.data_pin = PE4302_DATA_Pin;

    ec_stm32h7_pe4302_bind(&g_board_pe4302.device,
                           &g_board_pe4302.pins);
    g_board_pe4302.init_ok =
        ec_pe4302_init(&g_board_pe4302.device) ? 1u : 0u;
    g_board_pe4302.write_ok = 0u;
    g_board_pe4302.write_count = 0u;
    g_board_pe4302.attenuation_code = 0u;
    g_board_pe4302.attenuation_db = 0.0f;
    if (g_board_pe4302.init_ok == 0u) return false;
    return ec_board_pe4302_set(initial_attenuation_db);
}

bool ec_board_pe4302_set_code(uint8_t code)
{
    bool ok = ec_pe4302_set_code(&g_board_pe4302.device, code);

    g_board_pe4302.write_ok = ok ? 1u : 0u;
    if (ok) {
        g_board_pe4302.write_count++;
        g_board_pe4302.attenuation_code = code;
        g_board_pe4302.attenuation_db =
            ec_pe4302_code_to_attenuation_db(code);
    }
    return ok;
}

bool ec_board_pe4302_set(float attenuation_db)
{
    return ec_board_pe4302_set_code(
        ec_pe4302_attenuation_to_code(attenuation_db));
}
