/*
  ccio.c - CCIO-8 expansion boards as grblHAL auxiliary digital inputs and outputs

  Part of grblHAL driver for Teknic ClearCore

  Copyright (c) 2026 Adam G. Sweeney

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

// Up to 8 CCIO-8 boards on COM-1, found at boot. Each pin is an input or an output, chosen by
// $450-$457 (one bitfield per board, set bit = output) and applied at the next boot: grblHAL fixes
// its auxiliary ports before it loads the settings, so they are read from flash here directly.
// The library refreshes the boards from the sample interrupt; there are no input interrupts, inputs
// are read as levels (M66). A broken link reads every input as 0 (open).

#include "driver.h"

#if CCIO_ENABLE

#include <math.h>
#include <string.h>

#include "grbl/crc.h"
#include "grbl/nvs_buffer.h"
#include "grbl/protocol.h"
#include "grbl/task.h"

#include "clearcore_shim.h"
#include "ccio.h"

#define CCIO_BOARDS_MAX 8
#define CCIO_PINS (CCIO_BOARDS_MAX * 8)

typedef struct {
    uint8_t outputs[CCIO_BOARDS_MAX]; // Per board, set bit: pin is an output.
} ccio_settings_t;

static ccio_settings_t ccio_settings;
static nvs_address_t nvs_address = 0;
static uint8_t boards = 0;
static uint8_t in_pin[CCIO_PINS], out_pin[CCIO_PINS]; // Port number to CCIO pin (board * 8 + pin).
static bool in_inverted[CCIO_PINS], out_inverted[CCIO_PINS];
static const char *in_descr[CCIO_PINS], *out_descr[CCIO_PINS];
static uint64_t out_state = 0;
static io_ports_data_t digital;

/* Ports */

static void digital_out (uint8_t port, bool on)
{
    if(port < digital.out.n_ports) {
        if(on)
            out_state |= 1ULL << port;
        else
            out_state &= ~(1ULL << port);
        cc_ccio_output(out_pin[port], on ^ out_inverted[port]);
    }
}

static bool input_level (uint8_t port)
{
    return !!(cc_ccio_inputs() & (1ULL << in_pin[port])) ^ in_inverted[port];
}

// No input interrupts: waits poll the level every 50 ms, as grblHAL drivers do for M66.
static int32_t wait_on_input (uint8_t port, wait_mode_t wait_mode, float timeout)
{
    if(port >= digital.in.n_ports)
        return -1;

    if(wait_mode == WaitMode_Immediate)
        return input_level(port);

    int32_t value = -1;
    uint_fast16_t delay = (uint_fast16_t)ceilf((1000.0f / 50.0f) * timeout) + 1;
    bool prev = input_level(port);

    do {
        bool level = input_level(port);
        if((wait_mode == WaitMode_High && level) || (wait_mode == WaitMode_Low && !level) ||
            (wait_mode == WaitMode_Rise && level && !prev) || (wait_mode == WaitMode_Fall && !level && prev)) {
            value = level;
            break;
        }
        prev = level;
        if(delay) {
            protocol_execute_realtime();
            hal.delay_ms(50, NULL);
        } else
            break;
    } while(--delay && !sys.abort);

    return value;
}

static bool register_interrupt_handler (uint8_t port, uint8_t user_port, pin_irq_mode_t irq_mode, ioport_interrupt_callback_ptr interrupt_callback)
{
    return false;
}

static bool digital_in_cfg (xbar_t *input, gpio_in_config_t *config, bool persistent)
{
    if(input->id < digital.in.n_ports) {
        in_inverted[input->id] = config->inverted;
        if(persistent)
            ioport_save_input_settings(input, config);
    }

    return input->id < digital.in.n_ports;
}

static float digital_in_state (xbar_t *input)
{
    return input->id < digital.in.n_ports ? (float)input_level(input->id) : -1.0f;
}

static bool digital_out_cfg (xbar_t *output, gpio_out_config_t *config, bool persistent)
{
    if(output->id < digital.out.n_ports) {
        out_inverted[output->id] = config->inverted;
        cc_ccio_output(out_pin[output->id], !!(out_state & (1ULL << output->id)) ^ config->inverted);
        if(persistent)
            ioport_save_output_settings(output, config);
    }

    return output->id < digital.out.n_ports;
}

static float digital_out_state (xbar_t *output)
{
    return output->id < digital.out.n_ports ? (float)!!(out_state & (1ULL << output->id)) : -1.0f;
}

static bool set_function (xbar_t *port, pin_function_t function)
{
    return true;
}

static xbar_t *get_pin_info (io_port_direction_t dir, uint8_t port)
{
    static xbar_t pin;

    memset(&pin, 0, sizeof(pin));
    pin.id = port;
    pin.group = PinGroup_AuxInput;
    pin.set_function = set_function;
    pin.cap.external = On;

    if(dir == Port_Input && port < digital.in.n_ports) {
        pin.function = (pin_function_t)(Input_Aux0 + port);
        pin.pin = in_pin[port];
        pin.description = in_descr[port] ? in_descr[port] : "CCIO-8";
        pin.mode.input = pin.cap.input = On;
        pin.cap.invert = On;
        pin.mode.inverted = in_inverted[port];
        pin.config = (xbar_config_ptr)digital_in_cfg;
        pin.get_value = digital_in_state;
        return &pin;
    }

    if(dir == Port_Output && port < digital.out.n_ports) {
        pin.function = (pin_function_t)(Output_Aux0 + port);
        pin.group = PinGroup_AuxOutput;
        pin.pin = out_pin[port];
        pin.description = out_descr[port] ? out_descr[port] : "CCIO-8";
        pin.mode.output = pin.cap.output = On;
        pin.cap.invert = On;
        pin.mode.inverted = out_inverted[port];
        pin.config = (xbar_config_ptr)digital_out_cfg;
        pin.get_value = digital_out_state;
        return &pin;
    }

    return NULL;
}

static void set_pin_description (io_port_direction_t dir, uint8_t port, const char *s)
{
    if(dir == Port_Input && port < digital.in.n_ports)
        in_descr[port] = s;
    if(dir == Port_Output && port < digital.out.n_ports)
        out_descr[port] = s;
}

/* Link: clears the library's CCIO blink code, which it leaves set after the link is back and after a
   search at boot that found no board. */

static void link_poll (void *data)
{
    cc_ccio_link_poll();
    task_add_delayed(link_poll, NULL, 100);
}

/* Settings: $450-$457, output pins of boards 1-8 */

static const setting_group_detail_t ccio_groups[] = {
    { Group_Root, Group_AuxPorts, "Aux ports" }
};

#define CCIO_SETTING(n) { Setting_UserDefined_0 + n, Group_AuxPorts, "CCIO-8 board " #n " outputs", NULL, Format_Bitfield, "Pin 0,Pin 1,Pin 2,Pin 3,Pin 4,Pin 5,Pin 6,Pin 7", NULL, NULL, Setting_NonCore, &ccio_settings.outputs[n], NULL, NULL, { .reboot_required = On } }

static const setting_detail_t ccio_setting_details[] = {
    CCIO_SETTING(0), CCIO_SETTING(1), CCIO_SETTING(2), CCIO_SETTING(3),
    CCIO_SETTING(4), CCIO_SETTING(5), CCIO_SETTING(6), CCIO_SETTING(7)
};

static const setting_descr_t ccio_setting_descr[] = {
    { Setting_UserDefined_0, "CCIO-8 pins used as outputs (M62-M65), the others are inputs (M66). Takes effect after a reset." }
};

static void ccio_settings_save (void)
{
    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&ccio_settings, sizeof(ccio_settings_t), true);
}

static void ccio_settings_restore (void)
{
    memset(&ccio_settings, 0, sizeof(ccio_settings_t));
    ccio_settings_save();
}

static void ccio_settings_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&ccio_settings, nvs_address, sizeof(ccio_settings_t), true) != NVS_TransferResult_OK)
        ccio_settings_restore();
}

// The settings as stored in flash, before the core loads them. All inputs if they are not valid.
static void ccio_settings_read_early (void)
{
    uint8_t data[sizeof(ccio_settings_t) + NVS_CRC_BYTES];

    memset(&ccio_settings, 0, sizeof(ccio_settings_t));

    if(nvs_flash_read_raw(nvs_address, data, sizeof(data))) {
        uint16_t crc = data[sizeof(ccio_settings_t)] | (data[sizeof(ccio_settings_t) + 1] << 8);
        if(crc == calc_checksum(data, sizeof(ccio_settings_t)))
            memcpy(&ccio_settings, data, sizeof(ccio_settings_t));
    }
}

// Called from driver_init.
void ccio_init (void)
{
    static setting_details_t setting_details = {
        .groups = ccio_groups,
        .n_groups = sizeof(ccio_groups) / sizeof(setting_group_detail_t),
        .settings = ccio_setting_details,
        .n_settings = sizeof(ccio_setting_details) / sizeof(setting_detail_t),
        .descriptions = ccio_setting_descr,
        .n_descriptions = sizeof(ccio_setting_descr) / sizeof(setting_descr_t),
        .save = ccio_settings_save,
        .load = ccio_settings_load,
        .restore = ccio_settings_restore
    };

    if((nvs_address = nvs_alloc(sizeof(ccio_settings_t))) == 0)
        return;

    settings_register(&setting_details);
    ccio_settings_read_early();

    // A search that finds no board leaves blink code 3-4 latched. The poll clears it (the closed port
    // reads as no broken link), as the Electronic CAM firmware does.
    task_add_delayed(link_poll, NULL, 100);

    if((boards = cc_ccio_start()) == 0)
        return;

    uint_fast8_t n_in = 0, n_out = 0;

    for(uint_fast8_t pin = 0; pin < boards * 8; pin++) {
        bool output = !!(ccio_settings.outputs[pin / 8] & (1 << (pin % 8)));
        cc_ccio_pin_mode(pin, output);
        if(output)
            out_pin[n_out++] = pin;
        else
            in_pin[n_in++] = pin;
    }

    digital.in.n_ports = n_in;
    digital.out.n_ports = n_out;

    io_digital_t ports = {
        .ports = &digital,
        .digital_out = digital_out,
        .get_pin_info = get_pin_info,
        .wait_on_input = wait_on_input,
        .set_pin_description = set_pin_description,
        .register_interrupt_handler = register_interrupt_handler
    };

    ioports_add_digital(&ports);
}

// $PINS: the CCIO-8 pins in use, as "CCIO<board>-<pin>".
void ccio_enumerate_pins (pin_info_ptr pin_info, void *data, uint32_t *id)
{
    static const char *port[CCIO_BOARDS_MAX] = { "CCIO1-", "CCIO2-", "CCIO3-", "CCIO4-", "CCIO5-", "CCIO6-", "CCIO7-", "CCIO8-" };
    static xbar_t pin;
    uint_fast8_t i;

    for(i = 0; i < digital.in.n_ports; i++) {
        memset(&pin, 0, sizeof(pin));
        pin.id = (*id)++;
        pin.function = (pin_function_t)(Input_Aux0 + i);
        pin.group = PinGroup_AuxInput;
        pin.port = (void *)port[in_pin[i] / 8];
        pin.pin = in_pin[i] % 8;
        pin.description = in_descr[i];
        pin.mode.input = On;
        pin_info(&pin, data);
    }

    for(i = 0; i < digital.out.n_ports; i++) {
        memset(&pin, 0, sizeof(pin));
        pin.id = (*id)++;
        pin.function = (pin_function_t)(Output_Aux0 + i);
        pin.group = PinGroup_AuxOutput;
        pin.port = (void *)port[out_pin[i] / 8];
        pin.pin = out_pin[i] % 8;
        pin.description = out_descr[i];
        pin.mode.output = On;
        pin_info(&pin, data);
    }
}

uint8_t ccio_boards (void)
{
    return boards;
}

#endif // CCIO_ENABLE
