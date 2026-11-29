/*
  clearcore_shim.cpp - C interface to the C++ ClearCore library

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

#include "ClearCore.h"
#include "UsbManager.h"
#include "clearcore_shim.h"

namespace ClearCore {
extern UsbManager &UsbMgr;
}

using namespace ClearCore;

// Exceptions are off: replaces the libstdc++ handler and its 33 KB name demangler.
namespace __gnu_cxx {
void __verbose_terminate_handler (void)
{
    __disable_irq();
    while(true);
}
}

extern "C" {

bool cdcdf_acm_is_enabled (void);

void cc_sample_callback_set (void (*callback)(void))
{
    SysMgr.SampleCallbackSet(callback);
}

#define ESTOP_CONNECTOR ConnectorA9

static MotorDriver *const motors[] = { &ConnectorM0, &ConnectorM1, &ConnectorM2, &ConnectorM3 };

void cc_motors_init (uint32_t n)
{
    MotorMgr.MotorModeSet(MotorManager::MOTOR_M0M1, Connector::CPM_MODE_STEP_AND_DIR);
    if(n > 2)
        MotorMgr.MotorModeSet(MotorManager::MOTOR_M2M3, Connector::CPM_MODE_STEP_AND_DIR);

    for(uint32_t i = 0; i < n; i++) {
        // Also follows a static (Servo On) HLFB signal when there is no PWM.
        motors[i]->HlfbMode(MotorDriver::HLFB_MODE_HAS_BIPOLAR_PWM);
        motors[i]->HlfbCarrier(MotorDriver::HLFB_CARRIER_482_HZ);
        motors[i]->ExternalStepMode(true);
    }
}

void cc_motor_enable (uint32_t motor, bool on)
{
    if(motors[motor]->EnableRequest() != on)
        motors[motor]->EnableRequest(on);
}

bool cc_motor_enabled (uint32_t motor)
{
    return motors[motor]->StatusReg().bit.Enabled;
}

bool cc_motor_hlfb (uint32_t motor)
{
    return motors[motor]->HlfbState() != MotorDriver::HLFB_DEASSERTED;
}

float cc_motor_hlfb_percent (uint32_t motor)
{
    // The library sets the duty to unknown when the carrier is lost (a static HLFB level).
    float p = motors[motor]->HlfbPercent();

    return p == (float)MotorDriver::HLFB_DUTY_UNKNOWN ? CC_HLFB_UNKNOWN : p;
}

void cc_motor_steps (uint32_t motor, int32_t steps)
{
    motors[motor]->SetExternalSteps(steps);
}

int32_t cc_motor_position (uint32_t motor)
{
    return motors[motor]->PositionRefCommanded();
}

int32_t cc_motor_carry (uint32_t motor)
{
    return motors[motor]->ExternalStepsCarry();
}

uint32_t cc_motor_reversal_waits (uint32_t motor)
{
    return motors[motor]->ReversalWaits();
}

void cc_estop_init (void)
{
    ESTOP_CONNECTOR.Mode(Connector::INPUT_DIGITAL);
}

bool cc_estop_closed (void)
{
    return ESTOP_CONNECTOR.State();
}

uint32_t cc_sample_isr_max_cycles (void)
{
    uint32_t min, max;

    TimingMgr.GetIsrLoading(min, max);

    return max;
}

void cc_enet_setup (void)
{
    EthernetMgr.Setup();
}

struct netif *cc_enet_netif (void)
{
    return EthernetMgr.MacInterface();
}

bool cc_enet_link_up (void)
{
    return EthernetMgr.PhyLinkActive();
}

void cc_enet_poll (void)
{
    EthernetMgr.Refresh();
}

static DigitalIn *const inputs[] = { &ConnectorDI6, &ConnectorDI7, &ConnectorDI8, &ConnectorA10, &ConnectorA11, &ConnectorA12, &ConnectorIO5 };
static DigitalInOut *const outputs[] = { NULL, &ConnectorIO1, &ConnectorIO2, &ConnectorIO3, &ConnectorIO4 };

void cc_io_init (void)
{
    for(uint32_t i = 0; i < sizeof(inputs) / sizeof(inputs[0]); i++)
        inputs[i]->Mode(Connector::INPUT_DIGITAL);
    for(uint32_t i = 1; i < sizeof(outputs) / sizeof(outputs[0]); i++) {
        outputs[i]->Mode(Connector::OUTPUT_DIGITAL);
        outputs[i]->State(false);
    }
    ConnectorIO0.Mode(Connector::OUTPUT_ANALOG);
}

uint32_t cc_inputs (void)
{
    uint32_t bits = 0;

    for(uint32_t i = 0; i < sizeof(inputs) / sizeof(inputs[0]); i++) {
        if(inputs[i]->State())
            bits |= 1U << i;
    }

    return bits;
}

void cc_output (uint32_t io, bool on)
{
    if(io >= 1 && io < sizeof(outputs) / sizeof(outputs[0]))
        outputs[io]->State(on);
}

void cc_analog_out_ua (uint32_t microamps)
{
    ConnectorIO0.OutputCurrent((uint16_t)(microamps > 20000 ? 20000 : microamps));
}

// As in the Electronic CAM Workbench: with the port open and no board, the library runs a blocking
// discovery from the SysTick interrupt every second, so the port is closed again when nothing answers.
// The wait covers a board still powering up (the library retries after a second). A board added
// later needs a restart.
uint8_t cc_ccio_start (void)
{
    ConnectorCOM1.Mode(Connector::CCIO);
    ConnectorCOM1.PortOpen();
    if(CcioMgr.CcioCount() == 0)
        Delay_ms(1200);

    uint8_t boards = CcioMgr.CcioCount();

    if(boards == 0) {
        __disable_irq();
        ConnectorCOM1.SpiAsyncWaitComplete(); // The sample interrupt polls the link with DMA.
        CcioMgr.LinkClose();
        __enable_irq();
        ConnectorCOM1.PortClose();
    }

    return boards;
}

void cc_ccio_pin_mode (uint32_t pin, bool output)
{
    CcioMgr.PinByIndex((ClearCorePins)(CLEARCORE_PIN_CCIOA0 + pin))->Mode(output ? Connector::OUTPUT_DIGITAL : Connector::INPUT_DIGITAL);
}

void cc_ccio_output (uint32_t pin, bool on)
{
    CcioMgr.PinState((ClearCorePins)(CLEARCORE_PIN_CCIOA0 + pin), on);
}

bool cc_ccio_link_ok (void)
{
    return ConnectorCOM1.PortIsOpen() && !CcioMgr.LinkBroken();
}

// 64 bits written by the sample interrupt can tear: read until two reads agree. The link is checked
// after the read, so a break during it still reads as all open.
uint64_t cc_ccio_inputs (void)
{
    uint64_t a, b;

    do {
        a = CcioMgr.InputState();
        b = CcioMgr.InputState();
    } while(a != b);

    return cc_ccio_link_ok() ? a : 0;
}

// The library sets blink code 3-4 (device error group, CCIO bit) on the underglow LED when the link
// breaks and leaves it after the link is back. Interrupts are held off: the sample interrupt writes
// the same byte.
void cc_ccio_link_poll (void)
{
    static bool down = true;
    bool now = CcioMgr.LinkBroken();

    if(down && !now) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        StatusMgr.BlinkCodeClear(BlinkCodeDriver::BLINK_GROUP_DEVICE_ERROR + 1, 4);
        __set_PRIMASK(primask);
    }
    down = now;
}

void cc_usb_open (void)
{
    UsbMgr.PortOpen();
}

// Same test as UsbManager::Connected() (private), without the 10 ms delay of operator bool().
bool cc_usb_connected (void)
{
    return cdcdf_acm_is_enabled() && UsbMgr.LineState().rs232.DTR &&
            USB->DEVICE.FSMSTATUS.bit.FSMSTATE == USB_FSMSTATUS_FSMSTATE_ON_Val;
}

int32_t cc_usb_getc (void)
{
    return UsbMgr.CharGet();
}

uint32_t cc_usb_tx_free (void)
{
    int32_t n = UsbMgr.AvailableForWrite();

    return n > 0 ? (uint32_t)n : 0;
}

void cc_usb_putc (uint8_t c)
{
    UsbMgr.SendChar(c);
}

}
