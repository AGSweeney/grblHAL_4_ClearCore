/*
  nvs_flash.c - settings storage in the top flash block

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

#include <string.h>

#include "driver.h"

// Reserved by the linker script. Lies in the upper flash bank; the linker script keeps the
// program in the lower one so that interrupts keep running from flash during an erase.
extern uint8_t __nvs_start__[], __nvs_size__[], __scratch_start__[];

#define NVS_FLASH_ADDR ((uint32_t)__nvs_start__)
#define NVS_FLASH_SIZE ((uint32_t)__nvs_size__)

// While the flash controller is busy erasing or writing, the MPU denies all access to the upper bank.
// Only then: loading the page buffer is itself a write to the upper bank. An interrupt that touches it
// raises a MemManage fault, which is counted and turns the MPU off: the access is retried and waits
// for the flash, as it would have without the MPU. $CCSTAT reports the count and last address.
#define MPU_REGION 7

static volatile uint32_t bank_faults = 0, bank_fault_pc = 0;

static void upper_bank_lock (bool on)
{
    __DSB();
    if(on) {
        MPU->RNR = MPU_REGION;
        MPU->RBAR = 0x40000;
        MPU->RASR = MPU_RASR_XN_Msk | (0 << MPU_RASR_AP_Pos) | ((18 - 1) << MPU_RASR_SIZE_Pos) | MPU_RASR_ENABLE_Msk; // 256 KB, no access
        MPU->CTRL = MPU_CTRL_PRIVDEFENA_Msk | MPU_CTRL_ENABLE_Msk;
    } else
        MPU->CTRL = 0;
    __DSB();
    __ISB();
}

__attribute__((used)) void bank_fault (uint32_t *frame)
{
    bank_faults++;
    bank_fault_pc = (SCB->CFSR & (1UL << 7)) ? SCB->MMFAR : frame[6];
    SCB->CFSR = 0xFFUL; // MemManage status bits, MMARVALID is bit 7
    MPU->CTRL = 0;
    __DSB();
    __ISB();
}

__attribute__((naked)) void MemManagement_Handler (void)
{
    __asm volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n b bank_fault\n");
}

uint32_t nvs_flash_bank_faults (uint32_t *last_pc)
{
    *last_pc = bank_fault_pc;

    return bank_faults;
}

static bool wait_ready (void)
{
    while(!NVMCTRL->STATUS.bit.READY);

    return !(NVMCTRL->INTFLAG.reg & (NVMCTRL_INTFLAG_ADDRE|NVMCTRL_INTFLAG_PROGE|NVMCTRL_INTFLAG_LOCKE|NVMCTRL_INTFLAG_NVME));
}

static bool command (uint32_t cmd, uint32_t addr)
{
    if(!wait_ready())
        return false;

    NVMCTRL->ADDR.reg = addr;
    upper_bank_lock(true);
    NVMCTRL->CTRLB.reg = NVMCTRL_CTRLB_CMDEX_KEY|cmd;
    bool ok = wait_ready();
    upper_bank_lock(false);

    return ok;
}

static void cache_invalidate (void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    CMCC->CTRL.reg = 0;
    while(CMCC->SR.bit.CSTS);
    CMCC->MAINT0.reg = CMCC_MAINT0_INVALL;
    CMCC->CTRL.reg = CMCC_CTRL_CEN;
    __set_PRIMASK(primask);
}

bool nvs_flash_read_raw (uint32_t nvs_address, uint8_t *dest, uint32_t size)
{
    if(nvs_address + size > NVS_FLASH_SIZE)
        return false;

    memcpy(dest, (const void *)(NVS_FLASH_ADDR + nvs_address), size);

    return true;
}

static bool nvs_read (uint8_t *dest)
{
    memcpy(dest, (const void *)NVS_FLASH_ADDR, hal.nvs.size);

    return true;
}

static bool flash_write (uint32_t addr, const uint8_t *source, uint32_t size);

static bool nvs_write (uint8_t *source)
{
    if(hal.nvs.size > NVS_FLASH_SIZE)
        return false;

    if(!memcmp(source, (const void *)NVS_FLASH_ADDR, hal.nvs.size))
        return true;

    return flash_write(NVS_FLASH_ADDR, source, hal.nvs.size) && !memcmp(source, (const void *)NVS_FLASH_ADDR, hal.nvs.size);
}

// Erases the 8 KB block at addr and writes size bytes.
static bool flash_write (uint32_t addr, const uint8_t *source, uint32_t size)
{
    uint32_t offset;
    uint16_t ctrla = NVMCTRL->CTRLA.reg;
    uint32_t page[NVMCTRL_PAGE_SIZE / sizeof(uint32_t)];
    bool ok;

    while(!NVMCTRL->STATUS.bit.READY);
    NVMCTRL->INTFLAG.reg = NVMCTRL_INTFLAG_MASK;
    // NVM line caches off and manual writes while programming.
    NVMCTRL->CTRLA.reg = (ctrla & ~NVMCTRL_CTRLA_WMODE_Msk)|NVMCTRL_CTRLA_WMODE_MAN|NVMCTRL_CTRLA_CACHEDIS0|NVMCTRL_CTRLA_CACHEDIS1;

    ok = command(NVMCTRL_CTRLB_CMD_EB, addr);

    for(offset = 0; ok && offset < size; offset += sizeof(page)) {

        uint32_t n = size - offset;
        volatile uint32_t *dest = (volatile uint32_t *)(addr + offset);

        for(uint32_t i = 0; i < sizeof(page); i++) // Not memset/memcpy: those may be in the upper bank.
            ((uint8_t *)page)[i] = i < n ? source[offset + i] : 0xFF;

        if((ok = command(NVMCTRL_CTRLB_CMD_PBC, addr + offset))) {
            for(uint32_t i = 0; i < sizeof(page) / sizeof(uint32_t); i++)
                dest[i] = page[i];
            __DSB();
            ok = command(NVMCTRL_CTRLB_CMD_WP, addr + offset);
        }
    }

    NVMCTRL->CTRLA.reg = ctrla;
    cache_invalidate();

    return ok;
}

// Erases and writes the scratch block below the settings, for testing the bank separation under load.
bool nvs_flash_scratch_test (void)
{
    static uint8_t data[NVMCTRL_PAGE_SIZE];
    static uint32_t n = 0;

    for(uint32_t i = 0; i < sizeof(data); i++)
        data[i] = (uint8_t)(n + i);
    n++;

    return flash_write((uint32_t)__scratch_start__, data, sizeof(data)) && !memcmp(data, __scratch_start__, sizeof(data));
}

bool nvs_flash_init (void)
{
    NVIC_SetPriority(MemoryManagement_IRQn, 0);
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk;

    hal.nvs.type = NVS_Flash;
    hal.nvs.size_max = NVS_FLASH_SIZE < NVS_SIZE_MAX ? NVS_FLASH_SIZE : NVS_SIZE_MAX;
    hal.nvs.memcpy_from_flash = nvs_read;
    hal.nvs.memcpy_to_flash = nvs_write;

    return true;
}
