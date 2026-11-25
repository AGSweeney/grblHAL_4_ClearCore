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
extern uint8_t __nvs_start__[], __nvs_size__[];

#define NVS_FLASH_ADDR ((uint32_t)__nvs_start__)
#define NVS_FLASH_SIZE ((uint32_t)__nvs_size__)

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
    NVMCTRL->CTRLB.reg = NVMCTRL_CTRLB_CMDEX_KEY|cmd;

    return wait_ready();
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

static bool nvs_read (uint8_t *dest)
{
    memcpy(dest, (const void *)NVS_FLASH_ADDR, hal.nvs.size);

    return true;
}

static bool nvs_write (uint8_t *source)
{
    uint32_t size = hal.nvs.size, offset;
    uint16_t ctrla = NVMCTRL->CTRLA.reg;
    uint32_t page[NVMCTRL_PAGE_SIZE / sizeof(uint32_t)];
    bool ok;

    if(size > NVS_FLASH_SIZE)
        return false;

    if(!memcmp(source, (const void *)NVS_FLASH_ADDR, size))
        return true;

    while(!NVMCTRL->STATUS.bit.READY);
    NVMCTRL->INTFLAG.reg = NVMCTRL_INTFLAG_MASK;
    // NVM line caches off and manual writes while programming.
    NVMCTRL->CTRLA.reg = (ctrla & ~NVMCTRL_CTRLA_WMODE_Msk)|NVMCTRL_CTRLA_WMODE_MAN|NVMCTRL_CTRLA_CACHEDIS0|NVMCTRL_CTRLA_CACHEDIS1;

    ok = command(NVMCTRL_CTRLB_CMD_EB, NVS_FLASH_ADDR);

    for(offset = 0; ok && offset < size; offset += sizeof(page)) {

        uint32_t n = size - offset;
        volatile uint32_t *dest = (volatile uint32_t *)(NVS_FLASH_ADDR + offset);

        memset(page, 0xFF, sizeof(page));
        memcpy(page, source + offset, n < sizeof(page) ? n : sizeof(page));

        if((ok = command(NVMCTRL_CTRLB_CMD_PBC, NVS_FLASH_ADDR + offset))) {
            for(uint32_t i = 0; i < sizeof(page) / sizeof(uint32_t); i++)
                dest[i] = page[i];
            __DSB();
            ok = command(NVMCTRL_CTRLB_CMD_WP, NVS_FLASH_ADDR + offset);
        }
    }

    NVMCTRL->CTRLA.reg = ctrla;
    cache_invalidate();

    return ok && !memcmp(source, (const void *)NVS_FLASH_ADDR, size);
}

bool nvs_flash_init (void)
{
    hal.nvs.type = NVS_Flash;
    hal.nvs.size_max = NVS_FLASH_SIZE < NVS_SIZE_MAX ? NVS_FLASH_SIZE : NVS_SIZE_MAX;
    hal.nvs.memcpy_from_flash = nvs_read;
    hal.nvs.memcpy_to_flash = nvs_write;

    return true;
}
