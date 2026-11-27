#include "flash_storage.h"
#include "boot_memory_map.h"
#include "gd32f50x_fmc.h"
#include <string.h>

/* F503 CEO7 全部 512 KB 位于 bank0，手册规定擦除页为 2 KB。 */
static bool range_valid(uint32_t address, uint32_t length)
{
    return address >= FLASH_APP_ADDR && address < FLASH_END_ADDR && length != 0U &&
           length <= FLASH_END_ADDR - address;
}
static void finish_application_flash(void)
{
#ifdef APP_FLASH_GUARD
    extern void app_finish_flash(void);
    app_finish_flash();
#endif
}
static void clear_errors(void)
{
    fmc_flag_clear(FMC_FLAG_BANK0_PGERR);
    fmc_flag_clear(FMC_FLAG_BANK0_WPERR);
    fmc_flag_clear(FMC_FLAG_BANK0_END);
}
bool flash_storage_erase(uint32_t address, uint32_t length)
{
    if (!range_valid(address, length) || address % FLASH_PAGE_BYTES || length % FLASH_PAGE_BYTES)
    {
        return false;
    }
#ifdef APP_FLASH_GUARD
    extern void app_prepare_flash(void);
    app_prepare_flash();
#endif
    fmc_unlock();
    clear_errors();
    for (uint32_t offset = 0; offset < length; offset += FLASH_PAGE_BYTES)
    {
        if (fmc_page_erase(address + offset) != FMC_READY)
        {
            fmc_lock();
            finish_application_flash();
            return false;
        }
    }
    fmc_lock();
    return true;
}
bool flash_storage_program(uint32_t address, const void *data, uint32_t length)
{
    if (data == 0 || !range_valid(address, length) || address % 4U || length % 4U)
    {
        return false;
    }
    fmc_unlock();
    clear_errors();
    for (uint32_t offset = 0; offset < length; offset += 4U)
    {
        uint32_t value;
        memcpy(&value, (const uint8_t *)data + offset, 4);
        if (fmc_word_program(address + offset, value) != FMC_READY)
        {
            fmc_lock();
            finish_application_flash();
            return false;
        }
    }
    fmc_lock();
    __DSB();
    const bool verified = memcmp((const void *)address, data, length) == 0;
    finish_application_flash();
    return verified;
}
