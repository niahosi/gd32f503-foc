#include "device_config.h"
#include "flash_storage.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sys/mman.h>

int flash_fail_after = -1;
void flash_reset()
{
    void *memory = mmap(reinterpret_cast<void *>(0x08000000U), 0x80000U, PROT_READ | PROT_WRITE,
                        MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
    if (memory == MAP_FAILED)
    {
        std::perror("映射测试 Flash");
        std::exit(1);
    }
    std::memset(memory, 0xFF, 0x80000U);
    flash_fail_after = -1;
}
static bool operation()
{
    if (flash_fail_after == 0)
    {
        return false;
    }
    if (flash_fail_after > 0)
    {
        --flash_fail_after;
    }
    return true;
}
extern "C" bool flash_storage_erase(uint32_t address, uint32_t length)
{
    if (address < FLASH_APP_ADDR || address >= FLASH_END_ADDR || length > FLASH_END_ADDR - address || address % 2048U ||
        length % 2048U || !operation())
    {
        return false;
    }
    std::memset(reinterpret_cast<void *>(address), 0xFF, length);
    return true;
}
extern "C" bool flash_storage_program(uint32_t address, const void *data, uint32_t length)
{
    if (address < FLASH_APP_ADDR || address >= FLASH_END_ADDR || length > FLASH_END_ADDR - address || address % 4U ||
        length % 4U)
    {
        return false;
    }
    auto *out = reinterpret_cast<uint8_t *>(address);
    const auto *in = static_cast<const uint8_t *>(data);
    for (uint32_t i = 0; i < length; i += 4U)
    {
        if (!operation())
        {
            return false;
        }
        uint32_t previous, value;
        std::memcpy(&previous, out + i, 4);
        std::memcpy(&value, in + i, 4);
        /* F503 手册：未擦除地址只允许写全零，不能任意重复编程。 */
        if (previous != 0xFFFFFFFFU && value != 0U)
        {
            return false;
        }
        for (uint32_t j = 0; j < 4U; ++j)
        {
            if ((out[i + j] & in[i + j]) != in[i + j])
            {
                return false;
            }
            out[i + j] &= in[i + j];
        }
    }
    return true;
}
void platform_delay_ms(uint32_t)
{
}
