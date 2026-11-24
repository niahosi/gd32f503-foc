#pragma once
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif
    bool flash_storage_erase(uint32_t address, uint32_t length);
    bool flash_storage_program(uint32_t address, const void *data, uint32_t length);
#ifdef __cplusplus
}
#endif
