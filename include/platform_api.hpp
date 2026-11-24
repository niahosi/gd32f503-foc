#pragma once
#include <stdint.h>
#if defined(__arm__) || defined(__thumb__)
#include "gd32f50x.h"
#else
inline uint32_t __get_PRIMASK()
{
    return 0U;
}
inline void __disable_irq() {}
inline void __enable_irq() {}
inline void __set_PRIMASK(uint32_t) {}
inline void __DMB() {}
#endif
void platform_delay_ms(uint32_t ms);
