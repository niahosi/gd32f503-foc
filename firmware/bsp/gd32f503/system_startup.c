#include "gd32f50x.h"
extern void gd32_vendor_system_init(void);
extern const uint32_t __gVectors[];
void SystemInit(void)
{
    gd32_vendor_system_init();
    /* 使用实际链接的向量表；同一份源码同时适用于 Boot 和偏移后的应用。 */
    SCB->VTOR = (uint32_t)__gVectors;
    __DSB();
    __ISB();
}
