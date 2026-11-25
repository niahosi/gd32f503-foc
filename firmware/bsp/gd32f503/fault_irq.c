#include "app.h"

/* 未由生成文件提供的内核故障入口，先撤销功率输出，再停留供调试器查看。 */
void MemManage_Handler(void)
{
    app_fault_stop();
    while (1) {}
}

void BusFault_Handler(void)
{
    app_fault_stop();
    while (1) {}
}

void UsageFault_Handler(void)
{
    app_fault_stop();
    while (1) {}
}
