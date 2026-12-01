/*
    \file  gd32f50x_it.c
*/
/*
    Copyright (c) 2026, GigaDevice Semiconductor Inc.

    All rights reserved.

    Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice, this
       list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice,
       this list of conditions and the following disclaimer in the documentation
       and/or other materials provided with the distribution.
    3. Neither the name of the copyright holder nor the names of its contributors
       may be used to endorse or promote products derived from this software without
       specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT,
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
OF SUCH DAMAGE.
*/

#include "gd32f50x_it.h"
#include "gd32f50x.h"
#include "gd32f50x_init.h"

/* External Includes*/
/* user code [External Includes] begin */
#include "app.hpp"

/* user code [External Includes] end */

/* Private Type Definitions */
/* user code [Private Type Definitions] begin */

/* user code [Private Type Definitions] end */

/* Private Macros */
#define SRAM_ECC_ERROR_HANDLE(s)                                                                                       \
    do                                                                                                                 \
    {                                                                                                                  \
    } while (1)

/* user code [Private Macros] begin */

/* user code [Private Macros] end */

/* Private Constants */
/* user code [Private Constants] begin */

/* user code [Private Constants] end */

/* Private Variables */
/* user code [Private Variables] begin */

/* user code [Private Variables] end */

/* Private Function Declaration */
/* user code [Private Function Declaration] begin */

/* user code [Private Function Declaration] end */

/* Extern Variables */
/* user code [Extern Variables] begin */

/* user code [Extern Variables] end */

/*!
    \brief enable core NVIC request and configures its priority.
    \param[in] nvic_irq: the NVIC interrupt request, detailed in IRQn_Type
    \param[in] nvic_irq_pre_priority:Pre-emption priority.
    \param[in] nvic_irq_sub_priority:Sub-priority.
    \retval    none
 */
void nvic_exception_irq_enable(IRQn_Type nvic_irq, uint8_t nvic_irq_pre_priority, uint8_t nvic_irq_sub_priority)
{
    uint32_t nvic_prigroup;
    uint32_t nvic_priority;

    /* check for nvic_irq values */
    if (nvic_irq < MemoryManagement_IRQn || nvic_irq > SysTick_IRQn)
    {
        /* do not set priorities for these IRQs */
        return;
    }

    /* retrieve the current priority grouping */
    nvic_prigroup = NVIC_GetPriorityGrouping();

    /* encode pre-emption and sub-priority into a single priority value */
    nvic_priority =
        NVIC_EncodePriority(nvic_prigroup, (uint32_t)nvic_irq_pre_priority, (uint32_t)nvic_irq_sub_priority);

    /* set the encoded priority for the IRQ */
    NVIC_SetPriority(nvic_irq, nvic_priority);

    /* enable core exceptions */
    switch (nvic_irq)
    {
    case MemoryManagement_IRQn:
        SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk; /* memory Management fault */
        break;
    case BusFault_IRQn:
        SCB->SHCSR |= SCB_SHCSR_BUSFAULTENA_Msk; /* bus fault */
        break;
    case UsageFault_IRQn:
        SCB->SHCSR |= SCB_SHCSR_USGFAULTENA_Msk; /* usage fault */
        break;
    case DebugMonitor_IRQn:
        CoreDebug->DEMCR |= CoreDebug_DEMCR_MON_EN_Msk; /* debug monitor interrupt */
        break;

    case NonMaskableInt_IRQn:
    case HardFault_IRQn:
    case SVCall_IRQn:
    case PendSV_IRQn:
        /* these core exceptions are fixed to be enabled */
        break;
    case SysTick_IRQn:
        /* should be configured by systick_config */
        break;

    default:
        /* no action required for unhandled core exceptions in this context */
        break;
    }
}

/*!
    \brief      disable NVIC interrupt request
    \param[in]  nvic_irq: the NVIC interrupt request, detailed in IRQn_Type
    \param[out] none
    \retval     none
*/
void nvic_exception_irq_disable(IRQn_Type nvic_irq)
{
    if ((int32_t)(nvic_irq) <= SysTick_IRQn)
    {
        /* disable core exceptions */
        switch (nvic_irq)
        {
        case MemoryManagement_IRQn:
            SCB->SHCSR &= ~SCB_SHCSR_MEMFAULTENA_Msk; /* memory management fault */
            break;
        case BusFault_IRQn:
            SCB->SHCSR &= ~SCB_SHCSR_BUSFAULTENA_Msk; /* bus fault */
            break;
        case UsageFault_IRQn:
            SCB->SHCSR &= ~SCB_SHCSR_USGFAULTENA_Msk; /* usage fault */
            break;
        case DebugMonitor_IRQn:
            CoreDebug->DEMCR &= ~CoreDebug_DEMCR_MON_EN_Msk; /* debug monitor interrupt */
            break;

        case NonMaskableInt_IRQn:
        case HardFault_IRQn:
        case SVCall_IRQn:
        case PendSV_IRQn:
            /* these core exceptions are fixed to be enabled */
            break;
        case SysTick_IRQn:
            /* should be configured by systick_config */
            break;

        default:
            /* no action required for unhandled core exceptions in this context */
            break;
        }
    }
    else
    {
        /* do nothing */
    }
}

/*!
    \brief      Non Maskable Interrupt Handler
    \param[in]  none
    \param[out] none
    \retval     none
*/
void NMI_Handler(void)
{
    /* user code [NMI_IRQn local 0] begin */
    app_fault_stop();

    /* user code [NMI_IRQn local 0] end */

    if (SET == syscfg_sram_ecc_flag_get(SYSCFG_SRAMECCSTAT_SRAMECCMEIF))
    {
        SRAM_ECC_ERROR_HANDLE("SRAM non-correction event detected\r\n");
    }
    else if (SET == syscfg_sram_ecc_flag_get(SYSCFG_SRAMECCSTAT_SRAMECCSEIF))
    {
        SRAM_ECC_ERROR_HANDLE("SRAM single bit correction event detected\r\n");
    }
    else
    {
        /* if NMI exception occurs, go to infinite loop */
        /* HXTAL clock monitor NMI error or NMI pin error */
        while (1)
        {
        }
    }

    /* user code [NMI_IRQn local 2] begin */

    /* user code [NMI_IRQn local 2] end */
}

/*!
    \brief      HardFault Exception Handler
    \param[in]  none
    \param[out] none
    \retval     none
*/
void HardFault_Handler(void)
{
    /* user code [HardFault_IRQn local 0] begin */
    app_fault_stop();

    /* user code [HardFault_IRQn local 0] end */
    while (1)
    {
        /* user code [HardFault_IRQn local 1] begin */

        /* user code [HardFault_IRQn local 1] end */
    }
}

/*!
    \brief      System Service Call Via SWI Instruction Exception Handler
    \param[in]  none
    \param[out] none
    \retval     none
*/
void SVC_Handler(void)
{
    /* user code [SVC_IRQn local 0] begin */
    app_fault_stop();

    /* user code [SVC_IRQn local 0] end */
    while (1)
    {
        /* user code [SVC_IRQn local 1] begin */

        /* user code [SVC_IRQn local 1] end */
    }
}

/*!
    \brief      PendSV Exception Handler
    \param[in]  none
    \param[out] none
    \retval     none
*/
void PendSV_Handler(void)
{
    /* user code [PendSV_IRQn local 0] begin */
    app_fault_stop();

    /* user code [PendSV_IRQn local 0] end */
    while (1)
    {
        /* user code [PendSV_IRQn local 1] begin */

        /* user code [PendSV_IRQn local 1] end */
    }
}

/*!
    \brief      SysTick Timer Interrupt Handler
    \param[in]  none
    \param[out] none
    \retval     none
*/
void SysTick_Handler(void)
{
    /* user code [SysTick_IRQn local 0] begin */
    /* 生成器已将 SysTick 配为 1 ms，此处转发应用时基。 */
    app_tick_1ms();

    /* user code [SysTick_IRQn local 0] end */

    /* user code [SysTick_IRQn local 1] begin */

    /* user code [SysTick_IRQn local 1] end */
}

/*!
    \brief      ADC0 And ADC1 Global Interrupt Handler
    \param[in]  none
    \param[out] none
    \retval     none
*/
void ADC0_1_IRQHandler(void)
{
    /* user code [ADC0_1_IRQn local 0] begin */ 
    //NOTE - 注入组
    if (adc_interrupt_flag_get(ADC0, ADC_INT_FLAG_EOIC) != RESET) 
    {
        const uint32_t start_cycles = DWT->CYCCNT;
        adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EOIC);
        app_adc_sample();
        rtt_debug_sample(); // NOTE - 按分频把本拍16通道数据塞进无锁环形队列
        app_adc_last_cycles = DWT->CYCCNT - start_cycles;
        if (app_adc_last_cycles > app_adc_max_cycles)
        {
            app_adc_max_cycles = app_adc_last_cycles;
        }
    }

    //NOTE - 规则组
    if (adc_interrupt_flag_get(ADC0, ADC_INT_FLAG_EORC) != RESET)
    {
        adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EORC);
        ++app_vbus_ticks;
        app_vbus_last_ms = app_uptime_ms;
    }
    /* user code [ADC0_1_IRQn local 0] end */

    /* user code [ADC0_1_IRQn local 1] begin */

    /* user code [ADC0_1_IRQn local 1] end */
}

/*!
    \brief      EXTI10_15 Interrupts Handler
    \param[in]  none
    \param[out] none
    \retval     none
*/
void EXTI10_15_IRQHandler(void)
{
    /* user code [EXTI10_15_IRQn local 0] begin */
    /* 清除 Z 相标志后记录事件；保持 AB 计数器连续运行。 */
    if (exti_interrupt_flag_get(EXTI_15) != RESET)
    {
        exti_interrupt_flag_clear(EXTI_15);
        app_encoder_index();
    }

    /* user code [EXTI10_15_IRQn local 0] end */

    /* user code [EXTI10_15_IRQn local 1] begin */

    /* user code [EXTI10_15_IRQn local 1] end */
}
