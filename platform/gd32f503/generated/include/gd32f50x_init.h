/*
    \file  gd32f50x_init.h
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

#ifndef GD32F50X_INIT_H
#define GD32F50X_INIT_H

#include "gd32f50x.h"

#ifdef __cplusplus
extern "C" {
 #endif

/* External Includes*/
/* user code [External Includes] begin */

/* user code [External Includes] end */

/* Private Type Definitions */
/* user code [Type Definitions] begin */

/* user code [Type Definitions] end */

/* Shared Macros */
#define HOST_TX_B10_GPIO_PORT GPIOB
#define PWMA_A8_GPIO_PORT GPIOA
#define SOA_A0_GPIO_PORT GPIOA
#define FAULT_N_B15_GPIO_PORT GPIOB
#define DEBUG_RX_A3_GPIO_PORT GPIOA
#define ENCODER_B_A7_PIN GPIO_PIN_7
#define HOST_TX_B10_PIN GPIO_PIN_10
#define SOC_A5_GPIO_PORT GPIOA
#define SLEEP_EN_B14_PIN GPIO_PIN_14
#define ENCODER_A_A6_GPIO_PORT GPIOA
#define PWM_EN_E0_PIN GPIO_PIN_0
#define SOA_A0_PIN GPIO_PIN_0
#define PWMC_A10_PIN GPIO_PIN_10
#define SLEEP_EN_B14_GPIO_PORT GPIOB
#define ENCODER_Z_E15_PIN GPIO_PIN_15
#define SOB_A4_PIN GPIO_PIN_4
#define HOST_RX_B11_GPIO_PORT GPIOB
#define RUNLED_B8_GPIO_PORT GPIOB
#define PWMB_A9_GPIO_PORT GPIOA
#define RUNLED_B8_PIN GPIO_PIN_8
#define HOST_RX_B11_PIN GPIO_PIN_11
#define PWMB_A9_PIN GPIO_PIN_9
#define SOC_A5_PIN GPIO_PIN_5
#define PWM_EN_E0_GPIO_PORT GPIOE
#define VIN12_B1_PIN GPIO_PIN_1
#define VIN12_B1_GPIO_PORT GPIOB
#define PWMC_A10_GPIO_PORT GPIOA
#define ENCODER_Z_E15_GPIO_PORT GPIOE
#define SOB_A4_GPIO_PORT GPIOA
#define DEBUG_TX_A2_PIN GPIO_PIN_2
#define ENCODER_B_A7_GPIO_PORT GPIOA
#define PWMA_A8_PIN GPIO_PIN_8
#define FAULT_N_B15_PIN GPIO_PIN_15
#define ENCODER_A_A6_PIN GPIO_PIN_6
#define DEBUG_TX_A2_GPIO_PORT GPIOA
#define DEBUG_RX_A3_PIN GPIO_PIN_3
/* user code [Shared Macros] begin */

/* user code [Shared Macros] end */

/* External Constants  */
/* user code [External Constants] begin */

/* user code [External Constants] end */

/* External Variables */
/* user code [External Variables] begin */

/* user code [External Variables] end */

void msd_system_init(void);
void msd_clock_init(void);
void msd_gpio_init(void);
void msd_gpio_deinit(void);
void msd_adc0_init(void);
void msd_adc0_deinit(void);
void msd_timer0_init(void);
void msd_timer0_deinit(void);
void msd_timer2_init(void);
void msd_timer2_deinit(void);
void msd_usart1_init(void);
void msd_usart1_deinit(void);
void msd_usart2_init(void);
void msd_usart2_deinit(void);

/* user code [Public Functions] begin */

/* user code [Public Functions] end */

#ifdef __cplusplus
}
 #endif

#endif /*GD32F50X_INIT_H */
