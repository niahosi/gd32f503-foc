/*
    \file  gd32f50x_init.c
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

#include "gd32f50x_init.h"
#include "gd32f50x_it.h"

/* External Includes*/
/* user code [External Includes] begin */

/* user code [External Includes] end */

/* Private Type Definitions */
/* user code [Private Type Definitions] begin */

/* user code [Private Type Definitions] end */

/* Private Macros */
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
    \brief      SYSTEM initialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_system_init(void)
{
    /* user code [system_init local 0] begin */

    /* user code [system_init local 0] end */

    rcu_periph_clock_enable(RCU_SYSCFG);
    nvic_priority_group_set(NVIC_PRIGROUP_PRE4_SUB0);

    nvic_exception_irq_enable(SVCall_IRQn, 0, 0);
    nvic_exception_irq_enable(PendSV_IRQn, 0, 0);
    nvic_exception_irq_enable(SysTick_IRQn, 15, 0);

    /* user code [system_init local 1] begin */

    /* user code [system_init local 1] end */
}

/*!
    \brief      CLOCK initialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_clock_init(void)
{
    /* user code [clock_init local 0] begin */

    /* user code [clock_init local 0] end */

    rcu_osci_bypass_mode_enable(RCU_HXTAL);

    rcu_osci_on(RCU_HXTAL);
    while (rcu_osci_stab_wait(RCU_HXTAL) != SUCCESS);

    rcu_ahb_clock_config(RCU_AHB_CKSYS_DIV4);
    rcu_apb1_clock_config(RCU_APB1_CKAHB_DIV2);
    rcu_apb2_clock_config(RCU_APB2_CKAHB_DIV1);

    rcu_prediv0_config(RCU_PREDIV0_DIV2);
    rcu_pll0_config(RCU_PLL0SRC_HXTAL, RCU_PLL0_MUL63, RCU_PLL0_DIV1);
    rcu_osci_on(RCU_PLL0_CK);
    while (rcu_osci_stab_wait(RCU_PLL0_CK) != SUCCESS);

    rcu_ahb_clock_config(RCU_AHB_CKSYS_DIV1);

    rcu_system_clock_source_config(RCU_CKSYSSRC_PLL0P);
    while (RCU_SCSS_PLL0P != rcu_system_clock_source_get());

    rcu_adc_clock_config(RCU_CKADC_CKAPB2_DIV6);

    /* update SystemCoreClock value */
    SystemCoreClockUpdate();

    /* setup systick timer for 1000Hz interrupts */
    if (SysTick_Config(SystemCoreClock / 1000U))
    {
        /* capture error */
        while (1);
    }

    systick_clksource_set(SYSTICK_CLKSOURCE_HCLK);

    /* user code [clock_init local 1] begin */

    /* user code [clock_init local 1] end */
}

/*!
    \brief      GPIO initialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_gpio_init(void)
{
    /* user code [gpio_init local 0] begin */

    /* user code [gpio_init local 0] end */

    rcu_periph_clock_enable(RCU_GPIOE);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_AF);

    gpio_bit_reset(SLEEP_EN_B14_GPIO_PORT, SLEEP_EN_B14_PIN);
    gpio_mode_set(SLEEP_EN_B14_GPIO_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, SLEEP_EN_B14_PIN);
    gpio_output_options_set(SLEEP_EN_B14_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL0, SLEEP_EN_B14_PIN);

    gpio_mode_set(FAULT_N_B15_GPIO_PORT, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, FAULT_N_B15_PIN);

    gpio_bit_set(RUNLED_B8_GPIO_PORT, RUNLED_B8_PIN);
    gpio_mode_set(RUNLED_B8_GPIO_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, RUNLED_B8_PIN);
    gpio_output_options_set(RUNLED_B8_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL0, RUNLED_B8_PIN);

    gpio_bit_reset(PWM_EN_E0_GPIO_PORT, PWM_EN_E0_PIN);
    gpio_mode_set(PWM_EN_E0_GPIO_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, PWM_EN_E0_PIN);
    gpio_output_options_set(PWM_EN_E0_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL0, PWM_EN_E0_PIN);

    gpio_mode_set(ENCODER_Z_E15_GPIO_PORT, GPIO_MODE_INPUT, GPIO_PUPD_PULLDOWN, ENCODER_Z_E15_PIN);
    gpio_exti_source_select(GPIO_PORT_SOURCE_GPIOE, GPIO_PIN_SOURCE_15);
    exti_init(EXTI_15, EXTI_INTERRUPT, EXTI_TRIG_RISING);
    exti_interrupt_flag_clear(EXTI_15);

    nvic_irq_enable(EXTI10_15_IRQn, 2, 0);

    /* user code [gpio_init local 1] begin */

    /* user code [gpio_init local 1] end */
}

/*!
    \brief      GPIO deinitialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_gpio_deinit(void)
{
    /* user code [gpio_deinit local 0] begin */

    /* user code [gpio_deinit local 0] end */

    rcu_periph_clock_disable(RCU_GPIOE);
    rcu_periph_clock_disable(RCU_GPIOB);
    rcu_periph_clock_disable(RCU_GPIOA);
    rcu_periph_clock_disable(RCU_AF);

    exti_deinit();

    /* user code [gpio_deinit local 1] begin */

    /* user code [gpio_deinit local 1] end */
}

/*!
    \brief      ADC0 initialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_adc0_init(void)
{
    /* user code [adc0_init local 0] begin */

    /* user code [adc0_init local 0] end */

    rcu_periph_clock_enable(RCU_ADC0);

    gpio_mode_set(SOB_A4_GPIO_PORT, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, SOB_A4_PIN);

    gpio_mode_set(SOC_A5_GPIO_PORT, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, SOC_A5_PIN);

    gpio_mode_set(SOA_A0_GPIO_PORT, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, SOA_A0_PIN);

    gpio_mode_set(VIN12_B1_GPIO_PORT, GPIO_MODE_ANALOG, GPIO_PUPD_NONE, VIN12_B1_PIN);

    adc_sync_mode_config(ADC_MODE_FREE);
    adc_data_alignment_config(ADC0, ADC_DATAALIGN_RIGHT);
    adc_resolution_config(ADC0, ADC_RESOLUTION_12B);
    adc_special_function_config(ADC0, ADC_SCAN_MODE, ENABLE);
    adc_channel_length_config(ADC0, ADC_ROUTINE_CHANNEL, 1);
    adc_external_trigger_config(ADC0, ADC_ROUTINE_CHANNEL, EXTERNAL_TRIGGER_DISABLE);
    adc_routine_channel_config(ADC0, 0, ADC_CHANNEL_9, ADC_SAMPLETIME_239POINT5);
    adc_channel_length_config(ADC0, ADC_INSERTED_CHANNEL, 3);
    adc_external_trigger_config(ADC0, ADC_INSERTED_CHANNEL, EXTERNAL_TRIGGER_DISABLE);
    adc_inserted_channel_config(ADC0, 0, ADC_CHANNEL_0, ADC_SAMPLETIME_55POINT5);
    adc_inserted_channel_config(ADC0, 1, ADC_CHANNEL_4, ADC_SAMPLETIME_55POINT5);
    adc_inserted_channel_config(ADC0, 2, ADC_CHANNEL_5, ADC_SAMPLETIME_55POINT5);
    adc_inserted_channel_offset_config(ADC0, ADC_INSERTED_CHANNEL_0, 0);
    adc_inserted_channel_offset_config(ADC0, ADC_INSERTED_CHANNEL_1, 0);
    adc_inserted_channel_offset_config(ADC0, ADC_INSERTED_CHANNEL_2, 0);

    nvic_irq_enable(ADC0_1_IRQn, 0, 0);

    /* user code [adc0_init local 1] begin */

    /* user code [adc0_init local 1] end */
}

/*!
    \brief      ADC0 deinitialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_adc0_deinit(void)
{
    /* user code [adc0_deinit local 0] begin */

    /* user code [adc0_deinit local 0] end */
    adc_deinit(ADC0);

    rcu_periph_clock_disable(RCU_ADC0);

    /* user code [adc0_deinit local 1] begin */

    /* user code [adc0_deinit local 1] end */
}

/*!
    \brief      TIMER0 initialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_timer0_init(void)
{
    /* user code [timer0_init local 0] begin */

    /* user code [timer0_init local 0] end */

    timer_parameter_struct timer0_parameter;
    timer_oc_parameter_struct timer0_oc_parameter;
    timer_break_parameter_struct timer0_break_parameter;

    rcu_periph_clock_enable(RCU_TIMER0);

    gpio_af_set(PWMC_A10_GPIO_PORT, GPIO_AF_1, PWMC_A10_PIN);
    gpio_mode_set(PWMC_A10_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_NONE, PWMC_A10_PIN);
    gpio_output_options_set(PWMC_A10_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL2, PWMC_A10_PIN);

    gpio_af_set(PWMA_A8_GPIO_PORT, GPIO_AF_1, PWMA_A8_PIN);
    gpio_mode_set(PWMA_A8_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_NONE, PWMA_A8_PIN);
    gpio_output_options_set(PWMA_A8_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL2, PWMA_A8_PIN);

    gpio_af_set(PWMB_A9_GPIO_PORT, GPIO_AF_1, PWMB_A9_PIN);
    gpio_mode_set(PWMB_A9_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_NONE, PWMB_A9_PIN);
    gpio_output_options_set(PWMB_A9_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL2, PWMB_A9_PIN);

    timer_struct_para_init(&timer0_parameter);
    timer_channel_output_struct_para_init(&timer0_oc_parameter);
    timer_break_struct_para_init(&timer0_break_parameter);

    timer_auto_reload_shadow_enable(TIMER0);
    timer_master_slave_mode_config(TIMER0, TIMER_MASTER_SLAVE_MODE_DISABLE);
    timer_master_output_trigger_source_select(TIMER0, TIMER_TRI_OUT_SRC_RESET);

    timer0_parameter.prescaler = 0;
    timer0_parameter.alignedmode = TIMER_COUNTER_CENTER_BOTH;
    timer0_parameter.clockdivision = TIMER_CKDIV_DIV1;
    timer0_parameter.period = 4200;
    timer0_parameter.repetitioncounter = 0;
    timer_init(TIMER0, &timer0_parameter);

    timer_counter_initial_register_config(TIMER0, DISABLE);

    timer0_oc_parameter.ocpolarity = TIMER_OC_POLARITY_HIGH;
    timer0_oc_parameter.outputstate = TIMER_CCX_ENABLE;
    timer0_oc_parameter.outputnstate = TIMER_CCXN_DISABLE;
    timer0_oc_parameter.ocidlestate = TIMER_OC_IDLE_STATE_LOW;
    timer_channel_output_config(TIMER0, TIMER_CH_0, &timer0_oc_parameter);

    timer_channel_output_mode_config(TIMER0, TIMER_CH_0, TIMER_OC_MODE_PWM0);
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_0, 0);
    timer_channel_output_shadow_config(TIMER0, TIMER_CH_0, TIMER_OC_SHADOW_ENABLE);
    timer_channel_output_clear_config(TIMER0, TIMER_CH_0, TIMER_OC_CLEAR_DISABLE);
    timer_channel_output_compare_fast_config(TIMER0, TIMER_CH_0, TIMER_OC_FAST_DISABLE);

    timer0_oc_parameter.outputstate = TIMER_CCX_ENABLE;
    timer0_oc_parameter.outputnstate = TIMER_CCXN_DISABLE;
    timer0_oc_parameter.ocpolarity = TIMER_OC_POLARITY_HIGH;
    timer0_oc_parameter.ocidlestate = TIMER_OC_IDLE_STATE_LOW;
    timer_channel_output_config(TIMER0, TIMER_CH_1, &timer0_oc_parameter);

    timer_channel_output_mode_config(TIMER0, TIMER_CH_1, TIMER_OC_MODE_PWM0);
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_1, 0);
    timer_channel_output_shadow_config(TIMER0, TIMER_CH_1, TIMER_OC_SHADOW_ENABLE);
    timer_channel_output_clear_config(TIMER0, TIMER_CH_1, TIMER_OC_CLEAR_DISABLE);
    timer_channel_output_compare_fast_config(TIMER0, TIMER_CH_1, TIMER_OC_FAST_DISABLE);

    timer0_oc_parameter.outputstate = TIMER_CCX_ENABLE;
    timer0_oc_parameter.outputnstate = TIMER_CCXN_DISABLE;
    timer0_oc_parameter.ocpolarity = TIMER_OC_POLARITY_HIGH;
    timer0_oc_parameter.ocidlestate = TIMER_OC_IDLE_STATE_LOW;
    timer_channel_output_config(TIMER0, TIMER_CH_2, &timer0_oc_parameter);

    timer_channel_output_mode_config(TIMER0, TIMER_CH_2, TIMER_OC_MODE_PWM0);
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_2, 0);
    timer_channel_output_shadow_config(TIMER0, TIMER_CH_2, TIMER_OC_SHADOW_ENABLE);
    timer_channel_output_clear_config(TIMER0, TIMER_CH_2, TIMER_OC_CLEAR_DISABLE);
    timer_channel_output_compare_fast_config(TIMER0, TIMER_CH_2, TIMER_OC_FAST_DISABLE);

    timer0_break_parameter.runoffstate = TIMER_ROS_STATE_DISABLE;
    timer0_break_parameter.ideloffstate = TIMER_IOS_STATE_DISABLE;
    timer0_break_parameter.deadtime = 0;
    timer0_break_parameter.outputautostate = TIMER_OUTAUTO_DISABLE;
    timer0_break_parameter.protectmode = TIMER_CCHP0_PROT_OFF;
    timer_break_config(TIMER0, &timer0_break_parameter);

    timer_automatic_output_disable(TIMER0);
    timer_dead_time_different_config(TIMER0, DISABLE);

    timer_channel_composite_pwm_mode_config(TIMER0, TIMER_CH_0, DISABLE);
    timer_channel_composite_pwm_mode_config(TIMER0, TIMER_CH_1, DISABLE);
    timer_channel_composite_pwm_mode_config(TIMER0, TIMER_CH_2, DISABLE);

    timer_channel_composite_asymmetric_pwm_level_config(TIMER0, TIMER_CH_0, DISABLE);
    timer_channel_composite_asymmetric_pwm_level_config(TIMER0, TIMER_CH_1, DISABLE);
    timer_channel_composite_asymmetric_pwm_level_config(TIMER0, TIMER_CH_2, DISABLE);

    timer_output_match_pulse_select(TIMER0, TIMER_CH_0, TIMER_PULSE_OUTPUT_NORMAL);
    timer_output_match_pulse_select(TIMER0, TIMER_CH_1, TIMER_PULSE_OUTPUT_NORMAL);
    timer_output_match_pulse_select(TIMER0, TIMER_CH_2, TIMER_PULSE_OUTPUT_NORMAL);

    /* user code [timer0_init local 1] begin */

    /* user code [timer0_init local 1] end */
}

/*!
    \brief      TIMER0 deinitialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_timer0_deinit(void)
{
    /* user code [timer0_deinit local 0] begin */

    /* user code [timer0_deinit local 0] end */
    timer_deinit(TIMER0);

    rcu_periph_clock_disable(RCU_TIMER0);

    /* user code [timer0_deinit local 1] begin */

    /* user code [timer0_deinit local 1] end */
}

/*!
    \brief      TIMER2 initialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_timer2_init(void)
{
    /* user code [timer2_init local 0] begin */

    /* user code [timer2_init local 0] end */

    timer_parameter_struct timer2_parameter;
    timer_ic_parameter_struct timer2_ic_parameter;

    rcu_periph_clock_enable(RCU_TIMER2);

    gpio_af_set(ENCODER_A_A6_GPIO_PORT, GPIO_AF_1, ENCODER_A_A6_PIN);
    gpio_mode_set(ENCODER_A_A6_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, ENCODER_A_A6_PIN);
    gpio_output_options_set(ENCODER_A_A6_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL2, ENCODER_A_A6_PIN);

    gpio_af_set(ENCODER_B_A7_GPIO_PORT, GPIO_AF_1, ENCODER_B_A7_PIN);
    gpio_mode_set(ENCODER_B_A7_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, ENCODER_B_A7_PIN);
    gpio_output_options_set(ENCODER_B_A7_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL2, ENCODER_B_A7_PIN);

    timer_struct_para_init(&timer2_parameter);
    timer_channel_input_struct_para_init(&timer2_ic_parameter);

    timer_auto_reload_shadow_disable(TIMER2);
    timer_master_slave_mode_config(TIMER2, TIMER_MASTER_SLAVE_MODE_DISABLE);
    timer_master_output_trigger_source_select(TIMER2, TIMER_TRI_OUT_SRC_RESET);

    timer2_parameter.prescaler = 0;
    timer2_parameter.alignedmode = TIMER_COUNTER_EDGE;
    timer2_parameter.clockdivision = TIMER_CKDIV_DIV1;
    timer2_parameter.period = 65535;
    timer_init(TIMER2, &timer2_parameter);

    timer_quadrature_decoder_mode_config(TIMER2, TIMER_QUAD_DECODER_MODE2, TIMER_IC_POLARITY_RISING, TIMER_IC_POLARITY_RISING);
    timer_single_pulse_mode_config(TIMER2, TIMER_SP_MODE_REPETITIVE);

    timer2_ic_parameter.icpolarity = TIMER_IC_POLARITY_RISING;
    timer2_ic_parameter.icselection = TIMER_IC_SELECTION_DIRECTTI;
    timer2_ic_parameter.icprescaler = TIMER_IC_PSC_DIV1;
    timer2_ic_parameter.icfilter = 6;
    timer_input_capture_config(TIMER2, TIMER_CH_0, &timer2_ic_parameter);

    timer2_ic_parameter.icpolarity = TIMER_IC_POLARITY_RISING;
    timer2_ic_parameter.icselection = TIMER_IC_SELECTION_DIRECTTI;
    timer2_ic_parameter.icprescaler = TIMER_IC_PSC_DIV1;
    timer2_ic_parameter.icfilter = 6;
    timer_input_capture_config(TIMER2, TIMER_CH_1, &timer2_ic_parameter);

    timer_decoder_disconnection_detection_config(TIMER2, DISABLE);
    timer_decoder_jump_detection_config(TIMER2, DISABLE);

    /* user code [timer2_init local 1] begin */

    /* user code [timer2_init local 1] end */
}

/*!
    \brief      TIMER2 deinitialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_timer2_deinit(void)
{
    /* user code [timer2_deinit local 0] begin */

    /* user code [timer2_deinit local 0] end */
    timer_deinit(TIMER2);

    rcu_periph_clock_disable(RCU_TIMER2);

    /* user code [timer2_deinit local 1] begin */

    /* user code [timer2_deinit local 1] end */
}

/*!
    \brief      USART1 initialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_usart1_init(void)
{
    /* user code [usart1_init local 0] begin */

    /* user code [usart1_init local 0] end */

    rcu_periph_clock_enable(RCU_USART1);

    gpio_af_set(DEBUG_TX_A2_GPIO_PORT, GPIO_AF_0, DEBUG_TX_A2_PIN);
    gpio_mode_set(DEBUG_TX_A2_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, DEBUG_TX_A2_PIN);
    gpio_output_options_set(DEBUG_TX_A2_GPIO_PORT, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, DEBUG_TX_A2_PIN);

    gpio_af_set(DEBUG_RX_A3_GPIO_PORT, GPIO_AF_0, DEBUG_RX_A3_PIN);
    gpio_mode_set(DEBUG_RX_A3_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, DEBUG_RX_A3_PIN);
    gpio_output_options_set(DEBUG_RX_A3_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL3, DEBUG_RX_A3_PIN);

    usart_baudrate_set(USART1, 921600);
    usart_word_length_set(USART1, USART_WL_8BIT);
    usart_parity_config(USART1, USART_PM_NONE);
    usart_stop_bit_set(USART1, USART_STB_1BIT);
    usart_receive_config(USART1, USART_RECEIVE_ENABLE);
    usart_transmit_config(USART1, USART_TRANSMIT_ENABLE);
    usart_oversample_config(USART1, USART_OVSMOD_16);
    usart_sample_bit_config(USART1, USART_OSB_3BIT);
    usart_data_first_config(USART1, USART_MSBF_LSB);
    usart_invert_config(USART1, USART_TXPIN_DISABLE);
    usart_invert_config(USART1, USART_RXPIN_DISABLE);
    usart_invert_config(USART1, USART_DINV_DISABLE);
    usart_enable(USART1);

    /* user code [usart1_init local 1] begin */
    /* 空闲释放 TX 并保持 RX 内部上拉；重新生成代码后仍防总线争用与悬空误触发。 */
    gpio_mode_set(DEBUG_TX_A2_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, DEBUG_TX_A2_PIN);
    gpio_output_options_set(DEBUG_TX_A2_GPIO_PORT, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, DEBUG_TX_A2_PIN);
    gpio_mode_set(DEBUG_RX_A3_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, DEBUG_RX_A3_PIN);

    /* user code [usart1_init local 1] end */
}

/*!
    \brief      USART1 deinitialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_usart1_deinit(void)
{
    /* user code [usart1_deinit local 0] begin */

    /* user code [usart1_deinit local 0] end */
    usart_deinit(USART1);

    rcu_periph_clock_disable(RCU_USART1);

    /* user code [usart1_deinit local 1] begin */

    /* user code [usart1_deinit local 1] end */
}

/*!
    \brief      USART2 initialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_usart2_init(void)
{
    /* user code [usart2_init local 0] begin */

    /* user code [usart2_init local 0] end */

    rcu_periph_clock_enable(RCU_USART2);

    gpio_af_set(HOST_TX_B10_GPIO_PORT, GPIO_AF_1, HOST_TX_B10_PIN);
    gpio_mode_set(HOST_TX_B10_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, HOST_TX_B10_PIN);
    gpio_output_options_set(HOST_TX_B10_GPIO_PORT, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, HOST_TX_B10_PIN);

    gpio_af_set(HOST_RX_B11_GPIO_PORT, GPIO_AF_1, HOST_RX_B11_PIN);
    gpio_mode_set(HOST_RX_B11_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, HOST_RX_B11_PIN);
    gpio_output_options_set(HOST_RX_B11_GPIO_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL3, HOST_RX_B11_PIN);

    usart_baudrate_set(USART2, 921600);
    usart_word_length_set(USART2, USART_WL_8BIT);
    usart_parity_config(USART2, USART_PM_NONE);
    usart_stop_bit_set(USART2, USART_STB_1BIT);
    usart_receive_config(USART2, USART_RECEIVE_ENABLE);
    usart_transmit_config(USART2, USART_TRANSMIT_ENABLE);
    usart_oversample_config(USART2, USART_OVSMOD_16);
    usart_sample_bit_config(USART2, USART_OSB_3BIT);
    usart_data_first_config(USART2, USART_MSBF_LSB);
    usart_invert_config(USART2, USART_TXPIN_DISABLE);
    usart_invert_config(USART2, USART_RXPIN_DISABLE);
    usart_invert_config(USART2, USART_DINV_DISABLE);
    usart_enable(USART2);

    /* user code [usart2_init local 1] begin */
    /* 空闲释放 TX 并保持 RX 内部上拉；重新生成代码后仍防总线争用与悬空误触发。 */
    gpio_mode_set(HOST_TX_B10_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, HOST_TX_B10_PIN);
    gpio_output_options_set(HOST_TX_B10_GPIO_PORT, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, HOST_TX_B10_PIN);
    gpio_mode_set(HOST_RX_B11_GPIO_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, HOST_RX_B11_PIN);

    /* user code [usart2_init local 1] end */
}

/*!
    \brief      USART2 deinitialization function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void msd_usart2_deinit(void)
{
    /* user code [usart2_deinit local 0] begin */

    /* user code [usart2_deinit local 0] end */
    usart_deinit(USART2);

    rcu_periph_clock_disable(RCU_USART2);

    /* user code [usart2_deinit local 1] begin */

    /* user code [usart2_deinit local 1] end */
}

/* user code [Public Functions Implementations] begin */

/* user code [Public Functions Implementations] end */

/* user code [Private Functions Implementations] begin */

/* user code [Private Functions Implementations] end */
