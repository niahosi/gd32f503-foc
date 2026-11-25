#include "board.h"
#include "motor_config.hpp"
#include <cmath>

namespace
{
constexpr uint32_t phase_gate_mask =
    TIMER_CHBRKCTL_CHPOEN0 | TIMER_CHBRKCTL_CHPOEN1 | TIMER_CHBRKCTL_CHPOEN2;
constexpr uint32_t phase_enable_mask = TIMER_CHCTL2_CH0EN | TIMER_CHCTL2_CH1EN | TIMER_CHCTL2_CH2EN;

void enablePhaseGates()
{
    /* F503 比传统 MOE 多一层逐通道主输出门控，官方 PWM 例程逐路开启。 */
    timer_channel_primary_output_config(TIMER0, TIMER_CH_0, ENABLE);
    timer_channel_primary_output_config(TIMER0, TIMER_CH_1, ENABLE);
    timer_channel_primary_output_config(TIMER0, TIMER_CH_2, ENABLE);
}
} // namespace

namespace board
{
void init()
{
    /* GPIO、ADC、定时器和串口已由生成代码初始化；外设观测期间保持驱动关断。 */
    stopPower();
    timer_disable(TIMER0);
}

void setRunLed(bool on)
{
    /* LED 经电阻连接 3.3 V，低电平点亮。 */
    gpio_bit_write(RUNLED_B8_GPIO_PORT, RUNLED_B8_PIN, on ? RESET : SET);
}

bool driverFault()
{
    /* nSLEEP 保持低时该值仅反映引脚电平，不代表运行中的故障诊断。 */
    return gpio_input_bit_get(FAULT_N_B15_GPIO_PORT, FAULT_N_B15_PIN) == RESET;
}

uint16_t encoderCount()
{
    return static_cast<uint16_t>(timer_counter_read(TIMER2));
}

void startEncoderObservation(uint32_t update_hz)
{
    /* 调试暂停时停止编码器计数和观测时基，避免恢复后按一个周期处理长时间位移。 */
    dbg_periph_enable(DBG_TIMER2_HOLD);
    dbg_periph_enable(DBG_TIMER3_HOLD);

    rcu_periph_clock_enable(RCU_TIMER3);
    timer_deinit(TIMER3);
    timer_parameter_struct parameter;
    timer_struct_para_init(&parameter);

    /* 当前 GDC 配置 APB1=63 MHz，TIMER3 使用 126 MHz；先分到 1 MHz 再产生 5 kHz。 */
    const uint32_t apb1_clock = rcu_clock_freq_get(CK_APB1);
    const uint32_t ahb_clock = rcu_clock_freq_get(CK_AHB);
    const uint32_t timer_clock = apb1_clock == ahb_clock ? apb1_clock : 2U * apb1_clock;
    parameter.prescaler = timer_clock / 1000000U - 1U;
    parameter.period = 1000000U / update_hz - 1U;
    timer_init(TIMER3, &parameter);
    timer_interrupt_flag_clear(TIMER3, TIMER_INT_FLAG_UP);
    NVIC_ClearPendingIRQ(TIMER3_IRQn);
    timer_interrupt_enable(TIMER3, TIMER_INT_UP);

    /* 优先级沿用 O30i 的安排：电流采样 0、外环/观测 1、Z 相 2。 */
    nvic_irq_enable(TIMER3_IRQn, 1U, 0U);
    timer_enable(TIMER2);
    timer_enable(TIMER3);
}

bool startSynchronizedSampling()
{
    init();
    const uint32_t apb2_clock = rcu_clock_freq_get(CK_APB2);
    const uint32_t ahb_clock = rcu_clock_freq_get(CK_AHB);
    const uint32_t timer_clock = apb2_clock == ahb_clock ? apb2_clock : 2U * apb2_clock;
    if (timer_clock != pwm_config::timer_clock_hz ||
        TIMER_CAR(TIMER0) != pwm_config::period_ticks || TIMER_PSC(TIMER0) != 0U ||
        (TIMER_CTL0(TIMER0) & TIMER_CTL0_CAM) != TIMER_COUNTER_CENTER_BOTH)
    {
        return false;
    }
    /* 记录观测处理耗时；不复位其他模块可能已使用的计数器。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    /* TIMER0 只运行内部比较信号，POEN 保持关闭。停止之前独立 ADC 时基。 */
    rcu_periph_clock_enable(RCU_TIMER4);
    timer_disable(TIMER4);
    rcu_periph_clock_enable(RCU_TRIGSEL);
    dbg_periph_enable(DBG_TIMER0_HOLD);
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_0, pwm_config::neutral_compare_ticks);
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_1, pwm_config::neutral_compare_ticks);
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_2, pwm_config::neutral_compare_ticks);

    timer_oc_parameter_struct trigger;
    timer_channel_output_struct_para_init(&trigger);
    trigger.outputstate = TIMER_CCX_DISABLE;
    trigger.outputnstate = TIMER_CCXN_DISABLE;
    timer_channel_output_config(TIMER0, TIMER_CH_3, &trigger);
    /* PWM1 的内部准备信号上数匹配时升高，下数匹配时降低；仅上升沿触发 ADC。 */
    timer_channel_output_mode_config(TIMER0, TIMER_CH_3, TIMER_OC_MODE_PWM1);
    timer_channel_output_pulse_value_config(TIMER0, TIMER_CH_3, pwm_config::sample_trigger_ticks);
    timer_channel_output_shadow_config(TIMER0, TIMER_CH_3, TIMER_OC_SHADOW_ENABLE);
    timer_output_match_pulse_select(TIMER0, TIMER_CH_3, TIMER_PULSE_OUTPUT_NORMAL);
    timer_counter_value_config(TIMER0, 0U);
    /* 与 G491 的 RCR=1 一致：先装入重复计数器，强制更新使影子值只在周期底部生效。 */
    timer_repetition_value_config(TIMER0, 1U);
    timer_event_software_generate(TIMER0, TIMER_EVENT_SRC_UPG);
    timer_master_output_trigger_source_select(TIMER0, TIMER_TRI_OUT_SRC_O3CPRE);
    trigsel_init(TRIGSEL_OUTPUT_ADC0_INSTRG, TRIGSEL_INPUT_TIMER0_TRGO);

    /* TIMER4 超时后输出内部高电平，直接走 TIMER0 刹车链；调试暂停时仍运行。 */
    dbg_periph_disable(DBG_TIMER4_HOLD);
    timer_deinit(TIMER4);
    timer_parameter_struct guard;
    timer_struct_para_init(&guard);
    const uint32_t pclk1 = rcu_clock_freq_get(CK_APB1);
    guard.prescaler = (pclk1 == ahb_clock ? pclk1 : 2U * pclk1) / 10000U - 1U;
    guard.period = 11U;
    timer_init(TIMER4, &guard);
    timer_single_pulse_mode_config(TIMER4, TIMER_SP_MODE_SINGLE);
    timer_channel_output_config(TIMER4, TIMER_CH_0, &trigger);
    timer_channel_output_mode_config(TIMER4, TIMER_CH_0, TIMER_OC_MODE_PWM1);
    timer_channel_output_pulse_value_config(TIMER4, TIMER_CH_0, 10U);
    timer_master_output_trigger_source_select(TIMER4, TIMER_TRI_OUT_SRC_O0CPRE);
    trigsel_init(TRIGSEL_OUTPUT_TIMER0_BRKIN, TRIGSEL_INPUT_TIMER4_TRGO);
    timer_break_parameter_struct brake;
    timer_break_struct_para_init(&brake);
    brake.breakstate = TIMER_BREAK_ENABLE;
    brake.breakpolarity = TIMER_BREAK_POLARITY_HIGH;
    brake.breakfilter = 0U;
    brake.outputautostate = TIMER_OUTAUTO_DISABLE;
    brake.ideloffstate = TIMER_IOS_STATE_ENABLE;
    timer_break_config(TIMER0, &brake);
    timer_channel_break_control_config(TIMER0, TIMER_CH_0, ENABLE);
    timer_channel_break_control_config(TIMER0, TIMER_CH_1, ENABLE);
    timer_channel_break_control_config(TIMER0, TIMER_CH_2, ENABLE);
    timer_break_external_source_config(TIMER0, TIMER_BRKIN0, ENABLE);
    timer_break_external_polarity_config(TIMER0, TIMER_BRKIN0, TIMER_BRKIN_POLARITY_LOW);

    /* F503 每条序列只有一个数据寄存器；三相必须分别锁存，不能连读 IDATA 三次。 */
    adc_disable(ADC0);
    /* A/B 优先采样用于闭环，末位 C 只保留观测；板级覆盖生成配置。 */
    adc_inserted_channel_config(ADC0, 0U, ADC_CHANNEL_0, ADC_SAMPLETIME_55POINT5);
    adc_inserted_channel_config(ADC0, 1U, ADC_CHANNEL_4, ADC_SAMPLETIME_55POINT5);
    adc_inserted_channel_config(ADC0, 2U, ADC_CHANNEL_5, ADC_SAMPLETIME_55POINT5);
    adc_latch_data_source_config(ADC0, ADC_LATCH_DATA_0, ADC_INSERTED_CHANNEL, 0U);
    adc_latch_data_source_config(ADC0, ADC_LATCH_DATA_1, ADC_INSERTED_CHANNEL, 1U);
    adc_latch_data_source_config(ADC0, ADC_LATCH_DATA_2, ADC_INSERTED_CHANNEL, 2U);
    adc_latch_data_source_config(ADC0, ADC_LATCH_DATA_3, ADC_ROUTINE_CHANNEL, 0U);
    adc_special_function_config(ADC0, ADC_CONTINUOUS_MODE, DISABLE);
    adc_special_function_config(ADC0, ADC_INSERTED_CHANNEL_AUTO, DISABLE);
    adc_external_trigger_config(ADC0, ADC_INSERTED_CHANNEL, EXTERNAL_TRIGGER_RISING);
    adc_external_trigger_config(ADC0, ADC_ROUTINE_CHANNEL, EXTERNAL_TRIGGER_DISABLE);
    adc_flag_clear(ADC0, ADC_FLAG_EORC | ADC_FLAG_EOIC | ADC_FLAG_STRC | ADC_FLAG_STIC);
    NVIC_ClearPendingIRQ(ADC0_1_IRQn);
    adc_interrupt_enable(ADC0, ADC_INT_EOIC);
    adc_interrupt_enable(ADC0, ADC_INT_EORC);
    adc_enable(ADC0);
    /* 数据表要求启动等待至少 1 μs；252 MHz 下 1024 个 NOP 已超过 4 μs。 */
    for (uint32_t delay = 0; delay < 1024U; ++delay)
    {
        __NOP();
    }
    requestVbusSample();
    timer_enable(TIMER0);
    return true;
}

void requestVbusSample()
{
    /* 独立常规序列可被高优先级的三相插入序列打断；不在中断中等待完成。 */
    adc_software_trigger_enable(ADC0, ADC_ROUTINE_CHANNEL);
}

bool outputsDisabled()
{
    return (TIMER_CCHP0(TIMER0) & TIMER_CCHP0_POEN) == 0U &&
           gpio_output_bit_get(PWM_EN_E0_GPIO_PORT, PWM_EN_E0_PIN) == RESET &&
           gpio_output_bit_get(SLEEP_EN_B14_GPIO_PORT, SLEEP_EN_B14_PIN) == RESET;
}

AdcSample readAdcSample()
{
    return {{adc_latch_data_read(ADC0, ADC_LATCH_DATA_0),
             adc_latch_data_read(ADC0, ADC_LATCH_DATA_1),
             adc_latch_data_read(ADC0, ADC_LATCH_DATA_2)},
            adc_latch_data_read(ADC0, ADC_LATCH_DATA_3)};
}

void stopPower()
{
    /* 先切断主输出和 EN，再休眠；保持采样定时器运行以便诊断。 */
    TIMER_CCHP0(TIMER0) &= ~TIMER_CCHP0_POEN;
    TIMER_CHBRKCTL(TIMER0) &= ~phase_gate_mask;
    gpio_bit_reset(PWM_EN_E0_GPIO_PORT, PWM_EN_E0_PIN);
    gpio_bit_reset(SLEEP_EN_B14_GPIO_PORT, SLEEP_EN_B14_PIN);
}

bool powerActive()
{
    return (TIMER_CCHP0(TIMER0) & TIMER_CCHP0_POEN) != 0U &&
           (TIMER_CHBRKCTL(TIMER0) & phase_gate_mask) == phase_gate_mask &&
           (TIMER_CHCTL2(TIMER0) & phase_enable_mask) == phase_enable_mask &&
           gpio_output_bit_get(PWM_EN_E0_GPIO_PORT, PWM_EN_E0_PIN) != RESET &&
           gpio_output_bit_get(SLEEP_EN_B14_GPIO_PORT, SLEEP_EN_B14_PIN) != RESET;
}

bool commitPwm(const PwmDuty& duty, uint32_t offset_ticks, uint32_t& error)
{
    error = 0U;
    uint32_t compare[3], maximum = 0U;
    for (uint32_t phase = 0; phase < 3U; ++phase)
    {
        if (!std::isfinite(duty.phase[phase]) || duty.phase[phase] < 0.0f ||
            duty.phase[phase] > 1.0f)
        {
            error = 1U;
            return false;
        }
        compare[phase] = static_cast<uint32_t>(duty.phase[phase] * pwm_config::period_ticks);
        if (compare[phase] > maximum)
            maximum = compare[phase];
    }
    const auto window = pwm_config::samplingWindow(maximum, offset_ticks);
    if (window.valid)
    {
        /* 转换与窗口计算在前；最终检查紧贴寄存器写入，避免检查后被中断拖过更新点。 */
        const uint32_t interrupt_mask = __get_PRIMASK();
        __disable_irq();
        const bool down = (TIMER_CTL0(TIMER0) & TIMER_CTL0_DIR) != 0U;
        const uint32_t counter = TIMER_CNT(TIMER0);
        if ((TIMER_CCHP0(TIMER0) & TIMER_CCHP0_POEN) != 0U &&
            pwm_config::ticksToBottom(counter, down) < pwm_config::commit_guard_ticks)
        {
            __set_PRIMASK(interrupt_mask);
            error = 3U;
            return false;
        }
        /* 直接成组写影子寄存器；保持底部更新和三相、触发点同步生效。 */
        TIMER_CTL0(TIMER0) |= TIMER_CTL0_UPDIS;
        TIMER_CH0CV(TIMER0) = compare[0];
        TIMER_CH1CV(TIMER0) = compare[1];
        TIMER_CH2CV(TIMER0) = compare[2];
        TIMER_CH3CV(TIMER0) = window.trigger_ticks;
        TIMER_CTL0(TIMER0) &= ~TIMER_CTL0_UPDIS;
        __DSB();
        __set_PRIMASK(interrupt_mask);
    }
    if (!window.valid)
    {
        error = 2U;
        return false;
    }
    return true;
}

bool wakeDriver(uint32_t offset_ticks, uint32_t& error)
{
    stopPower();
    if (!commitPwm({{0.5f, 0.5f, 0.5f}}, offset_ticks, error))
        return false;
    gpio_bit_set(SLEEP_EN_B14_GPIO_PORT, SLEEP_EN_B14_PIN);
    return true;
}

static void startGuard(uint32_t duration_ms)
{
    timer_disable(TIMER4);
    TIMER_CAR(TIMER4) = duration_ms * 10U + 1U;
    TIMER_CH0CV(TIMER4) = duration_ms * 10U;
    timer_counter_value_config(TIMER4, 0U);
    timer_event_software_generate(TIMER4, TIMER_EVENT_SRC_UPG);
    timer_flag_clear(TIMER0, TIMER_FLAG_BRK);
    timer_enable(TIMER4);
}

bool enablePower(uint32_t duration_ms)
{
    if (duration_ms == 0U || duration_ms > 500U || driverFault() ||
        gpio_output_bit_get(SLEEP_EN_B14_GPIO_PORT, SLEEP_EN_B14_PIN) == RESET)
        return false;
    startGuard(duration_ms);
    enablePhaseGates();
    timer_primary_output_config(TIMER0, ENABLE);
    gpio_bit_set(PWM_EN_E0_GPIO_PORT, PWM_EN_E0_PIN);
    return powerActive();
}

bool feedPowerGuard()
{
    /* 只允许健康运行时清计数；不清刹车标志、不重启已停定时器、不重开 POEN。 */
    if (!powerActive() || (TIMER_CTL0(TIMER4) & TIMER_CTL0_CEN) == 0U ||
        timer_flag_get(TIMER0, TIMER_FLAG_BRK) != RESET)
        return false;
    TIMER_CNT(TIMER4) = 0U;
    return powerActive() && timer_flag_get(TIMER0, TIMER_FLAG_BRK) == RESET;
}

bool testHardwareStop()
{
    /* 只在启动时、EN 与 nSLEEP 为低的条件下自测真实刹车链，禁止软件清 POEN 冒充通过。 */
    stopPower();
    timer_disable(TIMER0);
    startGuard(1U);
    enablePhaseGates();
    timer_primary_output_config(TIMER0, ENABLE);
    for (uint32_t wait = 0; wait < 2000000U && (TIMER_CCHP0(TIMER0) & TIMER_CCHP0_POEN) != 0U;
         ++wait)
    {
        __NOP();
    }
    const bool passed = (TIMER_CCHP0(TIMER0) & TIMER_CCHP0_POEN) == 0U &&
                        timer_flag_get(TIMER0, TIMER_FLAG_BRK) != RESET;
    stopPower();
    timer_disable(TIMER4);
    timer_enable(TIMER0);
    return passed;
}

} // namespace board
