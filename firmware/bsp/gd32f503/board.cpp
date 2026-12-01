#include "board.h"
#include "app.hpp"
#include "motor_core.hpp"
#include "comm.hpp"
#include <cmath>
#include <cstring>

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

void startWatchdog()
{
    /* 调试器暂停内核时冻结看门狗，避免单步或断点触发误复位。 */
    dbg_periph_enable(DBG_FWDGT_HOLD);
    rcu_osci_on(RCU_IRC40K);
    while (rcu_osci_stab_wait(RCU_IRC40K) != SUCCESS)
    {
    }
    /* IRC40K 标称 40 kHz，64 分频得 625 Hz，重载值 312 对应约 500 ms 超时。 */
    fwdgt_config(312U, FWDGT_PSC_DIV64);
    fwdgt_enable();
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

    /* APB1 定时器时钟为 252 MHz，TIMER3 经 252 分频得到 1 MHz。 */
    parameter.prescaler = 251U;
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
    if (timer_clock != pwm_config::timer_clock_hz || rcu_clock_freq_get(CK_APB1) != 126000000U ||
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
    /* APB1 定时器时钟为 252 MHz，TIMER4 经 25200 分频得到 10 kHz。 */
    guard.prescaler = 25199U;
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

    /* 先复位两路并在独立模式配置，随后启用注入并行。 */
    rcu_periph_clock_enable(RCU_ADC1);
    adc_deinit(ADC0);
    adc_deinit(ADC1);

    adc_special_function_config(ADC1, ADC_SCAN_MODE, ENABLE);
    adc_data_alignment_config(ADC1, ADC_DATAALIGN_RIGHT);
    adc_resolution_config(ADC1, ADC_RESOLUTION_12B);
    adc_external_trigger_config(ADC1, ADC_INSERTED_CHANNEL, EXTERNAL_TRIGGER_DISABLE);
    adc_external_trigger_config(ADC1, ADC_ROUTINE_CHANNEL, EXTERNAL_TRIGGER_DISABLE);
    adc_channel_length_config(ADC1, ADC_INSERTED_CHANNEL, 2U);
    adc_inserted_channel_config(ADC1, 0U, ADC_CHANNEL_4, ADC_SAMPLETIME_28POINT5);
    /* 第二拍重采 B 以匹配 ADC0 的序列长度和采样时长，闭环读取首拍锁存值。 */
    adc_inserted_channel_config(ADC1, 1U, ADC_CHANNEL_4, ADC_SAMPLETIME_28POINT5);
    adc_latch_data_source_config(ADC1, ADC_LATCH_DATA_0, ADC_INSERTED_CHANNEL, 0U);

    adc_special_function_config(ADC0, ADC_SCAN_MODE, ENABLE);
    adc_data_alignment_config(ADC0, ADC_DATAALIGN_RIGHT);
    adc_resolution_config(ADC0, ADC_RESOLUTION_12B);
    adc_channel_length_config(ADC0, ADC_INSERTED_CHANNEL, 2U);
    adc_inserted_channel_config(ADC0, 0U, ADC_CHANNEL_0, ADC_SAMPLETIME_28POINT5);
    adc_inserted_channel_config(ADC0, 1U, ADC_CHANNEL_5, ADC_SAMPLETIME_28POINT5);
    adc_latch_data_source_config(ADC0, ADC_LATCH_DATA_0, ADC_INSERTED_CHANNEL, 0U);
    adc_latch_data_source_config(ADC0, ADC_LATCH_DATA_1, ADC_INSERTED_CHANNEL, 1U);
    /* 母线沿用 5 kHz 软件触发及原有采样时间，由 ADC0 常规序列独立完成。 */
    adc_channel_length_config(ADC0, ADC_ROUTINE_CHANNEL, 1U);
    adc_routine_channel_config(ADC0, 0U, ADC_CHANNEL_9, ADC_SAMPLETIME_239POINT5);
    adc_latch_data_source_config(ADC0, ADC_LATCH_DATA_3, ADC_ROUTINE_CHANNEL, 0U);
    adc_external_trigger_config(ADC0, ADC_INSERTED_CHANNEL, EXTERNAL_TRIGGER_RISING);
    adc_external_trigger_config(ADC0, ADC_ROUTINE_CHANNEL, EXTERNAL_TRIGGER_DISABLE);
    /* 手册 21.5 要求同步模式置位主 ADC 的 RDMA，即使结果由 CPU 读取。 */
    adc_dma_mode_enable(ADC0, ADC_ROUTINE_CHANNEL);
    adc_sync_mode_config(ADC_DAUL_INSERTED_PARALLEL);
    NVIC_ClearPendingIRQ(ADC0_1_IRQn);
    adc_interrupt_enable(ADC0, ADC_INT_EOIC);
    adc_interrupt_enable(ADC0, ADC_INT_EORC);
    adc_enable(ADC1);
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

void disablePowerOutputs()
{
    TIMER_CCHP0(TIMER0) &= ~TIMER_CCHP0_POEN;
    TIMER_CHBRKCTL(TIMER0) &= ~phase_gate_mask;
    gpio_bit_reset(PWM_EN_E0_GPIO_PORT, PWM_EN_E0_PIN);
}

void stopPower()
{
    disablePowerOutputs();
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
        {
            maximum = compare[phase];
        }
    }
    const auto window = pwm_config::samplingWindow(maximum, offset_ticks);
    if (!window.valid)
    {
        error = 2U;
        return false;
    }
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
    return true;
}

bool wakeDriver(uint32_t offset_ticks, uint32_t& error)
{
    stopPower();
    if (!commitPwm({{0.5f, 0.5f, 0.5f}}, offset_ticks, error))
    {
        return false;
    }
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
    {
        return false;
    }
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
    {
        return false;
    }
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

extern "C"
{
/* TIMER3 由板级代码独立配置，5 kHz 时基暂只执行编码器观测。 */
void TIMER3_IRQHandler(void)
{
    if (timer_interrupt_flag_get(TIMER3, TIMER_INT_FLAG_UP) != RESET)
    {
        timer_interrupt_flag_clear(TIMER3, TIMER_INT_FLAG_UP);
        app_encoder_tick();
    }
}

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
}

SerialDebug serial_debug[2];
namespace
{
constexpr uint32_t rx_size = 1024U;
constexpr uint32_t rx_mask = rx_size - 1U;

struct PortHw
{
    uint32_t usart;
    uint32_t tx_gpio;
    uint32_t tx_pin;
    dma_channel_enum rx_ch;
    dma_channel_enum tx_ch;
    uint32_t rx_req;
    uint32_t tx_req;
    IRQn_Type irqn;
    uint8_t irq_prio;
};

constexpr PortHw port_hw[2] = {
    {USART1, GPIOA, GPIO_PIN_2, DMA_CH2, DMA_CH3, DMA_REQUEST_USART1_RX, DMA_REQUEST_USART1_TX, USART1_IRQn, 3U},
    {USART2, GPIOB, GPIO_PIN_10, DMA_CH0, DMA_CH1, DMA_REQUEST_USART2_RX, DMA_REQUEST_USART2_TX, USART2_IRQn, 2U},
};

struct Port
{
    uint8_t rx[rx_size]{}, tx[128]{};
    volatile uint16_t head{}, tail{}, length{};
    volatile bool busy{};
};
Port ports[2];

/** @brief 发送期间使用推挽输出，空闲时切回开漏，由上拉维持高电平。 */
void transmitGate(unsigned port, bool active)
{
    const auto &hw = port_hw[port];
    gpio_output_options_set(hw.tx_gpio, active ? GPIO_OTYPE_PP : GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, hw.tx_pin);
}

/** @brief 初始化指定串口的 DMA 收发通道（RX 循环缓冲 + TX 单次发送）。 */
void initPortDma(unsigned n)
{
    const auto &hw = port_hw[n];
    auto &p = ports[n];
    dma_deinit(DMA0, hw.rx_ch);
    dma_deinit(DMA0, hw.tx_ch);

    dma_parameter_struct config;
    dma_struct_para_init(&config);
    config.periph_addr = reinterpret_cast<uint32_t>(&USART_DATA(hw.usart));
    config.periph_width = DMA_PERIPHERAL_WIDTH_8BIT;
    config.memory_width = DMA_MEMORY_WIDTH_8BIT;
    config.memory_inc = DMA_MEMORY_INCREASE_ENABLE;
    config.request = hw.rx_req;
    config.memory_addr = reinterpret_cast<uint32_t>(p.rx);
    config.number = rx_size;
    config.direction = DMA_PERIPHERAL_TO_MEMORY;
    config.circular_mode = DMA_CIRCULAR_MODE_ENABLE;
    dma_init(DMA0, hw.rx_ch, &config);

    config.request = hw.tx_req;
    config.memory_addr = reinterpret_cast<uint32_t>(p.tx);
    config.number = 0U;
    config.direction = DMA_MEMORY_TO_PERIPHERAL;
    config.circular_mode = DMA_CIRCULAR_MODE_DISABLE;
    dma_init(DMA0, hw.tx_ch, &config);
    usart_dma_transmit_config(hw.usart, USART_DENT_ENABLE);
}

/** @brief 同步指定串口的 DMA 循环接收写入位置，溢出时移过最旧的未读数据。 */
void syncPortRx(unsigned n)
{
    const auto &hw = port_hw[n];
    auto &p = ports[n];
    auto &debug = serial_debug[n];
    uint32_t remaining = dma_transfer_number_get(DMA0, hw.rx_ch);
    const bool wrapped = dma_flag_get(DMA0, hw.rx_ch, DMA_FLAG_FTF) == SET;
    if (wrapped)
    {
        /** @note 重新读取计数，涵盖首次读取与完成标志置位之间发生的回卷。 */
        remaining = dma_transfer_number_get(DMA0, hw.rx_ch);
        dma_flag_clear(DMA0, hw.rx_ch, DMA_FLAG_FTF);
    }
    const uint32_t head = (rx_size - remaining) & rx_mask;
    const uint32_t distance = rx_size + head - p.head;
    const uint32_t received = wrapped ? distance : (distance & rx_mask);
    const uint32_t pending = ((rx_size + p.head - p.tail) & rx_mask) + received;
    if (pending > rx_mask)
    {
        const uint32_t dropped = pending - rx_mask;
        p.tail = (p.tail + dropped) & rx_mask;
        debug.rx_overflow += dropped;
    }
    debug.rx_bytes += received;
    __DMB();
    p.head = head;
}

/** @brief 统一处理 USART1 / USART2 的空闲、接收错误和发送完成中断。 */
void handleDmaUsartIrq(unsigned n)
{
    const auto &hw = port_hw[n];
    const uint32_t flags = USART_STAT0(hw.usart);
    const uint32_t errors = flags & (USART_STAT0_ORERR | USART_STAT0_FERR | USART_STAT0_NERR);
    if (errors || (flags & USART_STAT0_IDLEF))
    {
        /** @note 读取 STAT0 后读取 DATA，清除空闲及接收错误标志。 */
        (void)USART_DATA(hw.usart);
    }
    if (errors)
    {
        ++serial_debug[n].rx_errors;
    }
    if (flags & USART_STAT0_IDLEF)
    {
        syncPortRx(n);
    }
    if ((USART_CTL0(hw.usart) & USART_CTL0_TCIE) && (USART_STAT0(hw.usart) & USART_STAT0_TC))
    {
        usart_interrupt_disable(hw.usart, USART_INT_TC);
        dma_channel_disable(DMA0, hw.tx_ch);
        transmitGate(n, false);
        ports[n].busy = false;
        ++serial_debug[n].tx_done;
    }
}

/** @brief 从接收队列取出一个字节。 */
bool readBufferedByte(Port &p, uint8_t *byte)
{
    if (p.tail == p.head)
    {
        return false;
    }
    *byte = p.rx[p.tail];
    __DMB();
    p.tail = (p.tail + 1U) & rx_mask;
    return true;
}
} // namespace

extern "C" void USART1_IRQHandler()
{
    handleDmaUsartIrq(0U);
}

extern "C" void USART2_IRQHandler()
{
    handleDmaUsartIrq(1U);
}

extern "C" void serial_port_init()
{
    rcu_periph_clock_enable(RCU_DMA0);
    rcu_periph_clock_enable(RCU_DMAMUX);

    for (unsigned n = 0U; n < 2U; ++n)
    {
        const auto &hw = port_hw[n];
        transmitGate(n, false);
        usart_interrupt_disable(hw.usart, USART_INT_RBNE);
        initPortDma(n);
        if (serial_config::receiveEnabled(n))
        {
            dma_channel_enable(DMA0, hw.rx_ch);
            usart_dma_receive_config(hw.usart, USART_DENR_ENABLE);
            usart_receive_config(hw.usart, USART_RECEIVE_ENABLE);
            usart_interrupt_enable(hw.usart, USART_INT_IDLE);
            usart_interrupt_enable(hw.usart, USART_INT_ERR);
        }
        else
        {
            usart_interrupt_disable(hw.usart, USART_INT_IDLE);
            usart_interrupt_disable(hw.usart, USART_INT_ERR);
            usart_dma_receive_config(hw.usart, USART_DENR_DISABLE);
            usart_receive_config(hw.usart, USART_RECEIVE_DISABLE);
        }
        nvic_irq_enable(hw.irqn, hw.irq_prio, 0U);
    }
}

extern "C" bool serial_port_read(unsigned n, uint8_t *byte)
{
    if (n >= 2U || !serial_config::receiveEnabled(n))
    {
        return false;
    }
    auto &p = ports[n];
    /** @note 同步和取字节期间防止空闲中断更新队列的读写位置。 */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    syncPortRx(n);
    const bool received = readBufferedByte(p, byte);
    __set_PRIMASK(mask);
    return received;
}

extern "C" bool serial_port_busy(unsigned n)
{
    return n < 2U && ports[n].busy;
}

extern "C" bool serial_port_send(unsigned n, const uint8_t *data, uint16_t length)
{
    if (n >= 2U)
    {
        return false;
    }
    const auto &hw = port_hw[n];
    auto &p = ports[n];
    if (length == 0U || length > 128U || p.busy)
    {
        ++serial_debug[n].tx_busy;
        return false;
    }
    std::memcpy(p.tx, data, length);
    p.length = length;
    p.busy = true;
    transmitGate(n, true);
    usart_flag_clear(hw.usart, USART_FLAG_TC);
    dma_flag_clear(DMA0, hw.tx_ch, DMA_FLAG_GIF);
    dma_transfer_number_config(DMA0, hw.tx_ch, length);
    __DMB();
    dma_channel_enable(DMA0, hw.tx_ch);
    usart_interrupt_enable(hw.usart, USART_INT_TC);
    ++serial_debug[n].tx_frames;
    return true;
}
