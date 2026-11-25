#pragma once

/**
 * @file motor_config.hpp
 * @brief 单轴控制频率、保护限幅、ADC 采样参数与 PWM 同步采样窗口配置。
 */

#include "current_sense.hpp"
#include <stdint.h>

namespace control_config
{
/* PWM、同步 ADC 和 FOC 使用同一个周期，避免修改频率后积分和角度仍按旧周期计算。 */
inline constexpr uint32_t frequency_hz = 30000U;
inline constexpr uint32_t ticks_per_ms = frequency_hz / 1000U;
inline constexpr float period_s = 1.0f / frequency_hz;
inline constexpr uint32_t guard_feed_samples = ticks_per_ms;
static_assert(frequency_hz % 5000U == 0U, "控制频率必须整除编码器校准的 5 kHz 时基");
static_assert(frequency_hz % 1000U == 0U, "控制频率必须能整除毫秒时基");
} // namespace control_config

namespace motor_limits
{
/* 电压不使用固定小幅值上限，由母线、调制范围和 ADC 窗口共同限制。 */
inline constexpr float modulation_max = 0.90f;
inline constexpr float current_reference_max_a = 1.0f;
/* 原理图采样理论范围约 ±1.45 A，留出电流镜和 ADC 端点裕量。不是电机连续额定电流。 */
inline constexpr float phase_trip_a = 1.30f;
/* MP6543H 工作上限 22 V；这里只定义输入保护范围，不改变电机额定 12 V。 */
inline constexpr float bus_min_v = 6.0f;
inline constexpr float bus_max_v = 20.0f;
} // namespace motor_limits

namespace adc_config
{
/* LH16U-RCB-V1.4 第 4～8 页：SO 输出上下各 9.1 kΩ，母线上 15 kΩ、下 1 kΩ。
 * MP6543H 手册式 (1)：VSOUT = VREF + (RREF × ILOAD) / 4000。
 * 这里的 RREF 是上下电阻并联值 4.55 kΩ，不能套用 G491 的 3.6 kΩ。 */
inline constexpr CurrentSense::Config hardware{
    3.3f, 4000.0f, 9100.0f, 9100.0f, 15000.0f, 1000.0f,
    12U * control_config::ticks_per_ms, 1024U,
};

/* 30 kHz 同步采样；建立期 360 拍为 12 ms，平均 1024 拍约 34.13 ms。 */
inline constexpr uint32_t sample_hz = control_config::frequency_hz;
} // namespace adc_config

namespace pwm_config
{
inline constexpr uint32_t timer_clock_hz = 252000000U;
inline constexpr uint32_t frequency_hz = adc_config::sample_hz;
inline constexpr uint32_t period_ticks = timer_clock_hz / (2U * frequency_hz);
inline constexpr uint32_t neutral_compare_ticks = period_ticks / 2U;
/* 1 μs 用于转换结束后的窗口裕量与提交期限，不是可调的采样点偏移。 */
inline constexpr uint32_t sample_guard_ticks = timer_clock_hz / 1000000U;
/* 提交裕量独立于 ADC 窗口，最终在四路影子寄存器写入前检查。 */
inline constexpr uint32_t commit_guard_ticks = 3U * sample_guard_ticks;
/* G491：170 MHz 下偏移 200、末端保留 50；按时间等效换算到 F503 252 MHz。 */
inline constexpr uint32_t default_sample_offset_ticks =
    (200ULL * timer_clock_hz + 85000000ULL) / 170000000ULL;
inline constexpr uint32_t sample_end_margin_ticks =
    (50ULL * timer_clock_hz + 85000000ULL) / 170000000ULL;
inline constexpr uint32_t sample_trigger_ticks =
    neutral_compare_ticks + default_sample_offset_ticks;

/* 三相依次转换共 204 个 ADC 时钟；按当前 42 MHz ADC 时钟换算为定时器计数。 */
inline constexpr uint32_t current_conversion_ticks = 204U * (timer_clock_hz / 42000000U);
inline constexpr uint32_t available_window_ticks =
    2U * period_ticks - neutral_compare_ticks - sample_trigger_ticks;
static_assert(timer_clock_hz % (2U * frequency_hz) == 0U, "PWM 频率必须整除定时器时钟");
static_assert(sample_trigger_ticks < period_ticks, "触发点必须位于上数半周期内");
static_assert(current_conversion_ticks < available_window_ticks, "三相转换必须落在预留窗口内");

struct SamplingWindow
{
    uint32_t trigger_ticks;
    uint32_t available_ticks;
    bool clamped;
    bool valid;
};

constexpr SamplingWindow samplingWindow(uint32_t maximum, uint32_t offset)
{
    const uint32_t ceiling = period_ticks - sample_end_margin_ticks;
    const uint64_t desired = static_cast<uint64_t>(maximum) + offset;
    const uint32_t point = desired > ceiling ? ceiling : static_cast<uint32_t>(desired);
    if (maximum > period_ticks || offset > period_ticks)
        return {point, 0U, desired > ceiling, false};
    const uint32_t available = 2U * period_ticks - maximum - point;
    return {point, available, desired > ceiling,
            point >= maximum && available >= current_conversion_ticks + sample_guard_ticks};
}

constexpr uint32_t ticksToBottom(uint32_t counter, bool counting_down)
{
    return counter > period_ticks ? 0U : (counting_down ? counter : 2U * period_ticks - counter);
}

constexpr float maximumDuty(uint32_t offset)
{
    if (offset > period_ticks || offset >= period_ticks - sample_end_margin_ticks)
        return 0.0f;
    const uint32_t reserved = offset + current_conversion_ticks + sample_guard_ticks;
    if (reserved >= 2U * period_ticks)
        return 0.0f;
    const uint32_t by_window = (2U * period_ticks - reserved) / 2U;
    const uint32_t by_trigger = period_ticks - sample_end_margin_ticks - offset;
    const uint32_t limit = by_window < by_trigger ? by_window : by_trigger;
    /* 留一计数消除浮点到比较寄存器的舍入边界；偏移使中性占空比也不可用时拒绝。 */
    return limit > neutral_compare_ticks ? static_cast<float>(limit - 1U) / period_ticks : 0.0f;
}
} // namespace pwm_config
