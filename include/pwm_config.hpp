#pragma once

#include "adc_config.hpp"
#include <stdint.h>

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
