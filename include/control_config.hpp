#pragma once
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
}
