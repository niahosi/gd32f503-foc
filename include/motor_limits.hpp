#pragma once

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
}
