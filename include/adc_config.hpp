#pragma once

#include "current_sense.hpp"
#include "control_config.hpp"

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
}
