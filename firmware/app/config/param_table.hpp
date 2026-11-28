#pragma once

/**
 * @file param_table.hpp
 * @brief 单轴核心参数的统一描述表，供 RTT 调试协议与 55AA 兼容协议共享同一份地址、指针与上下限。
 */

#include "axis.hpp"
#include <stdint.h>

namespace param_table
{
struct Entry
{
    uint16_t id{};
    float* plain{};
    volatile float* shared{};
    float min_val{};
    float max_val{};
    float legacy_scale{}; ///< 55AA 协议整数换算倍率；0 表示仅调试协议可见。

    bool valid() const
    {
        return plain != nullptr || shared != nullptr;
    }

    float read() const
    {
        return plain != nullptr ? *plain : *shared;
    }

    void write(float value) const
    {
        if (plain != nullptr)
        {
            *plain = value;
        }
        else
        {
            *shared = value;
        }
    }
};

/** @brief 按参数 ID 查找对应的 Axis 字段与合法范围；未命中返回无效项。 */
inline Entry find(Axis& axis, uint16_t id)
{
    const Entry table[] = {
        {0x20U, nullptr, &axis.config.curr_lim_a, 0.0f,
         static_cast<float>(Axis::max_curr_lim_ma) * 0.001f, 1000.0f},
        {0x22U, nullptr, &axis.config.vel_lim_rad_s, 0.0f,
         static_cast<float>(Axis::max_vel_lim_rad_s), 1.0f},
        {0x40U, nullptr, &axis.controller.cfg.pos_gain, 0.0f, 327.67f, 100.0f},
        {0x41U, nullptr, &axis.controller.cfg.vel_gain, 0.0f, 0.032767f, 1000000.0f},
        {0x42U, nullptr, &axis.controller.cfg.vel_i_gain, 0.0f, 3.2767f, 10000.0f},
        {0x50U, &axis.foc.cfg.kp, nullptr, 0.0f, 0.1f, 0.0f},
        {0x51U, &axis.foc.cfg.ki, nullptr, 0.0f, 600.0f, 0.0f},
        {0x52U, nullptr, &axis.config.vel_ramp_rate_rad_s2, 0.0f, 1000000.0f, 0.0f},
        {0x53U, nullptr, &axis.config.vel_lim_rad_s, 0.01f, 1800.0f, 0.0f},
        {0x54U, &axis.trajectory_.config().acc_lim_rad_s2, nullptr, 0.01f, 1000000.0f, 0.0f},
        {0x55U, &axis.trajectory_.config().acc_lim_rad_s2, nullptr, 0.01f, 1000000.0f, 0.0f},
    };
    for (const auto& entry : table)
    {
        if (entry.id == id)
        {
            return entry;
        }
    }
    return {};
}

/** @brief 统一查表读写浮点参数；写入时严格校验上下限，越界直接拒绝。 */
inline bool access(Axis& axis, uint16_t id, float& value, bool write)
{
    const Entry entry = find(axis, id);
    if (!entry.valid())
    {
        return false;
    }
    if (write)
    {
        if (value < entry.min_val || value > entry.max_val)
        {
            return false;
        }
        entry.write(value);
        if (id == 0x54U || id == 0x55U)
        {
            /* S 曲线加减速共用上限，修改后重新建立规划参数。 */
            axis.trajectory_.initialize(axis.trajectory_.config());
        }
    }
    value = entry.read();
    return true;
}
} // namespace param_table
