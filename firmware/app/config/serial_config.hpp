#pragma once

namespace serial_config
{
/* 启用 G474 主控口接收，运动和参数命令沿用 G491 协议。 */
// inline constexpr bool host_rx_enabled = true;
inline constexpr bool host_rx_enabled = false;

constexpr bool receiveEnabled(unsigned port)
{
    return port == 0U || (port == 1U && host_rx_enabled);
}
} // namespace serial_config
