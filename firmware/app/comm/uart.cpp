#include "app.h"
#include "axis.hpp"
#include "boot_memory_map.h"
#include "boot_protocol_defs.h"
#include "device_config.h"
#include "legacy_protocol.hpp"
#include "platform_api.hpp"
#include "serial_config.hpp"
#include "serial_transport.hpp"
#include <cstring>

LegacyProtocol legacy_protocol{axis};
namespace
{
FrameDecoder decoders[2];
uint8_t device_id{};
bool bootRequest(const uint8_t *f, uint16_t size)
{
    if (size != 14U || f[0] != 0x1A || f[1] != 0x7E || f[2] != 14 || f[3] != 1 || (f[4] != device_id && f[4] != 0xFF) ||
        f[5] != 0x80 || f[6] != 0 || f[7] != 1 || f[8] != 0xFE || f[9] != 0xAA || f[10] != 0x55 || f[12] != 14 ||
        f[13] != 13)
    {
        return false;
    }
    uint8_t sum = 0;
    for (unsigned i = 2; i < 11; ++i)
    {
        sum += f[i];
    }
    return sum == f[11];
}
} // namespace
extern "C" void app_prepare_flash();
extern "C" void app_finish_flash();
void platform_delay_ms(uint32_t duration)
{
    const uint32_t start = app_uptime_ms;
    while (app_uptime_ms - start < duration)
    {
    }
}
void serial_init()
{
    device_id = device_id_read();
    legacy_protocol.reset({
        device_id,
        3U,
        80U,
        60U,
        Axis::max_curr_lim_ma,
        Axis::default_oc_time_ms,
        Axis::max_vel_lim_rad_s,
    });
    serial_port_init();
}
void serial_process()
{
    for (unsigned port = 0; port < 2; ++port)
    {
        if (!serial_config::receiveEnabled(port))
        {
            continue;
        }
        uint8_t byte;
        for (unsigned count = 0; count < 256U && serial_port_read(port, &byte); ++count)
        {
            if (!decoders[port].push(byte, app_uptime_ms))
            {
                continue;
            }
            const auto *frame = decoders[port].frame;
            const auto length = decoders[port].expected;
            ++uart_debug.rx_count;
            uart_debug.rx_bytes += length;
            uart_debug.rx_ms = app_uptime_ms;
            uart_debug.rx_len = length;
            for (unsigned i = 0; i < length; ++i)
            {
                uart_debug.rx[i] = frame[i];
            }
            uint8_t response[128];
            uint16_t size = 0;
            // RTT 测试持有控制权时，丢弃串口请求，防止两个控制端覆盖目标或切入 Boot。
            if (rtt_debug_owns_control())
            {
                continue;
            }
            const bool boot = bootRequest(frame, length);
            if (boot)
            {
                app_prepare_flash();
                std::memcpy(response, frame, 14U);
                response[3] = 0x81;
                response[4] = device_id;
                response[11] = 0;
                for (unsigned i = 2; i < 11; ++i)
                {
                    response[11] += response[i];
                }
                size = 14;
            }
            else if (frame[0] == 0x55)
            {
                size = legacy_protocol.process(frame, length, response);
            }
            if (size == 0U)
            {
                continue;
            }
            uart_debug.tx_ms = app_uptime_ms;
            uart_debug.tx_len = size;
            for (unsigned i = 0; i < size; ++i)
            {
                uart_debug.tx[i] = response[i];
            }
            if (serial_port_send(port, response, size))
            {
                ++uart_debug.tx_count;
                if (boot)
                {
                    const auto start = app_uptime_ms;
                    while (serial_port_busy(port) && app_uptime_ms - start < 20U)
                    {
                    }
                    if (!serial_port_busy(port))
                    {
                        *reinterpret_cast<volatile uint32_t *>(BOOT_REQUEST_ADDR) = BOOT_REQUEST_MAGIC;
                        __DSB();
                        NVIC_SystemReset();
                    }
                    ++uart_debug.tx_fail;
                }
            }
            else
            {
                ++uart_debug.tx_busy;
            }
            if (boot)
            {
                app_finish_flash();
            }
        }
    }
}
