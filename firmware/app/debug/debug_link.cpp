#include "debug_link.hpp"
#include "device_config.h"
#include "param_table.hpp"
#include "platform_api.hpp"
#include <cmath>
#include <cstring>

namespace
{
uint16_t crc16(const uint8_t *bytes, unsigned size)
{
    uint16_t crc = 0xFFFFU;
    for (unsigned i = 0; i < size; ++i)
    {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit)
        {
            crc = (crc >> 1U) ^ ((crc & 1U) ? 0xA001U : 0U);
        }
    }
    return crc;
}
uint16_t read16(const uint8_t *p)
{
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8U);
}
} // namespace
void DebugLink::frame(uint8_t id, const void *payload, unsigned length)
{
    uint8_t bytes[246]{0xAAU, 0x55U, id, static_cast<uint8_t>(length)};
    std::memcpy(bytes + 4, payload, length);
    const auto crc = crc16(bytes + 2, length + 2U);
    bytes[length + 4] = static_cast<uint8_t>(crc);
    bytes[length + 5] = static_cast<uint8_t>(crc >> 8U);
    if (!send_(bytes, length + 6U))
    {
        ++dropped;
    }
    else
    {
        ++sent;
    }
}
void DebugLink::ack(uint8_t command, bool ok)
{
    const uint8_t payload[]{command, static_cast<uint8_t>(ok ? 0U : 1U)};
    if (!ok)
    {
        ++rejected;
    }
    frame(3U, payload, sizeof(payload));
}
void DebugLink::receive(uint8_t byte, uint32_t now_ms)
{
    if (rx_size_ != 0U && now_ms - rx_ms_ > 100U)
    {
        rx_size_ = 0;
    }
    rx_ms_ = now_ms;
    if (rx_size_ == 0U && byte != 0xAAU)
    {
        return;
    }
    if (rx_size_ == 1U && byte != 0x55U)
    {
        rx_size_ = byte == 0xAAU ? 1U : 0U;
        return;
    }
    rx_[rx_size_++] = byte;
    if (rx_size_ == 4U && rx_[3] > 240U)
    {
        rx_size_ = 0;
        ++rejected;
        return;
    }
    if (rx_size_ >= 6U && rx_size_ == unsigned(rx_[3]) + 6U)
    {
        if (read16(rx_ + rx_size_ - 2U) == crc16(rx_ + 2, rx_size_ - 4U))
        {
            process(now_ms);
        }
        else
        {
            ++rejected;
        }
        rx_size_ = 0;
    }
}
bool DebugLink::parameter(uint16_t id, float &value, bool write)
{
    if (write && (!std::isfinite(value) || axis_.command.mode != Axis::State::Off))
    {
        return false;
    }
    switch (id)
    {
    case 0x01:
        if (write)
        {
            return false;
        }
        value = 3;
        return true;
    case 0x16:
        if (write)
        {
            return false;
        }
        value = device_id_read();
        return true;
    case 0x60:
        if (write)
        {
            if (value < 100 || value > 5000 || value != std::floor(value) || 30000U % static_cast<uint32_t>(value))
            {
                return false;
            }
            const auto mask = __get_PRIMASK();
            __disable_irq();
            sample_hz = static_cast<uint32_t>(value);
            divider_ = 0;
            __set_PRIMASK(mask);
        }
        value = static_cast<float>(sample_hz);
        return true;
    case 0x63:
        if (write)
        {
            if (value < 0 || value > 4200 || value != std::floor(value) ||
                pwm_config::maximumDuty(static_cast<uint32_t>(value)) <= 0)
            {
                return false;
            }
            axis_.config.adc_offset_ticks = static_cast<uint32_t>(value);
        }
        value = static_cast<float>(axis_.config.adc_offset_ticks);
        return true;
    case 0x61:
        if (write)
        {
            return false;
        }
        value = static_cast<float>(dropped + queue_dropped);
        return true;
    case 0x62:
        if (write)
        {
            return false;
        }
        value = static_cast<float>(lease_timeouts);
        return true;
    default:
        return param_table::access(axis_, id, value, write);
    }
}
void DebugLink::process(uint32_t now_ms)
{
    const unsigned id = rx_[2], length = rx_[3];
    const uint8_t *payload = rx_ + 4;
    if (id == 4U && length == 0U)
    {
        heartbeat_ms_ = now_ms;
        heartbeat_sample_ = sample_count_;
        return;
    }
    if (id == 1U && length == 5U)
    {
        float target;
        std::memcpy(&target, payload + 1, sizeof(target));
        const auto mode = payload[0];
        bool ok = std::isfinite(target) && (mode == 0U || mode == 2U || mode == 3U || mode == 4U);
        if (mode == 2U)
        {
            ok = ok && std::abs(target) <= axis_.config.curr_lim_a;
        }
        if (mode == 3U)
        {
            ok = ok && std::abs(target) <= axis_.config.vel_lim_rad_s;
        }
        if (mode == 4U)
        {
            ok = ok && std::abs(target) <= 1000000.0f;
        }
        if (mode != 0U)
        {
            ok = ok && axis_.runtime.power_state != Axis::PowerState::Fault;
        }
        if (ok)
        {
            if (mode == 0U)
            {
                axis_.stopControl();
            }
            else
            {
                if (!owned)
                {
                    axis_.stopControl();
                }
                if (mode == 2U)
                {
                    axis_.command.iq_tgt_a = target;
                }
                if (mode == 3U)
                {
                    axis_.command.vel_tgt_rad_s = target;
                }
                if (mode == 4U)
                {
                    axis_.command.pos_tgt_rad = target;
                }
                heartbeat_ms_ = now_ms;
                heartbeat_sample_ = sample_count_;
                owned = true;
                __DMB();
                axis_.command.mode = static_cast<Axis::State>(mode);
            }
        }
        ack(1U, ok);
        return;
    }
    if (id == 2U && length == 3U)
    {
        bool ok = true;
        switch (payload[0])
        {
        case 0:
            axis_.stopControl();
            break;
        case 1:
            axis_.stopControl();
            break; // 仅准备，绝不恢复旧运动目标。
        case 2:
            if (axis_.runtime.power_state == Axis::PowerState::Fault)
            {
                ok = false;
                break;
            }
            axis_.stopControl();
            axis_.encoder.calibration.cancel();
            axis_.encoder.calibration.status = {};
            heartbeat_ms_ = now_ms;
            heartbeat_sample_ = sample_count_;
            owned = true;
            axis_.command.mode = Axis::State::Calibrating;
            break;
        case 3:
            axis_.stopControl();
            axis_.command.clear_errors = true;
            break;
        case 4:
            axis_.stopControl();
            ok = loop_cfg::write(axis_.controller.cfg);
            break;
        case 6:
            axis_.stopControl();
            axis_.estimate.pos_offset_rad = axis_.estimate.pos_est_rad;
            axis_.command.pos_tgt_rad = axis_.estimate.pos_est_rad;
            break;
        default:
            ok = false;
            break;
        }
        ack(2U, ok);
        return;
    }
    if ((id == 0x10U && length == 2U) || (id == 0x12U && length == 6U))
    {
        const auto parameter_id = read16(payload);
        float value = 0;
        if (length == 6U)
        {
            std::memcpy(&value, payload + 2, sizeof(value));
        }
        const bool ok = parameter(parameter_id, value, length == 6U);
        uint8_t response[7];
        std::memcpy(response, payload, 2);
        std::memcpy(response + 2, &value, 4);
        response[6] = ok ? 1U : 0U;
        frame(id == 0x10U ? 0x11U : 0x13U, response, sizeof(response));
        if (!ok)
        {
            ++rejected;
        }
        return;
    }
    ack(static_cast<uint8_t>(id), false);
}
void DebugLink::sample()
{
    ++sample_count_;
    // 即使主循环卡住，ADC 路径也会撤销过期的调试运动请求。
    if (owned && sample_count_ - heartbeat_sample_ > 15000U)
    {
        axis_.stopControl();
        owned = false;
        ++lease_timeouts;
    }
    timestamp_us_ += 33U;
    if (++fraction_ == 3U)
    {
        ++timestamp_us_;
        fraction_ = 0;
    }
    if (++divider_ < 30000U / sample_hz)
    {
        return;
    }
    divider_ = 0;
    const unsigned next = (head_ + 1U) % queue_size;
    if (next == tail_)
    {
        ++queue_dropped;
        return;
    }
    auto &s = queue_[head_];
    s.timestamp = timestamp_us_;
    s.state = axis_.runtime.state == Axis::State::Fault         ? 3U
              : axis_.runtime.state == Axis::State::Calibrating ? 1U
              : axis_.runtime.state == Axis::State::Off         ? 0U
                                                                : 2U;
    // 与上位机标准故障位保持一致，详细原始故障仍可通过 Ozone 查看。
    const auto error = axis_.runtime.error;
    s.fault = (error & Axis::Bus ? 1U : 0U) | (error & Axis::Overcurrent ? 4U : 0U) |
              (error & Axis::EncoderFault ? 16U : 0U) |
              (error & (Axis::Deadline | Axis::AdcTimeout | Axis::HardwareStop) ? 32U : 0U) |
              (error & (Axis::Driver | Axis::Calibration | Axis::Sample | Axis::Exception | Axis::Modulation |
                        Axis::ControllerFault)
                   ? 64U
                   : 0U);
    s.channels[0] = axis_.foc.iq_ref_a;
    s.channels[1] = axis_.foc.iq_a;
    s.channels[2] = axis_.foc.id_a;
    s.channels[3] = axis_.controller.output.vel_ref_rad_s;
    s.channels[4] = axis_.estimate.vel_est_rad_s;
    s.channels[5] = axis_.command.pos_tgt_rad - axis_.estimate.pos_offset_rad;
    s.channels[6] = axis_.estimate.pos_est_rad - axis_.estimate.pos_offset_rad;
    s.channels[7] = axis_.current_sense.measurement.vbus_v;
    s.channels[8] = axis_.current_sense.measurement.current_a[0];
    s.channels[9] = axis_.current_sense.measurement.current_a[1];
    s.channels[10] = axis_.current_sense.measurement.current_a[2];
    s.channels[11] = -s.channels[8] - s.channels[9];
    s.channels[12] = axis_.foc.ud_v;
    s.channels[13] = axis_.foc.uq_v;
    s.channels[14] = axis_.foc.limited ? 1.0f : 0.0f;
    s.channels[15] = static_cast<float>(error);
    __DMB();
    head_ = next;
}
void DebugLink::poll(uint32_t now_ms)
{
    if (owned && now_ms - heartbeat_ms_ > 500U)
    {
        axis_.stopControl();
        owned = false;
        ++lease_timeouts;
    }
    // 限制每轮发送量，不让调试推流占满主循环。
    for (unsigned count = 0; tail_ != head_ && count < 4U; ++count)
    {
        __DMB();
        const auto &s = queue_[tail_];
        uint8_t payload[75];
        const float unavailable = NAN;
        std::memcpy(payload, &s.timestamp, 4);
        payload[4] = s.state;
        std::memcpy(payload + 5, &s.fault, 2);
        std::memcpy(payload + 7, &unavailable, 4);
        std::memcpy(payload + 11, s.channels, 64);
        frame(0x24U, payload, sizeof(payload));
        __DMB();
        tail_ = (tail_ + 1U) % queue_size;
    }
}
