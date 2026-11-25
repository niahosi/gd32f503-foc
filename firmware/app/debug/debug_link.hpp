#pragma once
#include "axis.hpp"
#include <cstddef>
#include <cstdint>

/** @brief 单轴调试协议；解析和命令只在主循环执行，采样只在 ADC 中断执行。 */
class DebugLink
{
public:
    using Send = bool (*)(const uint8_t*, size_t);
    explicit DebugLink(Axis& axis, Send send) : axis_(axis), send_(send)
    {
    }
    void receive(uint8_t byte, uint32_t now_ms);
    void poll(uint32_t now_ms);
    void sample();
    volatile bool owned{};
    volatile uint32_t dropped{}, queue_dropped{}, sent{}, rejected{}, lease_timeouts{};
    uint32_t sample_hz{1000U};

private:
    struct Sample
    {
        uint32_t timestamp;
        uint8_t state;
        uint16_t fault;
        float channels[16];
    };
    static constexpr unsigned queue_size = 64U;
    Sample queue_[queue_size]{};
    volatile unsigned head_{}, tail_{};
    uint8_t rx_[246]{};
    unsigned rx_size_{};
    uint32_t rx_ms_{}, heartbeat_ms_{}, timestamp_us_{}, fraction_{}, divider_{};
    volatile uint32_t sample_count_{}, heartbeat_sample_{};
    Axis& axis_;
    Send send_;
    void process(uint32_t now_ms);
    void frame(uint8_t id, const void* payload, unsigned length);
    void ack(uint8_t command, bool ok);
    bool parameter(uint16_t id, float& value, bool write);
};
