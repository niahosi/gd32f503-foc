#ifndef O30I_APP_HPP
#define O30I_APP_HPP

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* 毫秒时基、母线采样状态及 ADC 中断耗时。 */
    extern volatile uint32_t app_uptime_ms;
    extern volatile uint32_t app_vbus_ticks;
    extern volatile uint32_t app_vbus_last_ms;
    extern volatile uint32_t app_adc_last_cycles;
    extern volatile uint32_t app_adc_max_cycles;
    void app_init(void);
    void app_process(void);
    void app_tick_1ms(void);
    void app_encoder_tick(void);
    void app_encoder_index(void);
    void app_adc_sample(void);
    void app_fault_stop(void);

    /* RTT 调试入口供主循环及采样中断共用，保持 C 链接。 */
    void rtt_debug_init(void);
    void rtt_debug_process(void);
    void rtt_debug_sample(void);
    bool rtt_debug_owns_control(void);

#ifdef __cplusplus
}

#include "axis.hpp"
#include <cstddef>
#include <cstdint>

#if defined(__arm__) || defined(__thumb__)
#include "gd32f50x.h"
#else
inline uint32_t __get_PRIMASK()
{
    return 0U;
}
inline void __disable_irq() {}
inline void __enable_irq() {}
inline void __set_PRIMASK(uint32_t) {}
inline void __DMB() {}
#endif
void platform_delay_ms(uint32_t ms);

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
#endif

#endif
