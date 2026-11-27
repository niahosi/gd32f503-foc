#ifndef O30I_APP_H
#define O30I_APP_H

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
#endif

#endif
