#ifndef O30I_APP_H
#define O30I_APP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* 调试器可观察时基、实际主频和驱动故障引脚，不承载轴控制命令。 */
    extern volatile uint32_t app_uptime_ms;
    extern volatile uint32_t app_core_clock_hz;
    extern volatile uint32_t app_driver_fault;
    extern volatile uint32_t app_led_on;
    extern volatile uint32_t app_encoder_ticks;
    extern volatile uint32_t app_adc_ticks;
    extern volatile uint32_t app_adc_last_cycles;
    extern volatile uint32_t app_adc_max_cycles;
    extern volatile uint32_t app_vbus_ticks;
    extern volatile uint32_t app_sampling_ready;
    extern volatile uint32_t app_outputs_disabled;
    extern volatile uint32_t app_pwm_period_ticks;
    extern volatile uint32_t app_pwm_trigger_ticks;
    extern volatile uint32_t app_hardware_stop_ready;
    extern volatile uint32_t app_vbus_last_ms;
    extern volatile uint32_t app_axis_emergency;
    extern volatile uint32_t app_guard_feeds;
    void app_init(void);
    void app_process(void);
    void app_tick_1ms(void);
    void app_encoder_tick(void);
    void app_encoder_index(void);
    void app_adc_sample(void);
    void app_fault_stop(void);

#ifdef __cplusplus
}
#endif

#endif
