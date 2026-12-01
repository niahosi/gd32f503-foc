#ifndef O30I_BOARD_H
#define O30I_BOARD_H

#include "motor_core.hpp"
#include "gd32f50x_init.h"

namespace board
{
void init();
inline void setRunLed(bool on)
{
    /* LED 经电阻连接 3.3 V，低电平点亮。 */
    gpio_bit_write(RUNLED_B8_GPIO_PORT, RUNLED_B8_PIN, on ? RESET : SET);
}
inline bool driverFault()
{
    /* nSLEEP 保持低时该值仅反映引脚电平，不代表运行中的故障诊断。 */
    return gpio_input_bit_get(FAULT_N_B15_GPIO_PORT, FAULT_N_B15_PIN) == RESET;
}
inline uint16_t encoderCount()
{
    return static_cast<uint16_t>(timer_counter_read(TIMER2));
}
/** @brief update_hz 由应用固定配置，必须整除 1 MHz；保持 GDC 默认定时器时钟倍频规则。 */
void startEncoderObservation(uint32_t update_hz);
/** @brief 启动 PWM 触发的双 ADC 注入并行采样，保持驱动与主输出关断；时钟或周期不符时返回 false。 */
bool startSynchronizedSampling();
/** @brief 软件触发 ADC0 常规序列采样母线，转换完成后由中断更新时间。 */
inline void requestVbusSample()
{
    adc_software_trigger_enable(ADC0, ADC_ROUTINE_CHANNEL);
}
inline bool outputsDisabled()
{
    return (TIMER_CCHP0(TIMER0) & TIMER_CCHP0_POEN) == 0U &&
           gpio_output_bit_get(PWM_EN_E0_GPIO_PORT, PWM_EN_E0_PIN) == RESET &&
           gpio_output_bit_get(SLEEP_EN_B14_GPIO_PORT, SLEEP_EN_B14_PIN) == RESET;
}
/** @brief 在 ADC0 注入序列完成后读取同步的 A/B、第二拍的 C 和最近完成的母线采样。 */
inline AdcSample readAdcSample()
{
    return {{adc_latch_data_read(ADC0, ADC_LATCH_DATA_0), adc_latch_data_read(ADC1, ADC_LATCH_DATA_0),
             adc_latch_data_read(ADC0, ADC_LATCH_DATA_1)},
            adc_latch_data_read(ADC0, ADC_LATCH_DATA_3)};
}
/** @brief 关闭三相功率输出，保持驱动唤醒状态和同步采样。 */
void disablePowerOutputs();
/** @brief 关闭三相功率输出并使驱动休眠。 */
void stopPower();
bool wakeDriver(uint32_t offset_ticks, uint32_t &error);
bool enablePower(uint32_t duration_ms);
bool feedPowerGuard();
bool powerActive();
bool commitPwm(const PwmDuty &duty, uint32_t offset_ticks, uint32_t &error);
bool testHardwareStop();
/** @brief 启动独立看门狗（约 500 ms 超时，调试暂停时自动冻结）。 */
void startWatchdog();
/** @brief 喂独立看门狗。 */
inline void feedWatchdog()
{
    fwdgt_counter_reload();
}
} // namespace board

#endif
