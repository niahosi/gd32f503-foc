#ifndef O30I_BOARD_H
#define O30I_BOARD_H

#include "current_sense.hpp"
#include "foc.hpp"
#include "gd32f50x_init.h"

namespace board
{
void init();
void setRunLed(bool on);
bool driverFault();
uint16_t encoderCount();
/** @brief update_hz 由应用固定配置，必须整除 1 MHz；保持 GDC 默认定时器时钟倍频规则。 */
void startEncoderObservation(uint32_t update_hz);
/** @brief 启动内部 PWM 同步采样，保持驱动与主输出关断；时钟或周期不符时返回 false。 */
bool startSynchronizedSampling();
void requestVbusSample();
bool outputsDisabled();
AdcSample readAdcSample();
void stopPower();
bool wakeDriver(uint32_t offset_ticks, uint32_t& error);
bool enablePower(uint32_t duration_ms);
bool feedPowerGuard();
bool powerActive();
bool commitPwm(const PwmDuty& duty, uint32_t offset_ticks, uint32_t& error);
bool testHardwareStop();
} // namespace board

#endif
