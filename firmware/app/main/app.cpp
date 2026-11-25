#include "app.h"
#include "rtt_debug.h"
#include "axis.hpp"
#include "board.h"
#include "device_config.h"
#include "serial_transport.hpp"

namespace
{
volatile bool encoder_ready = false;
volatile bool axis_ready = false;
bool driver_awake = false;
} // namespace

volatile uint32_t app_uptime_ms = 0;
volatile uint32_t app_core_clock_hz = 0;
volatile uint32_t app_driver_fault = 0;
volatile uint32_t app_led_on = 0;
volatile uint32_t app_encoder_ticks = 0;
volatile uint32_t app_adc_ticks = 0;
volatile uint32_t app_adc_last_cycles = 0;
volatile uint32_t app_adc_max_cycles = 0;
volatile uint32_t app_vbus_ticks = 0;
volatile uint32_t app_sampling_ready = 0;
volatile uint32_t app_outputs_disabled = 1;
volatile uint32_t app_pwm_period_ticks = 0;
volatile uint32_t app_pwm_trigger_ticks = 0;
volatile uint32_t app_hardware_stop_ready = 0;
volatile uint32_t app_vbus_last_ms = 0;
volatile uint32_t app_axis_emergency = 0;
volatile uint32_t app_guard_feeds = 0;

void app_init(void)
{
    axis.initialize(board::encoderCount());
    (void)loop_cfg::read(axis.controller.cfg);
    board::init();
    const bool identity_ready = dev_cfg_initialize();
    serial_init();
    rtt_debug_init();
    app_core_clock_hz = SystemCoreClock;
    board::setRunLed(true);
    app_led_on = 1;
    encoder_ready = true;
    board::startEncoderObservation(5000U);
    app_sampling_ready = board::startSynchronizedSampling() ? 1U : 0U;
    app_pwm_period_ticks = TIMER_CAR(TIMER0);
    app_pwm_trigger_ticks = TIMER_CH3CV(TIMER0);
    if (app_sampling_ready != 0U)
        app_hardware_stop_ready = board::testHardwareStop() ? 1U : 0U;
    /* 与 G491 一致：上电校准一次；无运动命令时完成后停机。
     * 后台尚未处理串口，后续位置请求可覆盖模式并在标定后自动运行。 */
    if (identity_ready && motor_slot_read() != 0U)
        axis.command.mode = Axis::State::Calibrating;
    else if (!identity_ready)
        axis.trip(Axis::ControllerFault);
    axis_ready = true;
}

void app_adc_sample(void)
{
    const uint16_t count = board::encoderCount();
    axis.current_sense.observe(board::readAdcSample());
    ++app_adc_ticks;
    if (!axis_ready)
        return;
    if (app_axis_emergency != 0U)
    {
        axis.trip(app_axis_emergency);
        app_axis_emergency = 0U;
    }
    const Axis::CurrentInput input{app_uptime_ms,
                                   count,
                                   app_vbus_ticks != 0U && app_uptime_ms - app_vbus_last_ms <= 3U,
                                   board::driverFault(),
                                   board::powerActive(),
                                   app_hardware_stop_ready != 0U};
    const auto output = axis.currentTick(input);
    if (!output.wake)
    {
        board::stopPower();
        axis.current_sense.invalidateCalibration();
        driver_awake = false;
        return;
    }
    if (!driver_awake)
    {
        if (board::wakeDriver(axis.config.adc_offset_ticks, axis.runtime.pwm_error))
            driver_awake = true;
        else
            axis.trip(Axis::Deadline);
    }
    if (axis.runtime.power_state != Axis::PowerState::Fault)
    {
        if (output.start_calibration)
            axis.current_sense.startCalibration();
        if (output.enable)
        {
            if (output.guard_ms != 0U)
            {
                /* 首拍只开启中性占空比，下一拍再提交控制结果，保持已验证的启停时序。 */
                if (!board::enablePower(output.guard_ms))
                    axis.trip(Axis::HardwareStop);
            }
            else if (!board::commitPwm(output.duty, axis.config.adc_offset_ticks,
                                       axis.runtime.pwm_error))
                axis.trip(Axis::Deadline);
        }
        if (axis.runtime.power_state != Axis::PowerState::Fault && output.feed_guard)
        {
            if (!board::feedPowerGuard())
                axis.trip(Axis::HardwareStop);
            else
                ++app_guard_feeds;
        }
    }
    if (axis.runtime.power_state == Axis::PowerState::Fault)
    {
        board::stopPower();
        axis.current_sense.invalidateCalibration();
        driver_awake = false;
    }
}

void app_tick_1ms(void)
{
    ++app_uptime_ms;
    static uint32_t last_adc_ticks = 0U, stale_ms = 0U;
    if (axis_ready && axis.runtime.power_state != Axis::PowerState::Off &&
        axis.runtime.power_state != Axis::PowerState::Fault)
    {
        stale_ms = app_adc_ticks == last_adc_ticks ? stale_ms + 1U : 0U;
        if (stale_ms >= 3U)
        {
            const uint32_t mask = __get_PRIMASK();
            __disable_irq();
            board::stopPower();
            app_axis_emergency |= Axis::AdcTimeout;
            __set_PRIMASK(mask);
        }
    }
    else
        stale_ms = 0U;
    last_adc_ticks = app_adc_ticks;
}

void app_fault_stop(void)
{
    board::stopPower();
    app_axis_emergency |= Axis::Exception;
}
void app_encoder_tick(void)
{
    axis.encoder.updateEstimate(board::encoderCount());
    ++app_encoder_ticks;
    if (axis_ready)
        axis.controlTick();
    if (app_sampling_ready != 0U)
        board::requestVbusSample();
}
void app_encoder_index(void)
{
    if (encoder_ready)
        axis.encoder.recordIndex(board::encoderCount());
}
void app_process(void)
{
    rtt_debug_process();
    serial_process();
    static uint32_t last_led_ms = 0U;
    const uint32_t now = app_uptime_ms;
    if (now - last_led_ms >= 500U)
    {
        last_led_ms = now;
        app_led_on = app_led_on == 0U ? 1U : 0U;
        board::setRunLed(app_led_on != 0U);
    }
    app_driver_fault = board::driverFault() ? 1U : 0U;
    app_outputs_disabled = board::outputsDisabled() ? 1U : 0U;
    app_pwm_trigger_ticks = TIMER_CH3CV(TIMER0);
}
extern "C" void app_prepare_flash()
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    axis_ready = false;
    axis.disarm();
    board::stopPower();
    driver_awake = false;
    __set_PRIMASK(mask);
}
extern "C" void app_finish_flash()
{
    axis_ready = true;
}
