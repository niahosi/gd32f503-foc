#include "app.h"
#include "SEGGER_RTT.h"
#include "axis.hpp"
#include "board.h"
#include "debug_link.hpp"
#include "device_config.h"
#include "serial_transport.hpp"

namespace
{
volatile bool encoder_ready = false; // 门闩
volatile bool axis_ready = false;
bool driver_awake = false; // 记录驱动的nSLEEP
volatile uint32_t app_adc_ticks = 0;
volatile bool sampling_ready = false;
volatile bool hardware_stop_ready = false;
volatile uint32_t app_axis_emergency = 0; // REVIEW - 跨中断紧急故障信箱
} // namespace

volatile uint32_t app_uptime_ms = 0;
volatile uint32_t app_vbus_ticks = 0;
volatile uint32_t app_vbus_last_ms = 0;
volatile uint32_t app_adc_last_cycles = 0;
volatile uint32_t app_adc_max_cycles = 0;

/* 需离线抓 30 kHz 满速电流波形时改为 #if 1（占约 8 KB RAM）；生产 Debug/Release 默认关闭。 */
#if 0
/** @brief 30 kHz 满速 RAM 快照录波器；在 Ozone 中将 trigger 写 1 触发，done 变 1 后可直接画数组。 */
struct RamScope30k
{
    static constexpr uint32_t depth = 512U;
    volatile uint32_t trigger{};      ///< 写 1 开始新一次 512 拍连续录波，自动清零。
    volatile uint32_t active{};       ///< 1 表示录制进行中。
    volatile uint32_t done{};         ///< 1 表示 512 拍录制完成。
    volatile uint32_t count{};        ///< 已录制拍数（0～512）。
    volatile float uq_mod_snapshot{}; ///< 录制完成时的归一化调制比快照。
    float ia[depth]{};                ///< A 相实测电流，单位 A（ADC0 同步首拍）。
    float ib[depth]{};                ///< B 相实测电流，单位 A（ADC1 同步首拍）。
    float ic[depth]{};                ///< C 相实测电流，单位 A（ADC0 第二拍观测）。
    float ic_recon[depth]{};          ///< C 相重构电流 (-ia - ib)，单位 A。
};
RamScope30k app_scope{};

namespace
{
inline void recordRamScope()
{
    if (app_scope.trigger != 0U)
    {
        app_scope.trigger = 0U;
        app_scope.done = 0U;
        app_scope.count = 0U;
        app_scope.active = 1U;
    }
    if (app_scope.active == 0U)
    {
        return;
    }
    const uint32_t index = app_scope.count;
    const auto& meas = axis.current_sense.measurement;
    const float ia = meas.current_a[0];
    const float ib = meas.current_a[1];
    app_scope.ia[index] = ia;
    app_scope.ib[index] = ib;
    app_scope.ic[index] = meas.current_a[2];
    app_scope.ic_recon[index] = -ia - ib;
    if (++app_scope.count >= RamScope30k::depth)
    {
        app_scope.uq_mod_snapshot = axis.foc.uq_mod;
        app_scope.active = 0U;
        app_scope.done = 1U;
    }
}
} // namespace
#else
namespace
{
inline void recordRamScope()
{
}
} // namespace
#endif

void app_init(void)
{
    axis.initialize(board::encoderCount());
    (void)loop_cfg::read(axis.controller.cfg);
    board::init(); // NOTE - 关闭功率级
    const bool identity_ready = dev_cfg_initialize();
    serial_init();
    rtt_debug_init();
    board::setRunLed(true);
    encoder_ready = true;
    board::startEncoderObservation(5000U);
    sampling_ready = board::startSynchronizedSampling();
    if (sampling_ready)
    {
        hardware_stop_ready = board::testHardwareStop();
    }
    /* 与 G491 一致：上电校准一次；无运动命令时完成后停机。
     * 后台尚未处理串口，后续位置请求可覆盖模式并在标定后自动运行。 */
    if (identity_ready && motor_slot_read() != 0U)
    {
        axis.command.mode = Axis::State::Calibrating;
    }
    else if (!identity_ready)
    {
        axis.trip(Axis::ControllerFault);
    }
    axis_ready = true;
}

void app_adc_sample(void)
{
    const uint16_t count = board::encoderCount();
    axis.current_sense.observe(board::readAdcSample());
    recordRamScope();
    ++app_adc_ticks;
    if (!axis_ready)
    {
        return;
    }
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
                                   hardware_stop_ready};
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
        {
            driver_awake = true;
        }
        else
        {
            axis.trip(Axis::Deadline);
        }
    }
    if (axis.runtime.power_state != Axis::PowerState::Fault)
    {
        if (output.start_calibration)
        {
            axis.current_sense.startCalibration();
        }
        if (output.enable)
        {
            if (output.guard_ms != 0U)
            {
                /* 首拍只开启中性占空比，下一拍再提交控制结果，保持已验证的启停时序。 */
                if (!board::enablePower(output.guard_ms))
                {
                    axis.trip(Axis::HardwareStop);
                }
            }
            else if (!board::commitPwm(output.duty, axis.config.adc_offset_ticks, axis.runtime.pwm_error))
            {
                axis.trip(Axis::Deadline);
            }
        }
        if (axis.runtime.power_state != Axis::PowerState::Fault && output.feed_guard)
        {
            if (!board::feedPowerGuard())
            {
                axis.trip(Axis::HardwareStop);
            }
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
    {
        stale_ms = 0U;
    }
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
    if (axis_ready)
    {
        axis.controlTick();
    }
    if (sampling_ready)
    {
        board::requestVbusSample();
    }
}
void app_encoder_index(void)
{
    if (encoder_ready)
    {
        axis.encoder.recordIndex(board::encoderCount());
    }
}
void app_process(void)
{
    rtt_debug_process();
    serial_process();
    static bool led_on = true;
    static uint32_t last_led_ms = 0U;
    const uint32_t now = app_uptime_ms;
    if (now - last_led_ms >= 500U)
    {
        last_led_ms = now;
        led_on = !led_on;
        board::setRunLed(led_on);
    }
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

namespace
{
char up_buffer[16384];
char down_buffer[1024];
volatile bool rtt_initialized = false;
bool rtt_transmit(const uint8_t *bytes, size_t size)
{
    // 非阻塞整帧写入，探针未连接或缓冲满时丢帧，不等待探针。
    return SEGGER_RTT_WriteNoLock(1U, bytes, static_cast<unsigned>(size)) == size;
}
} // namespace
DebugLink rtt_debug(axis, rtt_transmit);
extern "C" void rtt_debug_init()
{
    SEGGER_RTT_Init();
    SEGGER_RTT_ConfigUpBuffer(1U, "F503_Debug", up_buffer, sizeof(up_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    SEGGER_RTT_ConfigDownBuffer(1U, "F503_Command", down_buffer, sizeof(down_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    rtt_initialized = true;
}
extern "C" void rtt_debug_sample()
{
    if (rtt_initialized)
    {
        rtt_debug.sample();
    }
}
extern "C" bool rtt_debug_owns_control()
{
    return rtt_initialized && rtt_debug.owned;
}
extern "C" void rtt_debug_process()
{
    if (!rtt_initialized)
    {
        return;
    }
    uint8_t bytes[256];
    const unsigned size = SEGGER_RTT_ReadNoLock(1U, bytes, sizeof(bytes));
    for (unsigned i = 0; i < size; ++i)
    {
        rtt_debug.receive(bytes[i], app_uptime_ms);
    }
    rtt_debug.poll(app_uptime_ms);
}
