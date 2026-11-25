#pragma once

#include "controller.hpp"
#include "current_sense.hpp"
#include "encoder.hpp"
#include "foc.hpp"
#include "motor_config.hpp"
#include "trajectory.hpp"

/** @brief 单轴入口：统一管理三环目标、校准、功率状态和反馈。 */
class Axis
{
public:
    enum class State : uint8_t
    {
        Off,
        Calibrating,
        Current,
        Velocity,
        Position,
        Fault
    };
    enum class DriveMode : uint8_t
    {
        Off,
        Calibration,
        Encoder
    };
    enum class PowerState : uint8_t
    {
        Off,
        Waking,
        CurrentCalibration,
        Ready,
        EncoderCalibration,
        Running,
        Fault
    };
    enum Error : uint32_t
    {
        None = 0,
        Bus = 2,
        Driver = 4,
        Calibration = 8,
        Overcurrent = 16,
        Imbalance = 32, ///< 保留旧故障位；当前不再触发实测三相和保护。
        Sample = 64,
        HardwareStop = 128,
        Deadline = 256,
        AdcTimeout = 512,
        Exception = 1024,
        Modulation = 2048,
        EncoderFault = 4096,
        ControllerFault = 8192,
    };
    static constexpr uint16_t max_curr_lim_ma = 1000U, default_oc_time_ms = 800U,
                              max_vel_lim_rad_s = 1800U;
    struct Config
    {
        volatile float curr_lim_a{1.0f};
        volatile uint16_t oc_time_ms{800U};
        volatile float vel_lim_rad_s{1800.0f};
        volatile float vel_ramp_rate_rad_s2{}; ///< 0 直接给定，大于 0 时限制速度给定变化率。
        volatile float hold_enter_deg{1.0f}, hold_exit_deg{1.5f};
        uint32_t adc_offset_ticks{pwm_config::default_sample_offset_ticks};
    };
    struct Command
    {
        volatile State mode{State::Off};
        volatile float pos_tgt_rad{}, vel_tgt_rad_s{}, iq_tgt_a{}, iq_ff_a{};
        volatile bool clear_errors{}; ///< 停机后置 true 清故障，不恢复旧运动请求。
    };
    struct Estimate
    {
        float pos_offset_rad{}, pos_est_rad{}, vel_est_rad_s{};
    };
    struct Runtime
    {
        volatile State state{State::Off}, target_state{State::Off};
        volatile uint32_t error{}, oc_ticks{};
        volatile DriveMode drive{DriveMode::Off};
        volatile bool oc_recovering{};
        volatile PowerState power_state{PowerState::Off};
        uint32_t pwm_error{}; ///< 0 正常，1 占空比非法，2 采样窗口不足，3 提交太晚。
    };
    struct PositionHold
    {
        enum class Phase : uint8_t
        {
            Moving,
            Settling,
            Holding
        };
        Phase phase{};
        uint16_t stable_ticks{};
        float run_integ_a{};
    };
    /** @brief 当前帧所需硬件状态；采样、校准和控制数据直接使用轴内对象。 */
    struct CurrentInput
    {
        uint32_t now_ms;
        uint16_t encoder_count;
        bool bus_fresh, driver_fault, outputs_active, hardware_ready;
    };
    struct ControlOutput
    {
        bool wake{}, enable{}, start_calibration{}, feed_guard{};
        uint32_t guard_ms{};
        PwmDuty duty{{0.5f, 0.5f, 0.5f}};
    };

    void initialize(uint16_t initial_count = 0U);
    void controlTick(); ///< 5 kHz：轨迹、位置环和速度环。
    ControlOutput currentTick(const CurrentInput& input); ///< 30 kHz：功率、校准和电流环。
    void stopControl();
    void disarm(); ///< 同步撤销命令和软件驱动状态，调用者随后关断硬件。
    void trip(uint32_t reason);

    Config config{};
    Command command{};
    Estimate estimate{};
    Runtime runtime{};
    PositionHold pos_hold{};
    Encoder encoder{};
    CurrentSense current_sense{};
    Foc foc{};
    Controller controller{};
    TrapezoidTrajectory trap_traj{};

private:
    enum class PowerCommand : uint8_t
    {
        None,
        Stop,
        CalibrateCurrent,
        CalibrateEncoder,
        Run
    };
    void publish(PowerCommand command, float iq, bool enabled, uint32_t epoch);
    volatile uint32_t epoch_{};
    volatile PowerCommand pending_command_{PowerCommand::None};
    volatile float published_iq_{};
    volatile bool reference_enabled_{};
    State last_mode_{State::Off};
    uint32_t power_started_ms_{}, guard_feed_count_{}, calibration_divider_{};
    float velocity_ramp_ref_{};
};
extern Axis axis;
