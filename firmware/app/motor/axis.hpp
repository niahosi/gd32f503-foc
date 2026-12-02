#pragma once

#include "motor_core.hpp"

/**
 * @file axis.hpp
 * @brief 单轴控制、G491 S 曲线与梯形位置轨迹规划器声明。
 */

/**
 * @brief 梯形速度规划 + FIR 滑动平均滤波 S 曲线轨迹规划器。
 * @note 梯形速度经长度为 N = round(acc_lim / (jerk_lim * dt)) 的矩形窗滑动平均后，
 *       加速度严格呈梯形（加加速度有界且连续），在有限时间内零超调精确到达目标位置。
 */
class SCurveTrajectory
{
public:
    static constexpr unsigned int max_fir_samples = 512U;

    struct Config
    {
        float dt_s;            ///< 更新周期，单位 s。
        float acc_lim_rad_s2;  ///< 最大加速度，单位 rad/s²。
        float jerk_lim_rad_s3; ///< 最大加加速度，单位 rad/s³（决定 FIR 平滑窗口时长 Tf = a/j）。
    };

    struct State
    {
        float pos_ref_rad;
        float vel_ref_rad_s;
        float acc_ref_rad_s2;
        float pos_tgt_rad;
        float elapsed_s;
        float duration_s;
        bool initialized;
        bool settled;
    };

    struct Reference
    {
        float pos_ref_rad;
        float vel_ref_rad_s;
        float acc_ref_rad_s2;
    };

    /** @brief 载入规划参数并计算 FIR 窗口长度；首次使用前还需 reset()。 */
    void initialize(const Config& cfg);
    /** @brief 以当前位置建立静止参考并刷满 FIR 缓冲，单位 rad。 */
    void reset(float pos_rad);
    /** @brief 撤销当前轨迹，下一次位置控制前需重新 reset()。 */
    void invalidate();
    /** @brief 推进一拍梯形规划与 FIR 滑动平均，速度上限单位 rad/s。 */
    /** @pre Axis 已在进入位置模式时检查 initialized，必要时调用 reset()。 */
    bool update(float pos_tgt_rad, float vel_lim_rad_s, Reference& ref);
    /** @brief 读取规划状态，不推进轨迹。 */
    const State& state() const;
    Config& config()
    {
        return cfg_;
    }

private:
    static float clamp(float value, float minimum, float maximum);

    Config cfg_{};
    State state_{};
    float fir_pos_buf_[max_fir_samples]{};
    float fir_vel_buf_[max_fir_samples]{};
    double fir_pos_sum_{};
    double fir_vel_sum_{};
    float fir_origin_{};
    float trap_pos_rad_{};
    float trap_vel_rad_s_{};
    unsigned int window_n_{1U};
    unsigned int fir_idx_{};
    unsigned int settled_ticks_{};
    bool config_valid_{};
};

/**
 * @brief ODrive TrapTraj 思路的梯形轨迹；短距离自动退化为三角速度曲线。
 * @note 算法参考 ODrive Robotics TrapTraj（MIT License），单位为 rad、rad/s、rad/s²。
 *       梯形轨迹的实现在 tests/trapezoid_trajectory.cpp，供独立测试使用。
 */
class TrapezoidTrajectory
{
public:
    struct Config
    {
        float dt_s;                   ///< 更新周期，单位 s。
        float acc_lim_rad_s2;         ///< 最大加速度，单位 rad/s²。
        float dec_lim_rad_s2;         ///< 最大减速度，单位 rad/s²。
        float vel_lim_rad_s{1800.0f}; ///< 轨迹巡航速度，单位 rad/s。
    };

    struct State
    {
        float pos_ref_rad;
        float vel_ref_rad_s;
        float acc_ref_rad_s2;
        float pos_tgt_rad;
        float elapsed_s;
        float duration_s;
        bool initialized;
        bool settled;
    };

    struct Reference
    {
        float pos_ref_rad;
        float vel_ref_rad_s;
        float acc_ref_rad_s2;
    };

    /** @brief 载入规划参数并撤销旧轨迹。 */
    void initialize(const Config& cfg);
    /** @brief 以当前机械位置和速度建立参考，单位 rad、rad/s。 */
    void reset(float pos_rad, float vel_rad_s = 0.0f);
    /** @brief 撤销当前规划，停止继续推进。 */
    void invalidate();
    /** @brief 目标或速度限制改变时重规划，再推进一拍；单位为 rad 和 rad/s。 */
    bool update(float pos_tgt_rad, float vel_lim_rad_s, Reference& ref);

    Config cfg{};
    State state{};

private:
    bool plan(float pos_tgt_rad, float vel_lim_rad_s);
    Reference evaluate(float time_s) const;

    float start_pos_rad_{};
    float initial_vel_rad_s_{};
    float accel_rad_s2_{};
    float cruise_vel_rad_s_{};
    float decel_rad_s2_{};
    float accel_time_s_{};
    float cruise_time_s_{};
    float decel_time_s_{};
    float accel_end_pos_rad_{};
    float planned_vel_lim_rad_s_{};
    float planned_acc_lim_rad_s2_{}, planned_dec_lim_rad_s2_{};
    bool plan_valid_{};
};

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
    static constexpr uint8_t phase_oc_glitch_ticks = 3U;      ///< 1.30 A 硬过流连续去抖拍数（30 kHz 下 100 μs）。
    static constexpr float phase_instant_trip_a = 1.45f;      ///< 严重短路瞬时单拍跳闸阈值，单位 A。
    static constexpr uint32_t hard_oc_auto_clear_ms = 500U;   ///< 偶发硬过流自动冷却清除时间，单位 ms。
    static constexpr uint32_t hard_oc_strike_window_ms = 5000U; ///< 连续硬过流计数窗口，单位 ms。
    static constexpr uint8_t hard_oc_max_strikes = 3U;        ///< 窗口内达到该次数后永久锁死，需手动清故障。
    struct Config
    {
        volatile float curr_lim_a{1.0f};
        volatile uint16_t oc_time_ms{800U};
        volatile float vel_lim_rad_s{1800.0f};
        volatile float vel_ramp_rate_rad_s2{}; ///< 0 直接给定，大于 0 时限制速度给定变化率。
        volatile float pos_filter_bw_hz{4.0f}; ///< 位置二阶临界阻尼滤波带宽（Hz）；0=点到点 S 曲线，推荐 3~10 Hz。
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

    /** @brief 二阶临界阻尼位置滤波器状态（用于平滑低频阶梯流位置指令）。 */
    struct PosFilter
    {
        float pos_ref_rad{};    ///< 滤波后的位置参考，单位 rad。
        float vel_ref_rad_s{};  ///< 滤波后的速度前馈，单位 rad/s。
        float acc_ref_rad_s2{}; ///< 当前参考加速度，单位 rad/s²。
        float last_tgt_rad{};   ///< 上一拍输入目标位置，用于检测新目标退出保持。
        bool initialized{};     ///< 是否已从当前实际位置建立初值。
        bool settled{};         ///< 是否已收敛到位且速度接近零。
    };

    Config config{};
    Command command{};
    Estimate estimate{};
    Runtime runtime{};
    PositionHold pos_hold{};
    PosFilter pos_filter{};
    Encoder encoder{};
    CurrentSense current_sense{};
    Foc foc{};
    Controller controller{};
    SCurveTrajectory trajectory_{};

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
    uint32_t hard_oc_trip_ms_{}, hard_oc_window_start_ms_{};
    uint8_t phase_oc_ticks_{}, hard_oc_strikes_{};
    bool hard_oc_latched_{};
    float velocity_ramp_ref_{};
};
extern Axis axis;
