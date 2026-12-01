#pragma once

#include <stdint.h>

/** @brief 一次 ADC 观测，三相顺序固定为 SOA、SOB、SOC。 */
struct AdcSample
{
    uint16_t phase[3];
    uint16_t vbus;
};

/** @brief 原始采样到电压、电流的换算；不依赖 MCU，也不操作功率级。 */
class CurrentSense
{
public:
    struct Config
    {
        float adc_reference_v;
        float mirror_ratio;
        float sense_upper_ohm;
        float sense_lower_ohm;
        float vbus_upper_ohm;
        float vbus_lower_ohm;
        uint16_t settle_samples;
        uint16_t baseline_samples;
    };

    enum class State : uint8_t
    {
        Idle = 0,
        Settling,
        Sampling,
        Observing,
        Calibrating,
        Ready,
        CalibrationFailed,
    };

    struct Measurement
    {
        AdcSample raw{};
        float pin_voltage_v[3]{}; ///< SOA、SOB、SOC 引脚电压。
        float nominal_current_a[3]{}; ///< 按芯片公式换算的 LS 检测电流，尚不可用于控制。
        uint16_t baseline_count[3]{}; ///< 休眠状态下的平均基线，不是运行零偏。
        float baseline_delta_a[3]{};  ///< 相对休眠基线的变化量，仅用于观测。
        float vbus_v{};
        uint16_t vbus_mv{};
        uint16_t baseline_samples{};
        uint8_t rail_mask{}; ///< 位 0/1/2 为相输入，位 3 为母线；表示碰到 ADC 端点。
        bool current_valid{};       ///< A/B 标定后且未碰 ADC 端点时有效；C 只观测。
        uint16_t offset_count[3]{}; ///< 驱动唤醒、三相禁能时重新标定的运行零偏。
        float current_a[3]{}; ///< A/B 为闭环反馈，C 为实测观测；正方向为驱动流向绕组，不截断。
        uint16_t calibration_samples{};
    };

    /** @brief 仅启动前调用，电阻、参考电压和平均样本数必须为正。 */
    void initialize(const Config& config);
    /** @brief 每次完整序列完成后调用；休眠基线只计算一次，不随输入漂移。 */
    void observe(const AdcSample& sample);
    void startCalibration();
    void invalidateCalibration();

    State state{State::Idle};
    Measurement measurement{};

private:
    Config config_{};
    float volt_per_count_{};
    float ampere_per_count_{};
    float nominal_zero_count_{};
    float vbus_volt_per_count_{};
    uint16_t settle_remaining_{};
    uint32_t baseline_sum_[3]{};
    uint16_t calibration_wait_{};
    uint32_t calibration_sum_[3]{};
    uint16_t calibration_min_[3]{};
    uint16_t calibration_max_[3]{};
};

/** @brief 移植 G491 的搜 Z、回零、保持对齐流程；由 30 kHz 路径分频到 5 kHz 调用。 */
class RotorCalibration
{
public:
    enum class State : uint32_t { Idle, Search, Align, Ready, Failed };
    enum Error : uint32_t { None=0, Timeout=1, NoResponse=2 };
    struct Config
    {
        float current_a{0.70f};
        float ramp_a_s{3.0f};
        uint32_t search_hz{20U};
        uint32_t align_ms{300U};
    };
    struct Status
    {
        State state{State::Idle};
        uint32_t error{}, phase{}, phase_offset{}, index_events{};
        int32_t direction{};
        float current_a{};
    };
    bool start(uint16_t count, uint32_t index_events, float current_limit_a = 1.0f);
    void update(uint16_t count, uint32_t index_events);
    void cancel();
    uint32_t phase(uint16_t count) const;
    Config config{};
    Status status{};
private:
    Config active_{};
    uint32_t step_{}, ticks_{}, sweep_ticks_{}, sweep_limit_{}, initial_index_{};
    uint16_t last_count_{};
    int32_t movement_{}, search_direction_{1};
};

/** @brief 沿用 O30i 的位置 PLL，接收 F503 16 位自由运行计数器的观测值。 */
class Encoder
{
public:
    struct Config
    {
        float dt;            ///< 估算周期，单位 s。
        float pll_bw;        ///< PLL 带宽，单位 rad/s。
        uint32_t cpr;        ///< AB 四倍频后每电机机械圈的计数。
        uint32_t pole_pairs; ///< 电机极对数。
    };

    struct Estimate
    {
        uint16_t raw_count;  ///< TIMER2 当前原始计数。
        int32_t delta_count; ///< 处理 16 位回绕后的本拍增量。
        int64_t count;       ///< 相对观测启动位置的累计计数。
        float pos_rad;       ///< PLL 估算的电机轴机械位置，单位 rad。
        float vel_rad_s;     ///< PLL 估算的电机轴机械速度，单位 rad/s。
        uint32_t uncalibrated_phase_q32; ///< 相对启动点的电角相位，未标定，不能用于闭环驱动。
        uint32_t index_events;    ///< 接受的 Z 相上升沿数量。
        uint16_t index_raw_count; ///< 最近一次 Z 相到来时读取的 TIMER2 计数。
    };

    /** @brief 配置来自应用层：dt 固定，cpr 为 2 的幂；以 initial_count 建立相对零点。 */
    void initialize(const Config& cfg, uint16_t initial_count);

    /** @brief 每 dt 调用一次，相邻采样间的真实位移绝对值必须小于 32768 计数。 */
    void updateEstimate(uint16_t count);

    /** @brief 只记录 Z 相事件，不复位计数器、不进行电角度校准。 */
    void recordIndex(uint16_t count)
    {
        /* Z 中断只写自己的字段，较高优先级的估算中断不改这两个字段。 */
        estimate.index_raw_count = count;
        ++estimate.index_events;
    }

    Estimate estimate{};
    RotorCalibration calibration{}; ///< 搜 Z、方向和电角度偏置，跟随编码器生命周期。

private:
    Config config_{};
    float pll_kp_{};
    float pll_ki_{};
    float rad_per_count_{};
    float pos_err_count_{};
    float vel_count_{};
    uint32_t phase_per_count_{};
};

struct PwmDuty
{
    float phase[3];
};

/** @brief 支持固定或递推参考角的电压调制与电流内环，不依赖 MCU 或已标定编码器。 */
class Foc
{
public:
    struct Config
    {
        float kp{0.005f};           ///< 沿用 G491，归一化电压/A。
        float ki{600.0f};           ///< 沿用 G491，归一化电压/(A·s)。
        float integral_limit{1.0f}; ///< G491 的归一化积分上限。
        float aw{12500.0f};         ///< 沿用 G491 的积分回算系数。
    };
    Config cfg{};
    float id_ref_a{}, iq_ref_a{}; ///< 本拍实际使用的 d/q 电流目标。
    float id_a{}, iq_a{}, ud_mod{}, uq_mod{};
    uint32_t phase_q32{};
    float angle_rad{};                    ///< 本拍控制电角度。
    float ud_v{}, uq_v{};                 ///< 最终输出的物理 d/q 电压。
    float id_integral_{}, iq_integral_{}; ///< PI 积分观测值，运行中只读。
    bool limited{};
    float maximum_duty{1.0f}; ///< 当前模式允许的最大占空比。
    float voltage_limit_v{};  ///< 当前调制度和母线允许的电压矢量上限。
    void reset(float angle_rad);
    void setAngle(float angle_rad);
    /** @brief 从 Q0.32 相位计算正余弦，固定阶数多项式，不调用实时库三角函数。 */
    void setPhase(uint32_t phase);
    bool voltage(float ud_v, float uq_v, float vbus_v, PwmDuty& duty);
    bool current(const float phase_a[3], float id_ref, float iq_ref, float vbus_v, PwmDuty& duty);

private:
    float sine_{}, cosine_{1.0f};
    bool modulate(float ud, float uq, float limit, PwmDuty& duty);
};

/**
 * @file controller.hpp
 * @brief 电流、速度和位置模式的级联外环控制器。
 */

class Controller
{
public:
    /** @brief 闭环控制模式，电流模式直接给定 q 轴电流。 */
    enum class Mode : unsigned char
    {
        Current = 0U, ///< 直接发布 q 轴电流目标，等价于简化的转矩模式。
        Velocity,
        Position,
    };

    /** @brief 由 Axis 决定位置窗口阶段；进入时一次性切为上一拍 Iq 的 10%。 */
    enum class Hold : unsigned char
    {
        Off,
        Enter,
        Active,
    };

    struct Config
    {
        float dt;                  ///< 外环周期，单位 s。
        volatile float pos_gain;   ///< 位置误差到速度目标的比例增益。
        volatile float vel_gain;   ///< 速度误差到电流目标的比例增益。
        volatile float vel_i_gain; ///< 速度环积分增益。
        float aw_gain;             ///< 输出饱和后的抗积分饱和增益。
    };

    /** @brief 单拍控制目标与限幅，位置和速度单位分别为 rad、rad/s。 */
    struct Input
    {
        Mode mode;
        float pos_ref_rad;
        float vel_tgt_rad_s;
        float vel_ff_rad_s;
        float iq_tgt_a;
        float iq_ff_a;
        float vel_lim_rad_s;
        float curr_lim_a;
        Hold hold{Hold::Off}; ///< 窗口保持时旁路位置 P、速度 P 和误差积分，保留电流偏置及饱和回算。
        float pos_deadband_rad{0.0f}; ///< 位置死区半宽，电机轴 rad；0 表示正常轨迹跟随，不使用死区。
    };

    /** @brief 外环实际计算的速度参考和 q 轴电流，不转发固定零值和输入限幅。 */
    struct Output
    {
        float vel_ref_rad_s;
        float iq_ref_a; ///< 位置/速度外环计算或电流模式限幅后的 q 轴目标。
    };

    /* 通信在屏蔽中断时更新增益；启动时在控制中断开启前载入 Flash。 */
    Config cfg{};
    Output output{};     ///< 最近一次外环计算结果，通过 axis.controller.output 观察。
    float vel_integ_a{}; ///< 正常时是速度积分，Holding 时是降流后的电流偏置，单位 A。

    /** @brief 初始化控制器参数并清除积分状态。 */
    void initialize(const Config& cfg);

    /** @brief 清除速度环积分；output 保留最近一次计算结果。 */
    void reset();

    /**
     * @brief 周期性执行电流、速度或位置模式控制更新
     * @param in 目标与限幅输入
     * @param pos_rad 机械位置反馈，rad
     * @param vel_rad_s 机械速度反馈，rad/s
     * @note 结果保存到 output，失败时清零。
     * @pre Axis 已检查电流上限，位置和速度模式也已检查速度上限。
     * @return true 计算成功，false 控制模式无效。
     */
    bool update(const Input& in, float pos_rad, float vel_rad_s);
};

/**
 * @file motor_config.hpp
 * @brief 单轴控制频率、保护限幅、ADC 采样参数与 PWM 同步采样窗口配置。
 */


namespace control_config
{
/* PWM、同步 ADC 和 FOC 使用同一个周期，避免修改频率后积分和角度仍按旧周期计算。 */
inline constexpr uint32_t frequency_hz = 30000U;
inline constexpr uint32_t ticks_per_ms = 30U; // 每毫秒执行 30 个控制周期。
inline constexpr float period_s = 1.0f / 30000.0f;
inline constexpr uint32_t guard_feed_samples = 30U; // 每 1 ms 喂一次看门狗。
static_assert(frequency_hz % 5000U == 0U, "控制频率必须整除编码器校准的 5 kHz 时基");
static_assert(ticks_per_ms * 1000U == frequency_hz, "每毫秒拍数必须与控制频率一致");
static_assert(period_s == 1.0f / frequency_hz, "控制周期必须与控制频率一致");
static_assert(guard_feed_samples == ticks_per_ms, "看门狗喂狗间隔必须为 1 ms");
} // namespace control_config

namespace motor_limits
{
/* 电压不使用固定小幅值上限，由母线、调制范围和 ADC 窗口共同限制。 */
inline constexpr float modulation_max = 0.90f;
inline constexpr float current_reference_max_a = 1.0f;
/* 原理图采样理论范围约 ±1.45 A，留出电流镜和 ADC 端点裕量。不是电机连续额定电流。 */
inline constexpr float phase_trip_a = 1.30f;
/* MP6543H 工作上限 22 V；这里只定义输入保护范围，不改变电机额定 12 V。 */
inline constexpr float bus_min_v = 6.0f;
inline constexpr float bus_max_v = 20.0f;
} // namespace motor_limits

namespace adc_config
{
/* LH16U-RCB-V1.4 第 4～8 页：SO 输出上下各 9.1 kΩ，母线上 15 kΩ、下 1 kΩ。
 * MP6543H 手册式 (1)：VSOUT = VREF + (RREF × ILOAD) / 4000。
 * 这里的 RREF 是上下电阻并联值 4.55 kΩ，不能套用 G491 的 3.6 kΩ。 */
inline constexpr CurrentSense::Config hardware{
    3.3f, 4000.0f, 9100.0f, 9100.0f, 15000.0f, 1000.0f, 360U, 1024U,
};

/* 30 kHz 同步采样；建立期 360 拍为 12 ms，平均 1024 拍约 34.13 ms。 */
inline constexpr uint32_t sample_hz = control_config::frequency_hz;
static_assert(hardware.settle_samples == 12U * control_config::ticks_per_ms, "ADC 建立期必须为 12 ms");
} // namespace adc_config

namespace pwm_config
{
inline constexpr uint32_t timer_clock_hz = 252000000U;
inline constexpr uint32_t frequency_hz = 30000U;
inline constexpr uint32_t period_ticks = 4200U;          // 中心对齐半周期为 252 MHz / (2 × 30 kHz)。
inline constexpr uint32_t neutral_compare_ticks = 2100U; // 50% 占空比对应半个 ARR。
inline constexpr uint32_t sample_guard_ticks = 252U;     // ADC 转换结束后留 1 μs 裕量。
inline constexpr uint32_t commit_guard_ticks = 756U;     // 写入四路影子寄存器前留 3 μs 裕量。
/* offset 取 120（0.48 μs 对应 3τ）～296（1.17 μs 对应 7τ），其中 MP6543H 开关延迟加死区为 0.14 μs，主频为 252 MHz。 */
inline constexpr uint32_t default_sample_offset_ticks = 150U;
inline constexpr uint32_t sample_end_margin_ticks = 74U; // 上数半周期顶部预留约 0.29 μs。
inline constexpr uint32_t sample_trigger_ticks = 2250U;  // 中性比较值加默认采样偏移。

/* 双 ADC 并行注入两拍耗时 2 × (28.5 + 12.5) = 82 个 ADC 周期，对应 82 × 6 个定时器计数，约 1.95 μs。 */
inline constexpr uint32_t current_conversion_ticks = 492U;
inline constexpr uint32_t available_window_ticks = 4050U; // 完整周期减去中性比较值和触发计数。
static_assert(frequency_hz == adc_config::sample_hz, "PWM 频率必须与同步采样频率一致");
static_assert(2U * period_ticks * frequency_hz == timer_clock_hz, "PWM 计数必须与定时器时钟和频率一致");
static_assert(2U * neutral_compare_ticks == period_ticks, "中性比较值必须对应 50% 占空比");
static_assert(sample_guard_ticks * 1000000U == timer_clock_hz, "采样裕量必须为 1 μs");
static_assert(commit_guard_ticks == 3U * sample_guard_ticks, "提交裕量必须为 3 μs");
static_assert(sample_trigger_ticks == neutral_compare_ticks + default_sample_offset_ticks,
              "默认触发点必须等于中性比较值加默认偏移");
static_assert(sample_end_margin_ticks > 0U && sample_trigger_ticks + sample_end_margin_ticks <= period_ticks,
              "上数半周期必须容纳默认触发点和顶部裕量");
static_assert(timer_clock_hz % 42000000U == 0U && current_conversion_ticks == 82U * (timer_clock_hz / 42000000U),
              "双 ADC 转换计数必须与 42 MHz ADC 时钟一致");
static_assert(available_window_ticks == 2U * period_ticks - neutral_compare_ticks - sample_trigger_ticks,
              "采样窗口必须与 PWM 周期、中性比较值和触发点一致");
static_assert(current_conversion_ticks < available_window_ticks, "双 ADC 注入转换必须落在预留窗口内");

struct SamplingWindow
{
    uint32_t trigger_ticks;
    uint32_t available_ticks;
    bool clamped;
    bool valid;
};

constexpr SamplingWindow samplingWindow(uint32_t maximum, uint32_t offset)
{
    const uint32_t ceiling = period_ticks - sample_end_margin_ticks;
    const uint64_t desired = static_cast<uint64_t>(maximum) + offset;
    const uint32_t point = desired > ceiling ? ceiling : static_cast<uint32_t>(desired);
    if (maximum > period_ticks || offset > period_ticks)
    {
        return {point, 0U, desired > ceiling, false};
    }
    const uint32_t available = 2U * period_ticks - maximum - point;
    return {point, available, desired > ceiling,
            point >= maximum && available >= current_conversion_ticks + sample_guard_ticks};
}

constexpr uint32_t ticksToBottom(uint32_t counter, bool counting_down)
{
    return counter > period_ticks ? 0U : (counting_down ? counter : 2U * period_ticks - counter);
}

constexpr float maximumDuty(uint32_t offset)
{
    if (offset > period_ticks || offset >= period_ticks - sample_end_margin_ticks)
    {
        return 0.0f;
    }
    const uint32_t reserved = offset + current_conversion_ticks + sample_guard_ticks;
    if (reserved >= 2U * period_ticks)
    {
        return 0.0f;
    }
    const uint32_t by_window = (2U * period_ticks - reserved) / 2U;
    const uint32_t by_trigger = period_ticks - sample_end_margin_ticks - offset;
    const uint32_t limit = by_window < by_trigger ? by_window : by_trigger;
    /* 留一计数消除浮点到比较寄存器的舍入边界；偏移使中性占空比也不可用时拒绝。 */
    return limit > neutral_compare_ticks ? static_cast<float>(limit - 1U) / period_ticks : 0.0f;
}
} // namespace pwm_config
