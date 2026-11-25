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
