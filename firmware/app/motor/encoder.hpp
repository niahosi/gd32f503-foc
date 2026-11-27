#pragma once

#include <stdint.h>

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
