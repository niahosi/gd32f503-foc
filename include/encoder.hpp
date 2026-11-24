#pragma once

#include "rotor_calibration.hpp"
#include <stdint.h>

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
    void recordIndex(uint16_t count);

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
