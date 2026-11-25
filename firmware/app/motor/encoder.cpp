#include "encoder.hpp"

namespace
{
constexpr float two_pi = 6.28318530717958647692f;
}

void Encoder::initialize(const Config& cfg, uint16_t initial_count)
{
    calibration = {};
    config_ = cfg;
    pll_kp_ = 2.0f * config_.pll_bw;
    pll_ki_ = 0.25f * pll_kp_ * pll_kp_;
    rad_per_count_ = two_pi / static_cast<float>(config_.cpr);
    phase_per_count_ = config_.pole_pairs * (UINT32_MAX / config_.cpr + 1U);
    pos_err_count_ = 0.0f;
    vel_count_ = 0.0f;
    estimate = {};
    estimate.raw_count = initial_count;
}

void Encoder::updateEstimate(uint16_t count)
{
    /* 先做 16 位模差，再显式符号扩展；65535→0 为 +1，0→65535 为 -1。 */
    const uint16_t wrapped_delta = static_cast<uint16_t>(count - estimate.raw_count);
    const int32_t delta = wrapped_delta < 0x8000U ? static_cast<int32_t>(wrapped_delta)
                                                  : static_cast<int32_t>(wrapped_delta) - 0x10000;
    estimate.raw_count = count;
    estimate.delta_count = delta;
    estimate.count += delta;

    /* 沿用 O30i 的局部误差 PLL，累计位置保存在整数中，避免长时间运行损失单计数分辨率。 */
    pos_err_count_ += config_.dt * vel_count_ - static_cast<float>(delta);
    const float err = -__builtin_floorf(pos_err_count_);
    pos_err_count_ += config_.dt * pll_kp_ * err;
    vel_count_ += config_.dt * pll_ki_ * err;
    if (__builtin_fabsf(vel_count_) < 0.5f * config_.dt * pll_ki_)
    {
        vel_count_ = 0.0f;
    }

    estimate.pos_rad = (static_cast<float>(estimate.count) + pos_err_count_) * rad_per_count_;
    estimate.vel_rad_s = vel_count_ * rad_per_count_;
    const uint32_t single_turn_count = static_cast<uint32_t>(estimate.count) & (config_.cpr - 1U);
    estimate.uncalibrated_phase_q32 = single_turn_count * phase_per_count_;
}

void Encoder::recordIndex(uint16_t count)
{
    /* Z 中断只写自己的字段，较高优先级的估算中断不改这两个字段。 */
    estimate.index_raw_count = count;
    ++estimate.index_events;
}
