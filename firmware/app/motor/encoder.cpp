#include "encoder.hpp"
#include "motor_config.hpp"
#include <algorithm>
#include <cmath>

namespace
{
constexpr float two_pi = 6.28318530717958647692f;
constexpr uint32_t update_hz = 5000U;
/* 3 极对数、4096 CPR 的 Q0.32 电角度单计数步进为 3 × 2^20。 */
constexpr uint32_t phase_per_count = 0x00300000U;
} // namespace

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

bool RotorCalibration::start(uint16_t count, uint32_t index_events, float current_limit_a)
{
    if (!std::isfinite(current_limit_a) || current_limit_a <= 0 || current_limit_a > 1 ||
        !std::isfinite(config.current_a) || config.current_a <= 0 ||
        config.current_a > motor_limits::current_reference_max_a || !std::isfinite(config.ramp_a_s) ||
        config.ramp_a_s <= 0 || config.ramp_a_s > 10 || config.search_hz < 1U || config.search_hz > 100U ||
        config.align_ms < 100U || config.align_ms > 1000U)
    {
        return false;
    }
    active_ = config;
    active_.current_a = std::min(active_.current_a, current_limit_a);
    step_ = static_cast<uint32_t>((uint64_t{1} << 32U) * active_.search_hz / update_hz);
    sweep_limit_ = 10U * update_hz / active_.search_hz;
    ticks_ = sweep_ticks_ = 0U;
    initial_index_ = index_events;
    last_count_ = count;
    movement_ = 0;
    search_direction_ = 1;
    status = {};
    status.state = State::Search;
    return true;
}

void RotorCalibration::cancel()
{
    if (status.state == State::Search || status.state == State::Align)
    {
        status.state = State::Idle;
    }
}

uint32_t RotorCalibration::phase(uint16_t count) const
{
    uint32_t value = (count & 4095U) * phase_per_count;
    if (status.direction < 0)
    {
        value = 0U - value;
    }
    return value - status.phase_offset;
}

void RotorCalibration::update(uint16_t count, uint32_t index_events)
{
    if (status.state != State::Search && status.state != State::Align)
    {
        return;
    }
    const uint16_t wrapped = static_cast<uint16_t>(count - last_count_);
    movement_ += wrapped < 0x8000U ? static_cast<int32_t>(wrapped) : static_cast<int32_t>(wrapped) - 65536;
    last_count_ = count;
    status.current_a = std::min(active_.current_a, status.current_a + active_.ramp_a_s / update_hz);
    if (status.state == State::Search)
    {
        status.index_events = index_events - initial_index_;
        /* G491 固定正方向；F503 在同向扫描段用实际位移识别 AB 方向，拒绝静止时的伪 Z。 */
        if (status.index_events >= 2U && (movement_ >= 2048 || movement_ <= -2048))
        {
            status.direction = (movement_ > 0) == (search_direction_ > 0) ? 1 : -1;
            status.state = State::Align;
            ticks_ = 0U;
            return;
        }
        if (++ticks_ >= 3U * update_hz)
        {
            status.error = movement_ == 0 ? NoResponse : Timeout;
            status.state = State::Failed;
            return;
        }
        status.phase += search_direction_ > 0 ? step_ : 0U - step_;
        if (++sweep_ticks_ >= sweep_limit_)
        {
            sweep_ticks_ = 0U;
            movement_ = 0;
            initial_index_ = index_events;
            search_direction_ = -search_direction_;
        }
        return;
    }
    /* 沿最短方向把虚拟电角度拉回零，再保持 G491 的对齐时间。 */
    if (status.phase != 0U)
    {
        const bool negative = status.phase >= 0x80000000U;
        const uint32_t distance = negative ? 0U - status.phase : status.phase;
        status.phase = distance <= step_ ? 0U : (negative ? status.phase + step_ : status.phase - step_);
        return;
    }
    if (++ticks_ >= active_.align_ms * (update_hz / 1000U))
    {
        const uint32_t raw = (count & 4095U) * phase_per_count;
        status.phase_offset = status.direction < 0 ? 0U - raw : raw;
        status.state = State::Ready;
    }
}
