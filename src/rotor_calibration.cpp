#include "rotor_calibration.hpp"
#include "motor_limits.hpp"
#include <algorithm>
#include <cmath>

namespace
{
constexpr uint32_t update_hz = 5000U;
constexpr uint32_t phase_per_count = 3U * (UINT32_MAX / 4096U + 1U);
} // namespace

bool RotorCalibration::start(uint16_t count, uint32_t index_events, float current_limit_a)
{
    if (!std::isfinite(current_limit_a) || current_limit_a <= 0 || current_limit_a > 1 ||
        !std::isfinite(config.current_a) || config.current_a <= 0 ||
        config.current_a > motor_limits::current_reference_max_a || !std::isfinite(config.ramp_a_s) ||
        config.ramp_a_s <= 0 || config.ramp_a_s > 10 || config.search_hz < 1U || config.search_hz > 100U ||
        config.align_ms < 100U || config.align_ms > 1000U)
        return false;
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
        status.state = State::Idle;
}

uint32_t RotorCalibration::phase(uint16_t count) const
{
    uint32_t value = (count & 4095U) * phase_per_count;
    if (status.direction < 0)
        value = 0U - value;
    return value - status.phase_offset;
}

void RotorCalibration::update(uint16_t count, uint32_t index_events)
{
    if (status.state != State::Search && status.state != State::Align)
        return;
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
