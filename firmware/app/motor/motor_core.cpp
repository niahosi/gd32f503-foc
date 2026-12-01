#include "motor_core.hpp"
#include <algorithm>
#include <cmath>

void CurrentSense::initialize(const Config& config)
{
    config_ = config;
    volt_per_count_ = config.adc_reference_v / 4095.0f;
    const float parallel_ohm = config.sense_upper_ohm * config.sense_lower_ohm /
                               (config.sense_upper_ohm + config.sense_lower_ohm);
    ampere_per_count_ = volt_per_count_ * config.mirror_ratio / parallel_ohm;
    nominal_zero_count_ =
        4095.0f * config.sense_lower_ohm / (config.sense_upper_ohm + config.sense_lower_ohm);
    vbus_volt_per_count_ =
        volt_per_count_ * (config.vbus_upper_ohm + config.vbus_lower_ohm) / config.vbus_lower_ohm;
    measurement = {};
    for (uint32_t phase = 0; phase < 3U; ++phase)
    {
        baseline_sum_[phase] = 0U;
        measurement.offset_count[phase] = 0U;
    }
    settle_remaining_ = config.settle_samples;
    state = settle_remaining_ == 0U ? State::Sampling : State::Settling;
}

void CurrentSense::observe(const AdcSample& sample)
{
    if (state == State::Idle)
    {
        return;
    }
    measurement.raw = sample;
    measurement.rail_mask = 0U;
    measurement.current_valid = false;
    for (uint32_t phase = 0; phase < 3U; ++phase)
    {
        const float raw = static_cast<float>(sample.phase[phase]);
        measurement.pin_voltage_v[phase] = raw * volt_per_count_;
        /* 正号遵循 MP6543H 的 LS 检测方向；电机相电流正方向在同步采样阶段另行核对。 */
        measurement.nominal_current_a[phase] = (raw - nominal_zero_count_) * ampere_per_count_;
        if (sample.phase[phase] == 0U || sample.phase[phase] >= 4095U)
        {
            measurement.rail_mask |= static_cast<uint8_t>(1U << phase);
        }
    }
    measurement.vbus_v = static_cast<float>(sample.vbus) * vbus_volt_per_count_;
    measurement.vbus_mv = static_cast<uint16_t>(measurement.vbus_v * 1000.0f + 0.5f);
    if (sample.vbus == 0U || sample.vbus >= 4095U)
    {
        measurement.rail_mask |= 8U;
    }

    if (state == State::Ready)
    {
        measurement.current_valid = (measurement.rail_mask & 3U) == 0U;
        for (uint32_t phase = 0; phase < 3U; ++phase)
        {
            /* 电流镜正方向是低侧回流方向，电机绕组正电流方向与其相反。 */
            measurement.current_a[phase] =
                (static_cast<float>(measurement.offset_count[phase]) - sample.phase[phase]) *
                ampere_per_count_;
        }
        return;
    }
    if (state == State::Calibrating)
    {
        if (calibration_wait_ != 0U)
        {
            --calibration_wait_;
            return;
        }
        for (uint32_t phase = 0; phase < 3U; ++phase)
        {
            const uint16_t raw = sample.phase[phase];
            calibration_sum_[phase] += raw;
            if (raw < calibration_min_[phase])
            {
                calibration_min_[phase] = raw;
            }
            if (raw > calibration_max_[phase])
            {
                calibration_max_[phase] = raw;
            }
        }
        if (++measurement.calibration_samples == config_.baseline_samples)
        {
            bool valid = true;
            for (uint32_t phase = 0; phase < 3U; ++phase)
            {
                const uint16_t offset = static_cast<uint16_t>(
                    (calibration_sum_[phase] + config_.baseline_samples / 2U) /
                    config_.baseline_samples);
                measurement.offset_count[phase] = offset;
                /* 拒绝偏离半参考超过 256 计数，或平均期间峰峰值超过 32 计数的零偏。 */
                /* C 零偏照常记录，但只由 A/B 决定闭环标定能否通过。 */
                if (phase < 2U)
                {
                    valid = valid && __builtin_fabsf(offset - nominal_zero_count_) <= 256.0f &&
                            calibration_max_[phase] - calibration_min_[phase] <= 32;
                }
            }
            state = valid ? State::Ready : State::CalibrationFailed;
        }
        return;
    }
    if (state == State::CalibrationFailed)
    {
        return;
    }
    if (state == State::Settling)
    {
        if (--settle_remaining_ == 0U)
        {
            state = State::Sampling;
        }
        return;
    }
    if (state == State::Sampling)
    {
        for (uint32_t phase = 0; phase < 3U; ++phase)
        {
            baseline_sum_[phase] += sample.phase[phase];
        }
        if (++measurement.baseline_samples == config_.baseline_samples)
        {
            for (uint32_t phase = 0; phase < 3U; ++phase)
            {
                measurement.baseline_count[phase] =
                    static_cast<uint16_t>((baseline_sum_[phase] + config_.baseline_samples / 2U) /
                                          config_.baseline_samples);
            }
            state = State::Observing;
        }
        return;
    }
    for (uint32_t phase = 0; phase < 3U; ++phase)
    {
        const int32_t delta = static_cast<int32_t>(sample.phase[phase]) -
                              static_cast<int32_t>(measurement.baseline_count[phase]);
        measurement.baseline_delta_a[phase] = static_cast<float>(delta) * ampere_per_count_;
    }
}

void CurrentSense::startCalibration()
{
    measurement.current_valid = false;
    measurement.calibration_samples = 0U;
    calibration_wait_ = config_.settle_samples;
    for (uint32_t phase = 0; phase < 3U; ++phase)
    {
        calibration_sum_[phase] = 0U;
        calibration_min_[phase] = 4095U;
        calibration_max_[phase] = 0U;
        measurement.current_a[phase] = 0.0f;
    }
    state = State::Calibrating;
}

void CurrentSense::invalidateCalibration()
{
    measurement.current_valid = false;
    for (float &current : measurement.current_a)
    {
        current = 0.0f;
    }
    if (state == State::Ready || state == State::Calibrating || state == State::CalibrationFailed)
    {
        state = State::Observing;
    }
}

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

namespace
{
constexpr float dt = control_config::period_s;
constexpr float inv_sqrt3 = 0.57735026919f;
constexpr float sqrt3 = 1.73205080757f;  // 调制电压归一化使用的 √3。
constexpr float q32_to_rad = 1.4629180792671596e-9f;  // Q0.32 相位每计数对应 2π / 2^32 弧度。
} // namespace

void Foc::reset(float angle_rad)
{
    setAngle(angle_rad);
    id_integral_ = iq_integral_ = 0.0f;
    id_ref_a = iq_ref_a = id_a = iq_a = ud_mod = uq_mod = ud_v = uq_v = 0.0f;
    limited = false;
    voltage_limit_v = 0.0f;
}

void Foc::setAngle(float angle_rad)
{
    this->angle_rad = angle_rad;
    phase_q32 = 0U;
    sine_ = std::sin(angle_rad);
    cosine_ = std::cos(angle_rad);
}

void Foc::setPhase(uint32_t phase)
{
    phase_q32 = phase;
    angle_rad = static_cast<float>(phase) * q32_to_rad;
    const uint32_t quadrant = phase >> 30U;
    const uint32_t fraction = phase & 0x3fffffffU;
    const bool reflected = fraction > 0x20000000U;
    /* 利用象限和对称性把角度约束到 [0, π/4]，计算量不随转过的角度变化。 */
    const uint32_t reduced = reflected ? 0x40000000U - fraction : fraction;
    const float x = static_cast<float>(reduced) * q32_to_rad;
    const float z = x * x;
    const float s =
        x * (1.0f + z * (-1.0f / 6.0f +
                         z * (1.0f / 120.0f + z * (-1.0f / 5040.0f + z * (1.0f / 362880.0f)))));
    const float c =
        1.0f + z * (-1.0f / 2.0f +
                    z * (1.0f / 24.0f +
                         z * (-1.0f / 720.0f + z * (1.0f / 40320.0f + z * (-1.0f / 3628800.0f)))));
    const float a = reflected ? c : s;
    const float b = reflected ? s : c;
    switch (quadrant)
    {
    case 0U:
        sine_ = a;
        cosine_ = b;
        break;
    case 1U:
        sine_ = b;
        cosine_ = -a;
        break;
    case 2U:
        sine_ = -a;
        cosine_ = -b;
        break;
    default:
        sine_ = -b;
        cosine_ = a;
        break;
    }
}

bool Foc::modulate(float ud, float uq, float limit, PwmDuty& duty)
{
    if (!std::isfinite(ud) || !std::isfinite(uq) || !std::isfinite(limit) || limit <= 0.0f)
    {
        return false;
    }
    const float magnitude_sq = ud * ud + uq * uq;
    limited = magnitude_sq > limit * limit;
    if (limited)
    {
        /* 沿用 G491，未饱和时不执行平方根。 */
        const float scale = limit / std::sqrt(magnitude_sq);
        ud *= scale;
        uq *= scale;
    }
    ud_mod = ud;
    uq_mod = uq;
    const float alpha = ud * cosine_ - uq * sine_;
    const float beta = ud * sine_ + uq * cosine_;
    duty.phase[0] = alpha * inv_sqrt3;
    duty.phase[1] = -0.5f * duty.phase[0] + 0.5f * beta;
    duty.phase[2] = -0.5f * duty.phase[0] - 0.5f * beta;
    const float maximum = *std::max_element(duty.phase, duty.phase + 3);
    const float minimum = *std::min_element(duty.phase, duty.phase + 3);
    /* 小电压仍居中；大电压下整体下移共模，保留低侧采样窗口，不改变相间电压。 */
    const float common = std::min(0.5f - 0.5f * (maximum + minimum), maximum_duty - maximum);
    for (float &value : duty.phase)
    {
        value = std::clamp(value + common, 0.0f, maximum_duty);
    }
    return true;
}

bool Foc::voltage(float ud_v, float uq_v, float vbus_v, PwmDuty& duty)
{
    if (!std::isfinite(vbus_v) || vbus_v < motor_limits::bus_min_v || !std::isfinite(maximum_duty) ||
        maximum_duty <= 0.0f || maximum_duty > 1.0f)
    {
        return false;
    }
    /* 本调制约定中，物理 alpha/beta 电压 = Vbus / sqrt(3) × 归一化电压。 */
    const float scale = sqrt3 / vbus_v;
    const float limit = std::min(motor_limits::modulation_max, maximum_duty);
    voltage_limit_v = limit / scale;
    const bool ok = modulate(ud_v * scale, uq_v * scale, limit, duty);
    this->ud_v = ud_mod / scale;
    this->uq_v = uq_mod / scale;
    return ok;
}

bool Foc::current(const float phase_a[3], float id_ref, float iq_ref, float vbus_v, PwmDuty& duty)
{
    if (!std::isfinite(vbus_v) || vbus_v < motor_limits::bus_min_v || !std::isfinite(id_ref) ||
        !std::isfinite(iq_ref) || !std::isfinite(maximum_duty) || maximum_duty <= 0.0f || maximum_duty > 1.0f ||
        !std::isfinite(cfg.integral_limit) || cfg.integral_limit <= 0.0f || cfg.integral_limit > 1.0f ||
        !std::isfinite(cfg.kp) || !std::isfinite(cfg.ki) || !std::isfinite(cfg.aw) || cfg.kp < 0.0f || cfg.kp > 0.1f ||
        cfg.ki < 0.0f || cfg.ki > 600.0f || cfg.aw < 0.0f || cfg.aw > 50000.0f)
    {
        return false;
    }
    for (unsigned i = 0; i < 2; ++i)
    {
        if (!std::isfinite(phase_a[i]))
        {
            return false;
        }
    }
    /* 沿用 G491 的 A/B Clarke，实测 C 不参与反馈与有效性判断。 */
    id_ref_a = id_ref;
    iq_ref_a = iq_ref;
    const float alpha = phase_a[0];
    const float beta = (phase_a[0] + 2.0f * phase_a[1]) * inv_sqrt3;
    id_a = alpha * cosine_ + beta * sine_;
    iq_a = beta * cosine_ - alpha * sine_;
    const float ed = id_ref - id_a, eq = iq_ref - iq_a;
    const float ud = cfg.kp * ed + id_integral_;
    const float uq = cfg.kp * eq + iq_integral_;
    const float limit = std::min(motor_limits::modulation_max, maximum_duty);
    voltage_limit_v = limit * vbus_v * inv_sqrt3;
    if (!modulate(ud, uq, limit, duty))
    {
        return false;
    }
    id_integral_ = std::clamp(id_integral_ + dt * (cfg.ki * ed + cfg.aw * (ud_mod - ud)),
                              -cfg.integral_limit, cfg.integral_limit);
    iq_integral_ = std::clamp(iq_integral_ + dt * (cfg.ki * eq + cfg.aw * (uq_mod - uq)),
                              -cfg.integral_limit, cfg.integral_limit);
    ud_v = ud_mod * vbus_v * inv_sqrt3;
    uq_v = uq_mod * vbus_v * inv_sqrt3;
    return true;
}

void Controller::initialize(const Config& config)
{
    cfg = config;
    output = {};
    reset();
}

void Controller::reset()
{
    vel_integ_a = 0.0f;
}

bool Controller::update(const Input& in, float pos_rad, float vel_rad_s)
{
    /* Axis 在调用前统一处理零电流、零速度限制的停机行为。 */
    const bool holding = in.mode == Mode::Position && in.hold != Hold::Off;
    float vel_raw_rad_s = in.vel_tgt_rad_s;
    switch (in.mode)
    {
    case Mode::Current:
    {
        /* 电流模式旁路全部机械外环，直接发布 q 轴电流目标。 */
        vel_integ_a = 0.0f;
        output = {
            0.0f,
            std::clamp(in.iq_tgt_a, -in.curr_lim_a, in.curr_lim_a),
        };
        return true;
    }

    case Mode::Velocity:
        /* 速度模式直接使用输入速度目标。 */
        break;

    case Mode::Position:
    {
        if (holding)
        {
            /* 已接受机械旷量内的偏差，不再运行位置／速度微调，只保留电流环。 */
            vel_raw_rad_s = 0.0f;
        }
        else
        {
            /* 死区内接受位置偏差；死区外只纠正超出部分，边界处不突然加大出力。
             * Axis 仅在轨迹结束后给出死区，运动期间仍正常跟随轨迹与速度前馈。
             */
            float pos_err_rad = in.pos_ref_rad - pos_rad;
            pos_err_rad -= std::clamp(pos_err_rad, -in.pos_deadband_rad, in.pos_deadband_rad);
            vel_raw_rad_s = in.vel_ff_rad_s + cfg.pos_gain * pos_err_rad;
        }
        break;
    }

    default:
        reset();
        output = {};
        return false;
    }

    const float vel_ref_rad_s = std::clamp(vel_raw_rad_s, -in.vel_lim_rad_s, in.vel_lim_rad_s);

    /* 2. 速度 PI 与电流前馈生成 q 轴电流目标。 */
    const float vel_err_rad_s = vel_ref_rad_s - vel_rad_s;
    const float proportional_a = holding ? 0.0f : cfg.vel_gain * vel_err_rad_s;
    if (holding && in.hold == Hold::Enter)
    {
        /* 到位只切换一次：保持 Iq 为进入前上一拍的 10%，不做缓慢降流。
         * Active 不重复乘 0.1；退出保持时由 Axis 恢复正常积分后继续 PI。
         */
        vel_integ_a = std::clamp(output.iq_ref_a * 0.1f - in.iq_ff_a,
                                 -in.curr_lim_a, in.curr_lim_a);
    }
    const float iq_raw_a = proportional_a + vel_integ_a + in.iq_ff_a;
    const float iq_ref_a = std::clamp(iq_raw_a, -in.curr_lim_a, in.curr_lim_a);

    /* 3. 将饱和误差回算到积分器，避免退出限幅时产生大超调。 */
    /* 窗口保持只保留电流偏置，限流回算始终有效；速度模式仍正常积分。 */
    const float error_integral = holding ? 0.0f : cfg.vel_i_gain * vel_err_rad_s;
    vel_integ_a += cfg.dt * (error_integral + cfg.aw_gain * (iq_ref_a - iq_raw_a));
    vel_integ_a = std::clamp(vel_integ_a, -in.curr_lim_a, in.curr_lim_a);

    output = {
        vel_ref_rad_s,
        iq_ref_a,
    };
    return true;
}
