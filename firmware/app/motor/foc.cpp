#include "foc.hpp"
#include <algorithm>
#include <cmath>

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
