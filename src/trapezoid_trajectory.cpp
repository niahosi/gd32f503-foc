#include "trajectory.hpp"

void TrapezoidTrajectory::initialize(const Config& config)
{
    cfg = config;
    state_ = {};
    plan_valid_ = false;
}

void TrapezoidTrajectory::reset(float pos_rad, float vel_rad_s)
{
    state_ = {pos_rad, vel_rad_s, 0.0f, pos_rad, 0.0f, 0.0f, true, vel_rad_s == 0.0f};
    plan_valid_ = false;
}

void TrapezoidTrajectory::invalidate()
{
    state_ = {};
    plan_valid_ = false;
}

bool TrapezoidTrajectory::update(float pos_tgt_rad, float vel_lim_rad_s, Reference& ref)
{
    if (!state_.initialized || !__builtin_isfinite(cfg.dt_s) || cfg.dt_s <= 0 ||
        !__builtin_isfinite(cfg.acc_lim_rad_s2) || cfg.acc_lim_rad_s2 <= 0 ||
        !__builtin_isfinite(cfg.dec_lim_rad_s2) || cfg.dec_lim_rad_s2 <= 0 ||
        !__builtin_isfinite(cfg.vel_lim_rad_s) || cfg.vel_lim_rad_s <= 0 ||
        !__builtin_isfinite(vel_lim_rad_s) || vel_lim_rad_s <= 0 ||
        !__builtin_isfinite(state_.pos_ref_rad) || !__builtin_isfinite(state_.vel_ref_rad_s))
    {
        ref = {};
        return false;
    }

    vel_lim_rad_s = __builtin_fminf(vel_lim_rad_s, cfg.vel_lim_rad_s);
    if (!plan_valid_ || pos_tgt_rad != state_.pos_tgt_rad ||
        vel_lim_rad_s != planned_vel_lim_rad_s_ || cfg.acc_lim_rad_s2 != planned_acc_lim_rad_s2_ ||
        cfg.dec_lim_rad_s2 != planned_dec_lim_rad_s2_)
    {
        if (!plan(pos_tgt_rad, vel_lim_rad_s))
        {
            ref = {};
            return false;
        }
    }

    state_.elapsed_s = clamp(state_.elapsed_s + cfg.dt_s, 0.0f, state_.duration_s);
    ref = evaluate(state_.elapsed_s);
    state_.pos_ref_rad = ref.pos_ref_rad;
    state_.vel_ref_rad_s = ref.vel_ref_rad_s;
    state_.acc_ref_rad_s2 = ref.acc_ref_rad_s2;
    state_.settled = state_.elapsed_s >= state_.duration_s;
    return true;
}

const TrapezoidTrajectory::State& TrapezoidTrajectory::state() const
{
    return state_;
}

/* 内部规划与三段轨迹计算。 */
float TrapezoidTrajectory::clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

float TrapezoidTrajectory::sign(float value)
{
    return __builtin_signbit(value) ? -1.0f : 1.0f;
}

bool TrapezoidTrajectory::plan(float pos_tgt_rad, float vel_lim_rad_s)
{
    if (vel_lim_rad_s <= 0.0f || !__builtin_isfinite(pos_tgt_rad) ||
        !__builtin_isfinite(vel_lim_rad_s))
    {
        return false;
    }

    const float displacement_rad = pos_tgt_rad - state_.pos_ref_rad;
    const float initial_vel_rad_s = state_.vel_ref_rad_s;
    const float stop_dist_rad = initial_vel_rad_s * initial_vel_rad_s / (2.0f * cfg.dec_lim_rad_s2);
    const float stop_displacement_rad = sign(initial_vel_rad_s) * stop_dist_rad;
    const float direction = sign(displacement_rad - stop_displacement_rad);

    float accel_rad_s2 = direction * cfg.acc_lim_rad_s2;
    const float decel_rad_s2 = -direction * cfg.dec_lim_rad_s2;
    float cruise_vel_rad_s = direction * vel_lim_rad_s;

    /* 初速度已经超过巡航速度时，第一段先减速到巡航速度。 */
    if (direction * initial_vel_rad_s > direction * cruise_vel_rad_s)
    {
        accel_rad_s2 = -direction * cfg.acc_lim_rad_s2;
    }

    float accel_time_s = (cruise_vel_rad_s - initial_vel_rad_s) / accel_rad_s2;
    float decel_time_s = -cruise_vel_rad_s / decel_rad_s2;
    const float min_displacement_rad =
        0.5f * accel_time_s * (cruise_vel_rad_s + initial_vel_rad_s) +
        0.5f * decel_time_s * cruise_vel_rad_s;
    float cruise_time_s;

    if (direction * displacement_rad < direction * min_displacement_rad)
    {
        /* 距离不足以达到速度上限，退化为没有匀速段的三角速度曲线。 */
        const float peak_vel_sq = (decel_rad_s2 * initial_vel_rad_s * initial_vel_rad_s +
                                   2.0f * accel_rad_s2 * decel_rad_s2 * displacement_rad) /
                                  (decel_rad_s2 - accel_rad_s2);
        cruise_vel_rad_s = direction * __builtin_sqrtf(__builtin_fmaxf(peak_vel_sq, 0.0f));
        accel_time_s = __builtin_fmaxf((cruise_vel_rad_s - initial_vel_rad_s) / accel_rad_s2, 0.0f);
        decel_time_s = __builtin_fmaxf(-cruise_vel_rad_s / decel_rad_s2, 0.0f);
        cruise_time_s = 0.0f;
    }
    else
    {
        cruise_time_s = (displacement_rad - min_displacement_rad) / cruise_vel_rad_s;
    }

    const float duration_s = accel_time_s + cruise_time_s + decel_time_s;
    if (!__builtin_isfinite(duration_s) || duration_s < 0.0f)
    {
        return false;
    }

    start_pos_rad_ = state_.pos_ref_rad;
    initial_vel_rad_s_ = initial_vel_rad_s;
    accel_rad_s2_ = accel_rad_s2;
    cruise_vel_rad_s_ = cruise_vel_rad_s;
    decel_rad_s2_ = decel_rad_s2;
    accel_time_s_ = accel_time_s;
    cruise_time_s_ = cruise_time_s;
    decel_time_s_ = decel_time_s;
    accel_end_pos_rad_ = start_pos_rad_ + initial_vel_rad_s_ * accel_time_s_ +
                         0.5f * accel_rad_s2_ * accel_time_s_ * accel_time_s_;
    planned_vel_lim_rad_s_ = vel_lim_rad_s;
    planned_acc_lim_rad_s2_ = cfg.acc_lim_rad_s2;
    planned_dec_lim_rad_s2_ = cfg.dec_lim_rad_s2;
    state_.pos_tgt_rad = pos_tgt_rad;
    state_.elapsed_s = 0.0f;
    state_.duration_s = duration_s;
    state_.settled = duration_s == 0.0f;
    plan_valid_ = true;
    return true;
}

TrapezoidTrajectory::Reference TrapezoidTrajectory::evaluate(float time_s) const
{
    const float t = clamp(time_s, 0.0f, state_.duration_s);
    if (t < accel_time_s_)
    {
        return {
            start_pos_rad_ + initial_vel_rad_s_ * t + 0.5f * accel_rad_s2_ * t * t,
            initial_vel_rad_s_ + accel_rad_s2_ * t,
            accel_rad_s2_,
        };
    }

    if (t < accel_time_s_ + cruise_time_s_)
    {
        const float cruise_elapsed_s = t - accel_time_s_;
        return {
            accel_end_pos_rad_ + cruise_vel_rad_s_ * cruise_elapsed_s,
            cruise_vel_rad_s_,
            0.0f,
        };
    }

    if (t < state_.duration_s)
    {
        const float time_to_end_s = t - state_.duration_s;
        return {
            state_.pos_tgt_rad + 0.5f * decel_rad_s2_ * time_to_end_s * time_to_end_s,
            decel_rad_s2_ * time_to_end_s,
            decel_rad_s2_,
        };
    }

    return {state_.pos_tgt_rad, 0.0f, 0.0f};
}
