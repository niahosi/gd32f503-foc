#include "../../firmware/app/motor/axis.hpp"

void SCurveTrajectory::initialize(const Config& cfg)
{
    cfg_ = cfg;
    config_valid_ = cfg_.dt_s > 0.0f && cfg_.acc_lim_rad_s2 > 0.0f && cfg_.jerk_lim_rad_s3 > 0.0f;
    state_ = {};
    origin_ = 0.0f;
    direction_ = 1.0f;
    profile_end_pos_rad_ = 0.0f;
    planned_vel_lim_rad_s_ = 0.0f;
    braking_ = false;
    for (Segment& segment : segments_)
    {
        segment = {};
    }
}

void SCurveTrajectory::reset(float pos_rad)
{
    state_ = {pos_rad, 0.0f, 0.0f, pos_rad, 0.0f, 0.0f, true, true};
    origin_ = pos_rad;
    direction_ = 1.0f;
    profile_end_pos_rad_ = pos_rad;
    planned_vel_lim_rad_s_ = 0.0f;
    braking_ = false;
    for (Segment& segment : segments_)
    {
        segment = {};
    }
}

void SCurveTrajectory::invalidate()
{
    state_ = {};
    origin_ = 0.0f;
    direction_ = 1.0f;
    profile_end_pos_rad_ = 0.0f;
    planned_vel_lim_rad_s_ = 0.0f;
    braking_ = false;
    for (Segment& segment : segments_)
    {
        segment = {};
    }
}

bool SCurveTrajectory::update(float pos_tgt_rad, float vel_lim_rad_s, Reference& ref)
{
    /* Axis 进入位置控制时已确保 reset()，这里保留数值及配置检查。 */
    if (!config_valid_ || vel_lim_rad_s <= 0.0f ||
        !__builtin_isfinite(pos_tgt_rad) || !__builtin_isfinite(vel_lim_rad_s))
    {
        ref = {};
        return false;
    }

    if (braking_)
    {
        state_.pos_tgt_rad = pos_tgt_rad;
        planned_vel_lim_rad_s_ = vel_lim_rad_s;
    }
    else if (pos_tgt_rad != state_.pos_tgt_rad || vel_lim_rad_s != planned_vel_lim_rad_s_)
    {
        if (!plan(pos_tgt_rad, vel_lim_rad_s))
        {
            ref = {};
            return false;
        }
    }

    if (state_.settled)
    {
        ref = {state_.pos_tgt_rad, 0.0f, 0.0f};
        return true;
    }

    state_.elapsed_s = clamp(state_.elapsed_s + cfg_.dt_s, 0.0f, state_.duration_s);
    ref = evaluate(state_.elapsed_s);
    state_.pos_ref_rad = ref.pos_ref_rad;
    state_.vel_ref_rad_s = ref.vel_ref_rad_s;
    state_.acc_ref_rad_s2 = ref.acc_ref_rad_s2;

    if (state_.elapsed_s >= state_.duration_s)
    {
        state_.pos_ref_rad = profile_end_pos_rad_;
        state_.vel_ref_rad_s = 0.0f;
        state_.acc_ref_rad_s2 = 0.0f;
        state_.elapsed_s = state_.duration_s;
        ref = {profile_end_pos_rad_, 0.0f, 0.0f};
        if (braking_)
        {
            const float pending_pos_tgt_rad = state_.pos_tgt_rad;
            const float pending_vel_lim_rad_s = planned_vel_lim_rad_s_;
            braking_ = false;
            if (!plan(pending_pos_tgt_rad, pending_vel_lim_rad_s))
            {
                ref = {};
                return false;
            }
        }
        else
        {
            state_.pos_ref_rad = state_.pos_tgt_rad;
            state_.settled = true;
            ref.pos_ref_rad = state_.pos_ref_rad;
        }
    }
    return true;
}

const SCurveTrajectory::State& SCurveTrajectory::state() const
{
    return state_;
}

/* 内部规划与分段轨迹计算。 */
float SCurveTrajectory::clamp(float value, float minimum, float maximum)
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

SCurveTrajectory::SpeedChange SCurveTrajectory::speedChange(float vel_delta_rad_s) const
{
    if (vel_delta_rad_s <= 0.0f)
    {
        return {};
    }

    const float acc_ramp_time_s = cfg_.acc_lim_rad_s2 / cfg_.jerk_lim_rad_s3;
    const float vel_delta_at_lim_rad_s = cfg_.acc_lim_rad_s2 * acc_ramp_time_s;
    SpeedChange result{};
    if (vel_delta_rad_s < vel_delta_at_lim_rad_s)
    {
        result.jerk_time_s = __builtin_sqrtf(vel_delta_rad_s / cfg_.jerk_lim_rad_s3);
    }
    else
    {
        result.jerk_time_s = acc_ramp_time_s;
        result.constant_acc_time_s = vel_delta_rad_s / cfg_.acc_lim_rad_s2 - acc_ramp_time_s;
    }
    result.duration_s = 2.0f * result.jerk_time_s + result.constant_acc_time_s;
    return result;
}

float SCurveTrajectory::transitionDistance(float initial_vel_rad_s, float final_vel_rad_s) const
{
    const SpeedChange change = speedChange(__builtin_fabsf(final_vel_rad_s - initial_vel_rad_s));
    return 0.5f * (initial_vel_rad_s + final_vel_rad_s) * change.duration_s;
}

void SCurveTrajectory::buildSegment(
    unsigned int index, float duration_s, float jerk_rad_s3, float& time_s, Reference& state)
{
    Segment& segment = segments_[index];
    segment = {time_s,
               duration_s,
               jerk_rad_s3,
               state.pos_ref_rad,
               state.vel_ref_rad_s,
               state.acc_ref_rad_s2};

    const float t2 = duration_s * duration_s;
    const float t3 = t2 * duration_s;
    state.pos_ref_rad += state.vel_ref_rad_s * duration_s + 0.5f * state.acc_ref_rad_s2 * t2 +
                         jerk_rad_s3 * t3 / 6.0f;
    state.vel_ref_rad_s += state.acc_ref_rad_s2 * duration_s + 0.5f * jerk_rad_s3 * t2;
    state.acc_ref_rad_s2 += jerk_rad_s3 * duration_s;
    time_s += duration_s;
}

bool SCurveTrajectory::plan(float pos_tgt_rad, float vel_lim_rad_s)
{
    const float pos_delta_rad = pos_tgt_rad - state_.pos_ref_rad;
    const float distance_rad = __builtin_fabsf(pos_delta_rad);
    if (distance_rad <= 1.0e-5f && __builtin_fabsf(state_.vel_ref_rad_s) <= 1.0e-4f)
    {
        state_ = {pos_tgt_rad, 0.0f, 0.0f, pos_tgt_rad, 0.0f, 0.0f, true, true};
        profile_end_pos_rad_ = pos_tgt_rad;
        planned_vel_lim_rad_s_ = vel_lim_rad_s;
        braking_ = false;
        return true;
    }

    const float direction = pos_delta_rad >= 0.0f ? 1.0f : -1.0f;
    const float initial_vel_rad_s = state_.vel_ref_rad_s * direction;
    if (initial_vel_rad_s < -1.0e-4f || initial_vel_rad_s > vel_lim_rad_s * 1.0001f)
    {
        return planBraking(pos_tgt_rad, vel_lim_rad_s);
    }

    const float speed_rad_s = __builtin_fmaxf(initial_vel_rad_s, 0.0f);
    const float stopping_distance_rad = transitionDistance(speed_rad_s, 0.0f);
    if (distance_rad + 1.0e-4f < stopping_distance_rad)
    {
        return planBraking(pos_tgt_rad, vel_lim_rad_s);
    }

    float peak_vel_rad_s = vel_lim_rad_s;
    float accel_dist_rad = transitionDistance(speed_rad_s, peak_vel_rad_s);
    float decel_dist_rad = transitionDistance(peak_vel_rad_s, 0.0f);
    if (accel_dist_rad + decel_dist_rad > distance_rad)
    {
        float lower = speed_rad_s;
        float upper = vel_lim_rad_s;
        for (unsigned int iteration = 0U; iteration < 32U; ++iteration)
        {
            const float candidate = 0.5f * (lower + upper);
            const float candidate_distance =
                transitionDistance(speed_rad_s, candidate) + transitionDistance(candidate, 0.0f);
            if (candidate_distance <= distance_rad)
            {
                lower = candidate;
            }
            else
            {
                upper = candidate;
            }
        }
        peak_vel_rad_s = lower;
        accel_dist_rad = transitionDistance(speed_rad_s, peak_vel_rad_s);
        decel_dist_rad = transitionDistance(peak_vel_rad_s, 0.0f);
    }

    const SpeedChange acceleration = speedChange(peak_vel_rad_s - speed_rad_s);
    const SpeedChange deceleration = speedChange(peak_vel_rad_s);
    const float cruise_distance_rad =
        __builtin_fmaxf(distance_rad - accel_dist_rad - decel_dist_rad, 0.0f);
    const float cruise_time_s = peak_vel_rad_s > 0.0f ? cruise_distance_rad / peak_vel_rad_s : 0.0f;

    origin_ = state_.pos_ref_rad;
    direction_ = direction;
    Reference local{0.0f, speed_rad_s, 0.0f};
    float time_s = 0.0f;
    /* 七段依次为：加加速、恒加速、减加速、恒速、加减速、恒减速、减减速。 */
    buildSegment(0U, acceleration.jerk_time_s, cfg_.jerk_lim_rad_s3, time_s, local);
    buildSegment(1U, acceleration.constant_acc_time_s, 0.0f, time_s, local);
    buildSegment(2U, acceleration.jerk_time_s, -cfg_.jerk_lim_rad_s3, time_s, local);
    buildSegment(3U, cruise_time_s, 0.0f, time_s, local);
    buildSegment(4U, deceleration.jerk_time_s, -cfg_.jerk_lim_rad_s3, time_s, local);
    buildSegment(5U, deceleration.constant_acc_time_s, 0.0f, time_s, local);
    buildSegment(6U, deceleration.jerk_time_s, cfg_.jerk_lim_rad_s3, time_s, local);

    profile_end_pos_rad_ = pos_tgt_rad;
    state_.pos_tgt_rad = pos_tgt_rad;
    state_.elapsed_s = 0.0f;
    state_.duration_s = time_s;
    state_.acc_ref_rad_s2 = 0.0f;
    state_.settled = false;
    planned_vel_lim_rad_s_ = vel_lim_rad_s;
    braking_ = false;
    return time_s > 0.0f;
}

bool SCurveTrajectory::planBraking(float pos_tgt_rad, float vel_lim_rad_s)
{
    const float vel_rad_s = state_.vel_ref_rad_s;
    const float speed_rad_s = __builtin_fabsf(vel_rad_s);
    if (speed_rad_s <= 1.0e-4f)
    {
        state_.vel_ref_rad_s = 0.0f;
        state_.acc_ref_rad_s2 = 0.0f;
        return plan(pos_tgt_rad, vel_lim_rad_s);
    }

    origin_ = state_.pos_ref_rad;
    direction_ = vel_rad_s >= 0.0f ? 1.0f : -1.0f;
    const SpeedChange deceleration = speedChange(speed_rad_s);
    Reference local{0.0f, speed_rad_s, 0.0f};
    float time_s = 0.0f;
    buildSegment(0U, deceleration.jerk_time_s, -cfg_.jerk_lim_rad_s3, time_s, local);
    buildSegment(1U, deceleration.constant_acc_time_s, 0.0f, time_s, local);
    buildSegment(2U, deceleration.jerk_time_s, cfg_.jerk_lim_rad_s3, time_s, local);
    for (unsigned int index = 3U; index < 7U; ++index)
    {
        buildSegment(index, 0.0f, 0.0f, time_s, local);
    }

    profile_end_pos_rad_ = origin_ + direction_ * local.pos_ref_rad;
    state_.pos_tgt_rad = pos_tgt_rad;
    state_.elapsed_s = 0.0f;
    state_.duration_s = time_s;
    state_.acc_ref_rad_s2 = 0.0f;
    state_.settled = false;
    planned_vel_lim_rad_s_ = vel_lim_rad_s;
    braking_ = true;
    return time_s > 0.0f;
}

SCurveTrajectory::Reference SCurveTrajectory::evaluate(float time_s) const
{
    const float bounded_time_s = clamp(time_s, 0.0f, state_.duration_s);
    const Segment *active = &segments_[6];
    for (const Segment& segment : segments_)
    {
        if (segment.duration_s > 0.0f && bounded_time_s < segment.start_time_s + segment.duration_s)
        {
            active = &segment;
            break;
        }
    }

    const float t = clamp(bounded_time_s - active->start_time_s, 0.0f, active->duration_s);
    const float t2 = t * t;
    const float t3 = t2 * t;
    const float local_pos_rad = active->pos_rad + active->vel_rad_s * t +
                                0.5f * active->acc_rad_s2 * t2 + active->jerk_rad_s3 * t3 / 6.0f;
    const float local_vel_rad_s =
        active->vel_rad_s + active->acc_rad_s2 * t + 0.5f * active->jerk_rad_s3 * t2;
    const float local_acc_rad_s2 = active->acc_rad_s2 + active->jerk_rad_s3 * t;
    return {origin_ + direction_ * local_pos_rad,
            direction_ * local_vel_rad_s,
            direction_ * local_acc_rad_s2};
}
