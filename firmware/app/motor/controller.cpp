#include "controller.hpp"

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
            clamp(in.iq_tgt_a, -in.curr_lim_a, in.curr_lim_a),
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
            pos_err_rad -= clamp(pos_err_rad, -in.pos_deadband_rad, in.pos_deadband_rad);
            vel_raw_rad_s = in.vel_ff_rad_s + cfg.pos_gain * pos_err_rad;
        }
        break;
    }

    default:
        reset();
        output = {};
        return false;
    }

    const float vel_ref_rad_s = clamp(vel_raw_rad_s, -in.vel_lim_rad_s, in.vel_lim_rad_s);

    /* 2. 速度 PI 与电流前馈生成 q 轴电流目标。 */
    const float vel_err_rad_s = vel_ref_rad_s - vel_rad_s;
    const float proportional_a = holding ? 0.0f : cfg.vel_gain * vel_err_rad_s;
    if (holding && in.hold == Hold::Enter)
    {
        /* 到位只切换一次：保持 Iq 为进入前上一拍的 10%，不做缓慢降流。
         * Active 不重复乘 0.1；退出保持时由 Axis 恢复正常积分后继续 PI。
         */
        vel_integ_a = clamp(output.iq_ref_a * 0.1f - in.iq_ff_a,
                            -in.curr_lim_a, in.curr_lim_a);
    }
    const float iq_raw_a = proportional_a + vel_integ_a + in.iq_ff_a;
    const float iq_ref_a = clamp(iq_raw_a, -in.curr_lim_a, in.curr_lim_a);

    /* 3. 将饱和误差回算到积分器，避免退出限幅时产生大超调。 */
    /* 窗口保持只保留电流偏置，限流回算始终有效；速度模式仍正常积分。 */
    const float error_integral = holding ? 0.0f : cfg.vel_i_gain * vel_err_rad_s;
    vel_integ_a += cfg.dt * (error_integral + cfg.aw_gain * (iq_ref_a - iq_raw_a));
    vel_integ_a = clamp(vel_integ_a, -in.curr_lim_a, in.curr_lim_a);

    output = {
        vel_ref_rad_s,
        iq_ref_a,
    };
    return true;
}

/* 内部数值处理。 */
float Controller::clamp(float val, float min, float max)
{
    if (val < min)
    {
        return min;
    }
    if (val > max)
    {
        return max;
    }
    return val;
}
