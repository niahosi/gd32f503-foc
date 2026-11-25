#pragma once

/**
 * @file scurve_trajectory.hpp
 * @brief 归档的 S 曲线位置轨迹规划器声明（对应本目录 trajectory.cpp，不参与当前固件构建）。
 */

class SCurveTrajectory
{
public:
    struct Config
    {
        float dt_s;            ///< 更新周期，单位 s。
        float acc_lim_rad_s2;  ///< 最大加速度，单位 rad/s²。
        float jerk_lim_rad_s3; ///< 最大加加速度，单位 rad/s³。
    };

    struct State
    {
        float pos_ref_rad;
        float vel_ref_rad_s;
        float acc_ref_rad_s2;
        float pos_tgt_rad;
        float elapsed_s;
        float duration_s;
        bool initialized;
        bool settled;
    };

    struct Reference
    {
        float pos_ref_rad;
        float vel_ref_rad_s;
        float acc_ref_rad_s2;
    };

    void initialize(const Config& cfg);
    void reset(float pos_rad);
    void invalidate();
    bool update(float pos_tgt_rad, float vel_lim_rad_s, Reference& ref);
    const State& state() const;

private:
    struct Segment
    {
        float start_time_s;
        float duration_s;
        float jerk_rad_s3;
        float pos_rad;
        float vel_rad_s;
        float acc_rad_s2;
    };

    struct SpeedChange
    {
        float jerk_time_s;
        float constant_acc_time_s;
        float duration_s;
    };

    static float clamp(float value, float minimum, float maximum);
    SpeedChange speedChange(float vel_delta_rad_s) const;
    float transitionDistance(float initial_vel_rad_s, float final_vel_rad_s) const;
    void buildSegment(unsigned int index, float duration_s, float jerk_rad_s3, float& time_s,
                      Reference& state);
    bool plan(float pos_tgt_rad, float vel_lim_rad_s);
    bool planBraking(float pos_tgt_rad, float vel_lim_rad_s);
    Reference evaluate(float time_s) const;

    Config cfg_{};
    State state_{};
    Segment segments_[7]{};
    float origin_{};
    float direction_{1.0f};
    float profile_end_pos_rad_{};
    float planned_vel_lim_rad_s_{};
    bool config_valid_{};
    bool braking_{};
};
