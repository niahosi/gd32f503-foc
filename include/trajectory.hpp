#pragma once

/**
 * @file trajectory.hpp
 * @brief S 曲线和 ODrive 风格梯形位置轨迹规划器。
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

    /** @brief 载入规划参数，清空分段轨迹；首次使用前还需 reset()。 */
    void initialize(const Config& cfg);
    /** @brief 以当前位置建立静止参考，单位 rad。 */
    void reset(float pos_rad);
    /** @brief 撤销当前轨迹，下一次位置控制前需重新 reset()。 */
    void invalidate();
    /** @brief 更新位置目标并推进一拍，速度上限单位 rad/s。 */
    /** @pre Axis 已在进入位置模式时检查 initialized，必要时调用 reset()。 */
    bool update(float pos_tgt_rad, float vel_lim_rad_s, Reference& ref);
    /** @brief 读取规划状态，不推进轨迹。 */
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

/**
 * @brief ODrive TrapTraj 思路的梯形轨迹；短距离自动退化为三角速度曲线。
 * @note 算法参考 ODrive Robotics TrapTraj（MIT License），单位为 rad、rad/s、rad/s²。
 *       独立实现在 trapezoid_trajectory.cpp，Axis 位置模式使用此规划器。
 */
class TrapezoidTrajectory
{
public:
    struct Config
    {
        float dt_s;                   ///< 更新周期，单位 s。
        float acc_lim_rad_s2;         ///< 最大加速度，单位 rad/s²。
        float dec_lim_rad_s2;         ///< 最大减速度，单位 rad/s²。
        float vel_lim_rad_s{1800.0f}; ///< 轨迹巡航速度，单位 rad/s。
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

    /** @brief 载入规划参数并撤销旧轨迹；供 Axis 位置模式使用。 */
    void initialize(const Config& cfg);
    /** @brief 以当前机械位置和速度建立参考，单位 rad、rad/s。 */
    void reset(float pos_rad, float vel_rad_s = 0.0f);
    /** @brief 撤销当前规划，停止继续推进。 */
    void invalidate();
    /** @brief 目标或速度限制改变时重规划，再推进一拍；单位为 rad 和 rad/s。 */
    bool update(float pos_tgt_rad, float vel_lim_rad_s, Reference& ref);
    /** @brief 读取规划状态，不推进轨迹。 */
    const State& state() const;

    Config cfg{};

private:
    static float clamp(float value, float minimum, float maximum);
    static float sign(float value);
    bool plan(float pos_tgt_rad, float vel_lim_rad_s);
    Reference evaluate(float time_s) const;

    State state_{};
    float start_pos_rad_{};
    float initial_vel_rad_s_{};
    float accel_rad_s2_{};
    float cruise_vel_rad_s_{};
    float decel_rad_s2_{};
    float accel_time_s_{};
    float cruise_time_s_{};
    float decel_time_s_{};
    float accel_end_pos_rad_{};
    float planned_vel_lim_rad_s_{};
    float planned_acc_lim_rad_s2_{}, planned_dec_lim_rad_s2_{};
    bool plan_valid_{};
};
