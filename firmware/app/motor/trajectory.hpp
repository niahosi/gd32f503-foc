#pragma once

/**
 * @file trajectory.hpp
 * @brief ODrive 风格梯形位置轨迹规划器。
 */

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

    Config cfg{};
    State state{};

private:
    static float clamp(float value, float minimum, float maximum);
    static float sign(float value);
    bool plan(float pos_tgt_rad, float vel_lim_rad_s);
    Reference evaluate(float time_s) const;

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
