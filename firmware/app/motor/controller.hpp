#pragma once

/**
 * @file controller.hpp
 * @brief 电流、速度和位置模式的级联外环控制器。
 */

class Controller
{
public:
    /** @brief 闭环控制模式，电流模式直接给定 q 轴电流。 */
    enum class Mode : unsigned char
    {
        Current = 0U, ///< 直接发布 q 轴电流目标，等价于简化的转矩模式。
        Velocity,
        Position,
    };

    /** @brief 由 Axis 决定位置窗口阶段；进入时一次性切为上一拍 Iq 的 10%。 */
    enum class Hold : unsigned char
    {
        Off,
        Enter,
        Active,
    };

    struct Config
    {
        float dt;                  ///< 外环周期，单位 s。
        volatile float pos_gain;   ///< 位置误差到速度目标的比例增益。
        volatile float vel_gain;   ///< 速度误差到电流目标的比例增益。
        volatile float vel_i_gain; ///< 速度环积分增益。
        float aw_gain;             ///< 输出饱和后的抗积分饱和增益。
    };

    /** @brief 单拍控制目标与限幅，位置和速度单位分别为 rad、rad/s。 */
    struct Input
    {
        Mode mode;
        float pos_ref_rad;
        float vel_tgt_rad_s;
        float vel_ff_rad_s;
        float iq_tgt_a;
        float iq_ff_a;
        float vel_lim_rad_s;
        float curr_lim_a;
        Hold hold{Hold::Off}; ///< 窗口保持时旁路位置 P、速度 P 和误差积分，保留电流偏置及饱和回算。
        float pos_deadband_rad{0.0f}; ///< 位置死区半宽，电机轴 rad；0 表示正常轨迹跟随，不使用死区。
    };

    /** @brief 外环实际计算的速度参考和 q 轴电流，不转发固定零值和输入限幅。 */
    struct Output
    {
        float vel_ref_rad_s;
        float iq_ref_a; ///< 位置/速度外环计算或电流模式限幅后的 q 轴目标。
    };

    /* 通信在屏蔽中断时更新增益；启动时在控制中断开启前载入 Flash。 */
    Config cfg{};
    Output output{};     ///< 最近一次外环计算结果，通过 axis.controller.output 观察。
    float vel_integ_a{}; ///< 正常时是速度积分，Holding 时是降流后的电流偏置，单位 A。

    /** @brief 初始化控制器参数并清除积分状态。 */
    void initialize(const Config& cfg);

    /** @brief 清除速度环积分；output 保留最近一次计算结果。 */
    void reset();

    /**
     * @brief 周期性执行电流、速度或位置模式控制更新
     * @param in 目标与限幅输入
     * @param pos_rad 机械位置反馈，rad
     * @param vel_rad_s 机械速度反馈，rad/s
     * @note 结果保存到 output，失败时清零。
     * @pre Axis 已检查电流上限，位置和速度模式也已检查速度上限。
     * @return true 计算成功，false 控制模式无效。
     */
    bool update(const Input& in, float pos_rad, float vel_rad_s);

private:
    /** @brief 浮点限幅辅助函数。 */
    static float clamp(float val, float min, float max);
};
