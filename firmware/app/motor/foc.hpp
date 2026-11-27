#pragma once
#include "motor_config.hpp"
#include <stdint.h>

struct PwmDuty
{
    float phase[3];
};

/** @brief 支持固定或递推参考角的电压调制与电流内环，不依赖 MCU 或已标定编码器。 */
class Foc
{
public:
    struct Config
    {
        float kp{0.005f};           ///< 沿用 G491，归一化电压/A。
        float ki{600.0f};           ///< 沿用 G491，归一化电压/(A·s)。
        float integral_limit{1.0f}; ///< G491 的归一化积分上限。
        float aw{12500.0f};         ///< 沿用 G491 的积分回算系数。
    };
    Config cfg{};
    float id_ref_a{}, iq_ref_a{}; ///< 本拍实际使用的 d/q 电流目标。
    float id_a{}, iq_a{}, ud_mod{}, uq_mod{};
    uint32_t phase_q32{};
    float angle_rad{};                    ///< 本拍控制电角度。
    float ud_v{}, uq_v{};                 ///< 最终输出的物理 d/q 电压。
    float id_integral_{}, iq_integral_{}; ///< PI 积分观测值，运行中只读。
    bool limited{};
    float maximum_duty{1.0f}; ///< 当前模式允许的最大占空比。
    float voltage_limit_v{};  ///< 当前调制度和母线允许的电压矢量上限。
    void reset(float angle_rad);
    void setAngle(float angle_rad);
    /** @brief 从 Q0.32 相位计算正余弦，固定阶数多项式，不调用实时库三角函数。 */
    void setPhase(uint32_t phase);
    bool voltage(float ud_v, float uq_v, float vbus_v, PwmDuty& duty);
    bool current(const float phase_a[3], float id_ref, float iq_ref, float vbus_v, PwmDuty& duty);

private:
    float sine_{}, cosine_{1.0f};
    bool modulate(float ud, float uq, float limit, PwmDuty& duty);
};
