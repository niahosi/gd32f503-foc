#include "foc.hpp"
#include "motor_config.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace
{
void require(bool ok, const char* text)
{
    if (!ok)
    {
        std::fprintf(stderr, "失败：%s\n", text);
        std::exit(1);
    }
}
void testFocPhysics()
{
    Foc item;
    item.reset(0.0f);
    PwmDuty duty;
    require(item.voltage(0.10f, 0.0f, 12.0f, duty), "电压注入应该生成有效 PWM");
    const float alpha_v = 12.0f * (2.0f * duty.phase[0] - duty.phase[1] - duty.phase[2]) / 3.0f;
    require(std::abs(alpha_v - 0.10f) < 1e-6f, "实际线电压换算必须与注入电压一致");
    item.reset(0.0f);
    float ia = 0, ibeta = 0;
    for (unsigned i = 0; i < 15000; ++i)
    {
        const float phase[3] = {ia, (-ia + 1.73205080757f * ibeta) * 0.5f,
                                (-ia - 1.73205080757f * ibeta) * 0.5f};
        require(item.current(phase, 0.05f, 0.0f, 12.0f, duty), "电流环仿真不能产生无效输出");
        for (float value : duty.phase)
        {
            require(value >= 0.4f && value <= 0.6f, "调试调制度必须留出采样窗口");
        }
        const float va = 12.0f * (2.0f * duty.phase[0] - duty.phase[1] - duty.phase[2]) / 3.0f;
        const float vb = 12.0f * (duty.phase[1] - duty.phase[2]) * 0.57735026919f;
        /* 独立 RL 被控对象：R=2 Ω、L=2 mH，只用于数值测试，不作为实机电机参数。 */
        ia += (va - 2.0f * ia) * control_config::period_s / 0.002f;
        ibeta += (vb - 2.0f * ibeta) * control_config::period_s / 0.002f;
    }
    require(std::abs(ia - 0.05f) < 0.0001f && std::abs(ibeta) < 0.0001f, "电流闭环应收敛到 50 mA");
    const float angles[2] = {0.0f, 1.57079632679f};
    for (float angle : angles)
    {
        item.reset(angle);
        ia = ibeta = 0.0f;
        for (unsigned i = 0; i < 15000; ++i)
        {
            const float phase[3] = {ia, (-ia + 1.73205080757f * ibeta) * 0.5f,
                                    (-ia - 1.73205080757f * ibeta) * 0.5f};
            require(item.current(phase, -0.05f, 0.0f, 12.0f, duty), "负目标和旋转参考坐标应有效");
            const float va = 12.0f * (2.0f * duty.phase[0] - duty.phase[1] - duty.phase[2]) / 3.0f;
            const float vb = 12.0f * (duty.phase[1] - duty.phase[2]) * 0.57735026919f;
            ia += (va - 2.0f * ia) * control_config::period_s / 0.002f;
            ibeta += (vb - 2.0f * ibeta) * control_config::period_s / 0.002f;
        }
        require(std::abs(ia * std::cos(angle) + ibeta * std::sin(angle) + 0.05f) < 0.0001f,
                "负电流目标在不同静止参考角度下都应收敛");
    }
    const float zero[3] = {0, 0, 0};
    for (unsigned i = 0; i < 10000; ++i)
    {
        item.current(zero, 100.0f, 100.0f, 12.0f, duty);
    }
    require(std::hypot(item.ud_mod, item.uq_mod) <= 0.900001f, "饱和时电压矢量必须受限且积分有界");
    require(!item.current(zero, 0, 0, std::numeric_limits<float>::quiet_NaN(), duty),
            "非有限母线不能进入调制");
    item.cfg.ki = -1;
    require(!item.current(zero, 0, 0, 12, duty), "无效 PI 参数必须拒绝");
}
void testSamplingOffset()
{
    require(pwm_config::default_sample_offset_ticks == 150U &&
                pwm_config::sample_end_margin_ticks == 74U,
            "F503 默认采样偏移与顶部裕量应分别为 150 和 74 个计数");
    require(pwm_config::period_ticks == 4200U && control_config::frequency_hz == 30000U,
            "30 kHz 中心对齐 PWM 应使用 ARR=4200");
    require(adc_config::hardware.settle_samples == 360U, "建立期应保持 12 ms");
    require(pwm_config::current_conversion_ticks == 492U, "双 ADC 两拍转换（28.5 采样周期）应占用 492 个定时器计数");
    auto window = pwm_config::samplingWindow(2100U, 296U);
    require(window.valid && window.trigger_ticks == 2396U && window.available_ticks == 3904U &&
                !window.clamped,
            "30 kHz 中性占空比应提供 15.492 微秒采样窗口");
    window = pwm_config::samplingWindow(2200U, 400U);
    require(window.valid && window.trigger_ticks == 2600U, "触发点应随最大相比较值变化");
    require(pwm_config::samplingWindow(3680U, 296U).valid &&
                !pwm_config::samplingWindow(3681U, 296U).valid &&
                pwm_config::maximumDuty(296U) == 3679.0f / 4200.0f,
            "默认偏移下窗口边界应容纳两拍转换及裕量，最大占空比再留一个计数");
    window = pwm_config::samplingWindow(3600U, 700U);
    require(window.clamped && window.trigger_ticks == 4126U && !window.valid,
            "触发点截顶后仍应拒绝转换时间不足的窗口");
    window = pwm_config::samplingWindow(2000U, 2200U);
    require(window.clamped && window.valid && window.trigger_ticks == 4126U,
            "截顶后窗口足够时可以保留末端限制行为");
    require(!pwm_config::samplingWindow(2100U, UINT32_MAX).valid, "异常偏移不能溢出");
    require(!pwm_config::samplingWindow(4200U, 0U).valid, "触发不能位于最后一相下降沿之前");
    require(pwm_config::ticksToBottom(4000U, false) == 4400U &&
                pwm_config::ticksToBottom(4000U, true) == 4000U,
            "两个计数方向应按距下次底部的时间检查");
    require(pwm_config::ticksToBottom(100U, true) < pwm_config::commit_guard_ticks &&
                pwm_config::ticksToBottom(4300U, false) == 0U,
            "提交裕量和越界检查仍须生效");
}
void testFixedCostPhase()
{
    Foc item;
    item.reset(0.0f);
    const auto check = [&item](uint32_t phase) {
        item.setPhase(phase);
        PwmDuty duty;
        require(item.voltage(0.1f, 0.0f, 12.0f, duty), "固定阶数相位计算必须能产生合法 PWM");
        const double angle = static_cast<double>(phase) * 6.283185307179586 / 4294967296.0;
        const float va = 12.0f * (2.0f * duty.phase[0] - duty.phase[1] - duty.phase[2]) / 3.0f;
        const float vb = 12.0f * (duty.phase[1] - duty.phase[2]) * 0.57735026919f;
        require(std::abs(va - 0.1 * std::cos(angle)) < 1.2e-6 &&
                    std::abs(vb - 0.1 * std::sin(angle)) < 1.2e-6,
                "全象限多项式应与独立三角函数参考一致");
    };
    for (uint32_t index = 0; index < 4096U; ++index)
    {
        check(index << 20U);
    }
    const uint32_t boundaries[] = {0U,          1U,          0x1fffffffU, 0x20000000U,
                                   0x3fffffffU, 0x40000000U, 0x7fffffffU, 0x80000000U,
                                   0xbfffffffU, 0xc0000000U, UINT32_MAX,  1649268480U};
    for (uint32_t phase : boundaries)
    {
        check(phase);
    }
}
} // namespace
int main()
{
    testFocPhysics();
    testSamplingOffset();
    testFixedCostPhase();
    std::puts("FOC 数学与闭环测试通过：调制标度、采样窗口、正反电流、饱和和相位计算。");
}
