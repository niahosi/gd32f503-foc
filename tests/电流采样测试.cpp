#include "motor_config.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace
{
void require(bool condition, const char* message)
{
    if (!condition)
    {
        std::fprintf(stderr, "失败：%s\n", message);
        std::exit(1);
    }
}

void near(float actual, float expected, float tolerance, const char* message)
{
    require(std::isfinite(actual) && std::abs(actual - expected) <= tolerance, message);
}

void testElectricalScale()
{
    CurrentSense item;
    item.initialize(adc_config::hardware);
    item.observe({{0U, 2048U, 4095U}, 4095U});
    const auto& sample = item.measurement;
    near(sample.pin_voltage_v[0], 0.0f, 1e-6f, "SOA 的 ADC 下端点应为 0 V");
    near(sample.pin_voltage_v[2], 3.3f, 1e-6f, "SOC 的 ADC 上端点应为 3.3 V");
    /* 独立用电压和电阻计算，不复用产品换算函数。 */
    const double full_scale = 1.65 * 4000.0 / 4550.0;
    near(sample.nominal_current_a[0], -full_scale, 1e-6f, "负满量程应由 9.1 kΩ 并联推导");
    near(sample.nominal_current_a[2], full_scale, 1e-6f, "正满量程应约为 1.45055 A");
    near(sample.nominal_current_a[1], 0.000354225f, 1e-7f, "2048 相对半量程只相差半个计数");
    near(sample.vbus_v, 52.8f, 1e-5f, "母线满量程应为 3.3×16 V");
    require(sample.vbus_mv == 52800U, "母线毫伏换算不能溢出");
    require(sample.rail_mask == 13U, "SOA、SOC 和母线端点应分别标记");
    require(!sample.current_valid, "有电流数值不能自动认为采样有效");
    item.observe({{2047U, 2048U, 2049U}, 931U});
    near(item.measurement.vbus_v, 12.0041f, 0.0001f, "约 12 V 输入的分压换算");
    require(item.measurement.rail_mask == 0U, "离开端点后标记应清除");
}

void testAbValidity()
{
    CurrentSense item;
    auto config = adc_config::hardware;
    config.settle_samples = 1;
    config.baseline_samples = 4;
    item.initialize(config);
    item.startCalibration();
    for (unsigned i = 0; i < 2000 && item.state == CurrentSense::State::Calibrating; ++i)
    {
        item.observe({{2048U, 2048U, static_cast<uint16_t>(i % 2 ? 4095 : 0)}, 931U});
    }
    require(item.state == CurrentSense::State::Ready, "C 零偏异常不能阻止 A/B 完成标定");
    item.observe({{2000U, 2100U, 4095U}, 931U});
    require(item.measurement.current_valid && item.measurement.rail_mask == 4U &&
                item.measurement.raw.phase[2] == 4095U,
            "C 端点应保留观测标记，但不使 A/B 失效");
    item.observe({{0U, 2100U, 2048U}, 931U});
    require(!item.measurement.current_valid, "A 端点仍应禁止闭环");
    item.observe({{2000U, 4095U, 2048U}, 931U});
    require(!item.measurement.current_valid, "B 端点仍应禁止闭环");
    item.initialize(config);
    item.startCalibration();
    for (unsigned i = 0; i < 2000 && item.state == CurrentSense::State::Calibrating; ++i)
    {
        item.observe({{0U, 2048U, 2048U}, 931U});
    }
    require(item.state == CurrentSense::State::CalibrationFailed, "A/B 的非法零偏仍应使标定失败");
}

void testSleepBaseline()
{
    CurrentSense item;
    item.initialize(adc_config::hardware);
    for (uint32_t index = 0; index < adc_config::hardware.settle_samples; ++index)
    {
        item.observe({{4095U, 0U, 100U}, 0U});
    }
    require(item.state == CurrentSense::State::Sampling, "360 拍建立结束后开始平均");
    require(item.measurement.baseline_samples == 0U, "建立期样本不能计入平均");
    for (uint32_t index = 0; index < 1023U; ++index)
    {
        const uint16_t toggle = static_cast<uint16_t>(index & 1U);
        item.observe({{static_cast<uint16_t>(2000U + toggle), 2100U, 1900U}, 931U});
        require(!item.measurement.current_valid, "休眠平均期间不能发布有效电流");
    }
    require(item.state == CurrentSense::State::Sampling, "1023 个样本时不能提前完成");
    item.observe({{2001U, 2100U, 1900U}, 931U});
    require(item.state == CurrentSense::State::Observing, "1024 个样本后转入观测");
    require(item.measurement.baseline_count[0] == 2001U &&
                item.measurement.baseline_count[1] == 2100U &&
                item.measurement.baseline_count[2] == 1900U,
            "三相分别平均并四舍五入");
    item.observe({{2101U, 2000U, 1900U}, 931U});
    near(item.measurement.baseline_delta_a[0], 0.07084491f, 1e-7f, "相对基线 +100 计数");
    near(item.measurement.baseline_delta_a[1], -0.07084491f, 1e-7f, "相对基线 -100 计数");
    near(item.measurement.baseline_delta_a[2], 0.0f, 1e-7f, "未变化相的偏差应为零");
    require(!item.measurement.current_valid, "休眠基线完成也不能作为运行零偏");
    require(item.measurement.baseline_count[0] == 2001U, "基线不能跟随输入自动漂移");

    item.initialize(adc_config::hardware);
    require(item.state == CurrentSense::State::Settling && item.measurement.baseline_samples == 0U,
            "重新初始化应清除之前的基线和状态");
    require(item.measurement.baseline_count[0] == 0U && !item.measurement.current_valid,
            "重新初始化不能保留旧的电流有效性");
}
} // namespace

int main()
{
    testElectricalScale();
    testSleepBaseline();
    testAbValidity();
    std::puts("电流采样测试通过：电阻并联、芯片标度、母线换算、端点标记、建立期与休眠基线。");
}
