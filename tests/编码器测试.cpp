#include "motor_core.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

namespace
{
constexpr Encoder::Config config{1.0f / 5000.0f, 1000.0f, 4096U, 3U};
constexpr double two_pi = 6.28318530717958647692;

void require(bool condition, const char* message)
{
    if (!condition)
    {
        std::fprintf(stderr, "失败：%s\n", message);
        std::exit(1);
    }
}

void testWrap()
{
    Encoder item;
    item.initialize(config, 65534U);
    for (uint16_t raw : {uint16_t{65535U}, uint16_t{0U}, uint16_t{1U}})
    {
        item.updateEstimate(raw);
        require(item.estimate.delta_count == 1, "正向越过 65535 应保持每拍 +1");
    }
    require(item.estimate.count == 3, "正向回绕累计位移应为 3");

    item.initialize(config, 1U);
    for (uint16_t raw : {uint16_t{0U}, uint16_t{65535U}, uint16_t{65534U}})
    {
        item.updateEstimate(raw);
        require(item.estimate.delta_count == -1, "反向越过 0 应保持每拍 -1");
    }
    require(item.estimate.count == -3, "反向回绕累计位移应为 -3");
    item.updateEstimate(65535U);
    require(item.estimate.count == -2, "反转后应按当前方向继续累计");
}

void testDeltaBoundaryAndLongRun()
{
    Encoder item;
    item.initialize(config, 0U);
    item.updateEstimate(32767U);
    require(item.estimate.delta_count == 32767, "正向有效模差上边界");
    item.updateEstimate(0U);
    require(item.estimate.delta_count == -32767, "反向有效模差下边界");

    item.initialize(config, 0U);
    uint16_t raw = 0U;
    for (uint32_t step = 0; step < 100000U; ++step)
    {
        raw = static_cast<uint16_t>(raw + 30000U);
        item.updateEstimate(raw);
    }
    require(item.estimate.count == 3000000000LL, "累计位置应能越过有符号 32 位上限");
}

void testSpeedAndStop(int direction)
{
    Encoder item;
    item.initialize(config, 0U);
    uint16_t raw = 0U;
    for (uint32_t step = 0; step < 10000U; ++step)
    {
        raw = static_cast<uint16_t>(raw + direction);
        item.updateEstimate(raw);
    }
    const double expected_speed = direction * 5000.0 * two_pi / 4096.0;
    require(std::abs(item.estimate.vel_rad_s - expected_speed) < 0.03,
            "匀速观测应收敛到计数率对应的机械角速度");
    require(item.estimate.count == direction * 10000LL, "匀速累计位移应准确");

    for (uint32_t step = 0; step < 1000U; ++step)
    {
        item.updateEstimate(raw);
    }
    require(item.estimate.vel_rad_s == 0.0f, "停止后速度应回到零");
    const double expected_position = direction * 10000.0 * two_pi / 4096.0;
    require(std::abs(item.estimate.pos_rad - expected_position) < two_pi / 4096.0,
            "停止后位置误差应小于一个编码器计数");
}

void testIndexAndPhase()
{
    Encoder item;
    item.initialize(config, 100U);
    item.updateEstimate(101U);
    require(item.estimate.uncalibrated_phase_q32 == 3145728U,
            "4096 CPR、3 极对时，每计数电角相位增量应为 3×2^20");
    item.recordIndex(102U);
    item.recordIndex(103U);
    require(item.estimate.index_events == 2U && item.estimate.index_raw_count == 103U,
            "Z 相应记录次数和最近一次原始计数");
    require(item.estimate.count == 1 && item.estimate.raw_count == 101U,
            "Z 相不能重置或干扰 AB 估算基准");

    item.initialize(config, 0U);
    for (uint16_t raw = 1; raw <= 4096U; ++raw)
    {
        item.updateEstimate(raw);
    }
    require(item.estimate.uncalibrated_phase_q32 == 0U,
            "一机械圈经过三个电角周期后，相位应回到零");
}
}

int main()
{
    testWrap();
    testDeltaBoundaryAndLongRun();
    testSpeedAndStop(1);
    testSpeedAndStop(-1);
    testIndexAndPhase();
    std::puts("编码器测试通过：16 位回绕、长距离累计、正反向 PLL、停止收敛、Z 相与相位换算。");
}
