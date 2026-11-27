#include "trajectory.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <initializer_list>

void check(bool ok, const char* message)
{
    if (!ok)
    {
        std::fprintf(stderr, "失败：%s\n", message);
        std::exit(1);
    }
}
void run(float target, float initial_velocity, float acceleration, float deceleration)
{
    TrapezoidTrajectory trajectory;
    trajectory.initialize({.0002f, acceleration, deceleration, 10});
    trajectory.reset(0, initial_velocity);
    TrapezoidTrajectory::Reference ref{};
    float previous_velocity = initial_velocity;
    float previous_position = 0;
    for (unsigned i = 0; i < 200000; ++i)
    {
        check(trajectory.update(target, 20, ref), "合法轨迹应可推进");
        check(std::isfinite(ref.pos_ref_rad) && std::isfinite(ref.vel_ref_rad_s), "参考应有限");
        check(std::abs(ref.vel_ref_rad_s - previous_velocity) <=
                  std::fmax(acceleration, deceleration) * .0002f + .002f,
              "跨段与终点速度不能跳变");
        check(std::abs(ref.pos_ref_rad - previous_position) <=
                  std::fmax(10.f, std::abs(initial_velocity)) * .0002f + .0001f,
              "跨段与终点位置不能跳变");
        previous_velocity = ref.vel_ref_rad_s;
        previous_position = ref.pos_ref_rad;
        if (trajectory.state.settled)
        {
            check(ref.pos_ref_rad == target && ref.vel_ref_rad_s == 0, "应精确停在目标");
            return;
        }
    }
    check(false, "轨迹必须结束");
}
int main()
{
    for (float target : {-100.f, -1.f, 0.f, .01f, 1.f, 100.f})
    {
        for (float initial_velocity : {-30.f, -5.f, 0.f, 5.f, 30.f})
        {
            run(target, initial_velocity, 40, 60);
        }
    }
    TrapezoidTrajectory trajectory;
    trajectory.initialize({.0002f, 20, 20, 10});
    trajectory.reset(0);
    TrapezoidTrajectory::Reference ref{};
    check(trajectory.update(10, 20, ref) &&
              std::abs(trajectory.state.duration_s - 1.5f) < .00001f,
          "长距离应按加速、匀速、减速计算时间");
    trajectory.reset(0);
    check(trajectory.update(1, 20, ref) &&
              std::abs(trajectory.state.duration_s - 2 * std::sqrt(1.f / 20)) < .00001f,
          "短距离应退化为三角轨迹");
    for (unsigned i = 0; i < 100; ++i)
    {
        trajectory.update(10, 20, ref);
    }
    const float previous_velocity = ref.vel_ref_rad_s;
    trajectory.cfg.acc_lim_rad_s2 = 10;
    trajectory.cfg.dec_lim_rad_s2 = 30;
    trajectory.cfg.vel_lim_rad_s = 5;
    check(trajectory.update(-1, 20, ref) && std::abs(ref.vel_ref_rad_s - previous_velocity) < .01f,
          "运行中改目标和限制应保留速度连续性");
    trajectory.cfg.acc_lim_rad_s2 = std::numeric_limits<float>::quiet_NaN();
    check(!trajectory.update(1, 20, ref), "实时配置非有限值应拒绝");
    trajectory.cfg.acc_lim_rad_s2 = 20;
    trajectory.cfg.vel_lim_rad_s = 0;
    check(!trajectory.update(1, 20, ref), "零轨迹速度应拒绝");
    std::puts("梯形轨迹测试通过：三角/梯形、正反向、非零初速度、超速及在线重规划。");
}
