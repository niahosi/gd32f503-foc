#include "axis.hpp"
#include "motor_core.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>

namespace
{
constexpr double tau = 6.283185307179586;
void check(bool ok, const char* message)
{
    if (!ok)
    {
        std::fprintf(stderr, "失败：%s\n", message);
        std::exit(1);
    }
}
Axis::CurrentInput inputReady()
{
    return {0U, 65000U, true, false, false, true};
}
void ready(Axis& item)
{
    item.initialize(65000U);
    item.current_sense.state = CurrentSense::State::Ready;
    item.current_sense.measurement.current_valid = true;
    item.current_sense.measurement.vbus_v = 12.0f;
    item.encoder.calibration.status.state = RotorCalibration::State::Ready;
    item.encoder.calibration.status.direction = 1;
    item.runtime.power_state = Axis::PowerState::Ready;
    item.command.mode = Axis::State::Current;
    item.command.iq_tgt_a = .1f;
    item.controlTick();
}
Axis::CurrentInput startAndCalibrateCurrent(Axis& item, Axis::State requested)
{
    item.initialize(65000U);
    auto input = inputReady();
    item.current_sense.observe({{2048, 2048, 2048}, 931});
    check(!item.currentTick(input).wake, "无命令上电不能唤醒驱动");
    item.command.mode = requested;
    item.command.vel_tgt_rad_s = 10;
    item.controlTick();
    auto out = item.currentTick(input);
    check(out.wake && !out.enable && item.runtime.power_state == Axis::PowerState::Waking,
          "首个运动目标应先唤醒，不开启 PWM");
    input.now_ms = 4;
    check(!item.currentTick(input).start_calibration, "唤醒不足 5 ms 不能标定");
    input.now_ms = 5;
    out = item.currentTick(input);
    check(out.start_calibration && !out.enable, "唤醒后只启动运行零偏");
    item.current_sense.startCalibration();
    for (unsigned i = 0; i < adc_config::hardware.settle_samples + 1024U; ++i)
    {
        item.current_sense.observe({{2040, 2050, 2048}, 931});
        input.now_ms = 5U + i / 30U;
        item.currentTick(input);
    }
    check(item.current_sense.state == CurrentSense::State::Ready &&
              item.runtime.power_state == Axis::PowerState::CurrentCalibration,
          "零偏完成拍还不是有效反馈");
    item.current_sense.observe({{2040, 2050, 2048}, 931});
    item.currentTick(input);
    check(item.runtime.power_state == Axis::PowerState::Ready, "下一有效采样拍才进入就绪");
    return input;
}
void testStartup(Axis::State requested = Axis::State::Velocity,
                 bool position_during_calibration = false)
{
    Axis item;
    auto input = startAndCalibrateCurrent(item, requested);
    item.controlTick();
    auto out = item.currentTick(input);
    check(out.enable && out.guard_ms == 20U &&
              item.runtime.power_state == Axis::PowerState::EncoderCalibration,
          "未建立电角度应自动进入搜 Z 电流环并开启硬件看门狗");
    input.outputs_active = true;
    if (position_during_calibration)
    {
        item.command.pos_tgt_rad = 5;
        item.command.mode = Axis::State::Position;
        item.controlTick();
    }
    for (unsigned tick = 1;
         tick < 30000U && item.runtime.power_state == Axis::PowerState::EncoderCalibration; ++tick)
    {
        if (tick % 6U == 0U && item.encoder.calibration.status.state == RotorCalibration::State::Search)
        {
            input.encoder_count = static_cast<uint16_t>(input.encoder_count + 5U);
        }
        item.encoder.estimate.index_events = (tick >= 6000U ? 1U : 0U) + (tick >= 12000U ? 1U : 0U);
        input.now_ms = 52U + tick / 30U;
        out = item.currentTick(input);
        check(item.runtime.error == 0U, "正常搜 Z 和对齐不能产生错误");
    }
    check(item.encoder.calibration.status.state == RotorCalibration::State::Ready && !out.enable &&
              out.wake && item.runtime.power_state == Axis::PowerState::Ready &&
              item.current_sense.state == CurrentSense::State::Ready,
          "对齐结束应关闭三相输出，保留电角度标定和电流零偏");
    input.outputs_active = false;
    item.controlTick();
    out = item.currentTick(input);
    if (requested == Axis::State::Calibrating && !position_during_calibration)
    {
        check(item.command.mode == Axis::State::Off &&
                  item.runtime.state == Axis::State::Off &&
                  item.runtime.power_state == Axis::PowerState::Ready && item.runtime.error == 0,
              "上电仅校准时完成后应停机，不能自动追逐零位置");
        item.controlTick();
        out = item.currentTick(input);
        check(out.wake && !out.enable && !out.start_calibration,
              "校准完成后无运动命令应保持待机");
        return;
    }
    check(out.wake && out.enable && !out.start_calibration && out.guard_ms == 20U &&
              item.runtime.power_state == Axis::PowerState::Running &&
              item.runtime.state ==
                  (position_during_calibration ? Axis::State::Position : requested) &&
              item.runtime.drive == Axis::DriveMode::Encoder,
          "外环应使用轴内编码器和 FOC 连续运行");
}
void testFaults()
{
    for (unsigned fault = 0; fault < 9; ++fault)
    {
        Axis item;
        ready(item);
        auto input = inputReady();
        check(item.currentTick(input).enable, "故障试验应先正常启动");
        input.outputs_active = true;
        uint32_t error = 0;
        switch (fault)
        {
        case 0:
            input.bus_fresh = false;
            error = Axis::Bus;
            break;
        case 1:
            input.driver_fault = true;
            error = Axis::Driver;
            break;
        case 2:
            item.current_sense.measurement.current_valid = false;
            error = Axis::Sample;
            break;
        case 3:
            item.current_sense.measurement.current_a[0] = 1.31f;
            error = Axis::Overcurrent;
            break;
        case 4:
            item.current_sense.measurement.current_a[0] =
                item.current_sense.measurement.current_a[1] = .7f;
            error = Axis::Overcurrent;
            break;
        case 5:
            input.outputs_active = false;
            error = Axis::HardwareStop;
            break;
        case 6:
            input.hardware_ready = false;
            error = Axis::HardwareStop;
            break;
        case 7:
            item.config.adc_offset_ticks = 2300U;
            error = Axis::Deadline;
            break;
        default:
            item.foc.cfg.ki = std::numeric_limits<float>::quiet_NaN();
            error = Axis::Modulation;
            break;
        }
        Axis::ControlOutput out{};
        if (error == Axis::Overcurrent)
        {
            /* 1.30 A ~ 1.45 A 需连续 3 拍（100 μs）才跳闸以抑制单拍毛刺。 */
            check(item.currentTick(input).enable && item.runtime.error == 0,
                  "单拍 1.31~1.40 A 毛刺不应误触发硬过流");
            check(item.currentTick(input).enable && item.runtime.error == 0,
                  "连续 2 拍 1.31~1.40 A 仍处于抗毛刺窗口内");
            out = item.currentTick(input);
        }
        else
        {
            out = item.currentTick(input);
        }
        check(!out.enable && !out.wake && !out.feed_guard && (item.runtime.error & error),
              "保护仍须撤销输出并锁存到 axis.runtime.error");
        check(item.runtime.power_state == Axis::PowerState::Fault &&
                  item.current_sense.state == CurrentSense::State::Observing,
              "故障应立即废除电流零偏");
        check(!item.currentTick(input).enable, "故障不能自动恢复");
        item.command.mode = Axis::State::Off;
        item.command.clear_errors = true;
        check(!item.currentTick(input).enable && item.runtime.error == 0 &&
                  item.runtime.power_state == Axis::PowerState::Off && !item.command.clear_errors,
              "清故障只回停机态，不恢复旧目标");
    }
    Axis observation;
    ready(observation);
    auto observation_input = inputReady();
    check(observation.currentTick(observation_input).enable, "观测试验应先启动");
    observation_input.outputs_active = true;
    observation.current_sense.measurement.current_a[0] = .2f;
    observation.current_sense.measurement.current_a[1] = .2f;
    observation.current_sense.measurement.current_a[2] = -1.4f;
    check(observation.currentTick(observation_input).enable && observation.runtime.error == 0,
          "实测 C 超限和实测三相和异常不能影响 A/B 闭环");
    const float previous_id = observation.foc.id_a, previous_iq = observation.foc.iq_a;
    observation.current_sense.measurement.current_a[2] = std::numeric_limits<float>::quiet_NaN();
    check(observation.currentTick(observation_input).enable &&
              observation.foc.id_a == previous_id && observation.foc.iq_a == previous_iq,
          "实测 C 非有限值也不应进入反馈或故障判断");
    Axis stopped;
    ready(stopped);
    auto input = inputReady();
    stopped.currentTick(input);
    input.outputs_active = true;
    stopped.stopControl();
    auto out = stopped.currentTick(input);
    check(out.wake && !out.enable && stopped.foc.iq_ref_a == 0 &&
              stopped.runtime.state == Axis::State::Off &&
              stopped.runtime.drive == Axis::DriveMode::Off &&
              stopped.runtime.power_state == Axis::PowerState::Ready &&
              stopped.current_sense.state == CurrentSense::State::Ready,
          "停止请求应在下一电流拍撤销输出和目标，保留电流零偏");
    input.outputs_active = false;
    stopped.command.mode = Axis::State::Current;
    stopped.controlTick();
    out = stopped.currentTick(input);
    check(out.wake && out.enable && !out.start_calibration && out.guard_ms == 20U &&
              stopped.runtime.power_state == Axis::PowerState::Running,
          "普通停机后应直接恢复电流环");
    input.outputs_active = true;
    stopped.stopControl();
    stopped.currentTick(input);
    input.outputs_active = false;
    stopped.command.clear_errors = true;
    out = stopped.currentTick(input);
    check(!out.wake && !out.enable && stopped.runtime.power_state == Axis::PowerState::Off &&
              stopped.current_sense.state == CurrentSense::State::Observing,
          "待机时清故障也应关闭驱动并废除零偏");
    Axis timeout;
    timeout.initialize();
    timeout.command.mode = Axis::State::Current;
    timeout.current_sense.measurement.vbus_v = 12;
    timeout.controlTick();
    input = inputReady();
    timeout.currentTick(input);
    input.now_ms = 5;
    timeout.currentTick(input);
    input.now_ms = 106;
    check(!timeout.currentTick(input).wake && (timeout.runtime.error & Axis::Calibration),
          "零偏标定超时仍须停止");
}
void testStopAndRecovery()
{
    Axis item;
    ready(item);
    auto input = inputReady();
    item.currentTick(input);
    input.outputs_active = true;
    item.config.curr_lim_a = .2f;
    item.config.oc_time_ms = 1U;
    for (unsigned i = 0; i < 5U; ++i)
    {
        item.foc.iq_a = .3f;
        item.controlTick();
    }
    check(item.runtime.oc_recovering, "连续超限应进入恢复等待");
    auto out = item.currentTick(input);
    check(out.wake && !out.enable && item.runtime.power_state == Axis::PowerState::Ready &&
              item.current_sense.state == CurrentSense::State::Ready &&
              item.command.mode == Axis::State::Current,
          "软过流应关闭三相输出并保留电流零偏及控制目标");
    input.outputs_active = false;
    for (unsigned i = 0; i < 499U; ++i)
    {
        item.controlTick();
        out = item.currentTick(input);
    }
    check(item.runtime.oc_recovering && out.wake && !out.enable,
          "100 ms 恢复等待期间应保持驱动唤醒且三相禁能");
    item.controlTick();
    out = item.currentTick(input);
    check(!item.runtime.oc_recovering && out.wake && out.enable && !out.start_calibration &&
              out.guard_ms == 20U && item.runtime.power_state == Axis::PowerState::Running,
          "软过流等待结束后应直接恢复 PWM");

    for (bool limit_current : {true, false})
    {
        Axis zero;
        ready(zero);
        zero.command.mode = limit_current ? Axis::State::Current : Axis::State::Velocity;
        zero.command.vel_tgt_rad_s = 10;
        zero.controlTick();
        input = inputReady();
        check(zero.currentTick(input).enable, "零限值停机试验应先启动");
        input.outputs_active = true;
        auto& limit = limit_current ? zero.config.curr_lim_a : zero.config.vel_lim_rad_s;
        const float previous_limit = limit;
        limit = 0;
        zero.controlTick();
        out = zero.currentTick(input);
        check(out.wake && !out.enable && zero.runtime.error == 0U && zero.foc.iq_ref_a == 0 &&
                  zero.runtime.power_state == Axis::PowerState::Ready &&
                  zero.current_sense.state == CurrentSense::State::Ready,
              "零限流或零限速应正常停机并保留电流零偏");
        limit = previous_limit;
        zero.controlTick();
        input.outputs_active = false;
        out = zero.currentTick(input);
        check(out.wake && out.enable && !out.start_calibration && out.guard_ms == 20U &&
                  zero.runtime.power_state == Axis::PowerState::Running,
              "解除零限值后应直接恢复 PWM");
    }

    Axis invalid;
    ready(invalid);
    input = inputReady();
    invalid.currentTick(input);
    input.outputs_active = true;
    invalid.controller.cfg.vel_i_gain = std::numeric_limits<float>::quiet_NaN();
    invalid.controlTick();
    check(!invalid.currentTick(input).enable && (invalid.runtime.error & Axis::ControllerFault),
          "无效外环参数仍需安全停机，错误归入轴唯一错误集合");
}

void testCalibrationDirections()
{
    for (int direction : {1, -1})
    {
        RotorCalibration item;
        uint16_t raw = 65000U;
        check(item.start(raw, 10U, .15f), "默认配置应能启动");
        for (unsigned tick = 0; tick < 2000U; ++tick)
        {
            raw = static_cast<uint16_t>(raw + direction * 5);
            item.update(raw, tick < 999U ? 10U : (tick < 1999U ? 11U : 12U));
        }
        check(item.status.state == RotorCalibration::State::Align &&
                  item.status.direction == direction,
              "16 位回绕后应正确识别 AB 方向");
        for (unsigned tick = 0; tick < 2500U && item.status.state == RotorCalibration::State::Align; ++tick)
        {
            item.update(raw, 12U);
        }
        check(item.status.state == RotorCalibration::State::Ready && item.phase(raw) == 0U &&
                  item.status.current_a <= .150001f,
              "对齐结果应正确且受轴电流限制");
    }
    RotorCalibration idle;
    idle.start(0, 0);
    for (unsigned i = 0; i < 15000U; ++i)
    {
        idle.update(0, 3);
    }
    check(idle.status.state == RotorCalibration::State::Failed &&
              idle.status.error == RotorCalibration::NoResponse,
          "静止伪 Z 不能通过校准");
}
void testCurrentPlant(float target)
{
    Axis item;
    ready(item);
    item.encoder.calibration.status.direction = -1;
    item.encoder.calibration.status.phase_offset = 0x40000000U;
    item.command.iq_tgt_a = target;
    item.controlTick();
    auto input = inputReady();
    auto out = item.currentTick(input);
    check(out.enable && out.guard_ms == 20U, "真实电角度电流环应正常启动");
    input.outputs_active = true;
    double alpha = 0, beta = 0;
    const double resistance = 2.25, decay = std::exp(-2.25 / (19e-6 * 30000.0));
    unsigned feeds = 0;
    for (unsigned tick = 1; tick <= 30000U; ++tick)
    {
        input.now_ms = tick / 30U;
        input.encoder_count = static_cast<uint16_t>(65000U - tick / 10U);
        auto& sample = item.current_sense.measurement;
        sample.current_a[0] = alpha;
        sample.current_a[1] = (-alpha + std::sqrt(3.0) * beta) / 2;
        sample.current_a[2] = (-alpha - std::sqrt(3.0) * beta) / 2;
        if (tick % 6U == 0U)
        {
            item.controlTick();
        }
        out = item.currentTick(input);
        check(out.enable && item.runtime.error == 0U, "真实电角度电流环应持续运行");
        feeds += out.feed_guard;
        const double va = 12 * (2 * out.duty.phase[0] - out.duty.phase[1] - out.duty.phase[2]) / 3;
        const double vb = 12 * (out.duty.phase[1] - out.duty.phase[2]) / std::sqrt(3.0);
        alpha = decay * alpha + (1 - decay) * va / resistance;
        beta = decay * beta + (1 - decay) * vb / resistance;
        const uint32_t expected =
            0U - (input.encoder_count & 4095U) * 3U * (UINT32_MAX / 4096U + 1U) - 0x40000000U;
        check(item.foc.phase_q32 == expected, "本拍控制相位必须来自当前原始计数和方向偏置");
        if (tick > 29000U)
        {
            check(std::abs(item.foc.iq_a - target) < .005f && std::abs(item.foc.id_a) < .005f,
                  "低电感 RL 模型正反 Iq 目标都应收敛");
        }
    }
    check(feeds == 1000U, "30 kHz 下每 30 拍续期一次硬件看门狗");
    item.disarm();
    check(item.foc.iq_ref_a == 0 && item.foc.iq_integral_ == 0 &&
              item.command.mode == Axis::State::Off && item.runtime.power_state == Axis::PowerState::Off &&
              item.current_sense.state == CurrentSense::State::Observing,
          "Flash 停机应清理目标和积分并废除电流零偏");
    check(item.encoder.calibration.status.state == RotorCalibration::State::Ready,
          "Flash 停机应保留电角偏置");
}
void testHardOvercurrentAntiGlitchAndAutoClear()
{
    Axis item;
    ready(item);
    auto input = inputReady();
    input.now_ms = 1000U;
    check(item.currentTick(input).enable, "初始应正常进入运行态");
    input.outputs_active = true;

    /* 1. 连续 2 拍 1.35 A 后恢复正常：去抖计数器清零，不跳闸。 */
    item.current_sense.measurement.current_a[0] = 1.35f;
    check(item.currentTick(input).enable && item.runtime.error == 0U, "第 1 拍 1.35 A 不应跳闸");
    check(item.currentTick(input).enable && item.runtime.error == 0U, "第 2 拍 1.35 A 不应跳闸");
    item.current_sense.measurement.current_a[0] = 0.2f;
    check(item.currentTick(input).enable && item.runtime.error == 0U, "恢复正常电流后应清零去抖计数");

    /* 2. 严重短路 > 1.45 A 单拍秒断，冷却 499 ms 仍保持 Fault，满 500 ms 自动清除。 */
    item.current_sense.measurement.current_a[0] = 1.50f;
    check(!item.currentTick(input).enable && item.runtime.error == Axis::Overcurrent &&
              item.runtime.power_state == Axis::PowerState::Fault,
          "超过 1.45 A 应单拍立即触发硬过流保护");
    item.current_sense.measurement.current_a[0] = 0.0f;
    input.outputs_active = false;
    input.now_ms = 1499U;
    item.currentTick(input);
    check(item.runtime.power_state == Axis::PowerState::Fault, "冷却未满 500 ms 不得提前清除");
    input.now_ms = 1500U;
    item.currentTick(input);
    check(item.runtime.error == 0U && item.runtime.power_state == Axis::PowerState::Off,
          "偶发硬过流冷却满 500 ms 且硬件健康时应自动清除并回到 Off");

    /* 3. 5 秒内累计第 2、3 次硬过流：第 3 次起永久锁死，满 1000 ms 也不自动清除。 */
    for (int strike = 2; strike <= 3; ++strike)
    {
        item.current_sense.state = CurrentSense::State::Ready;
        item.current_sense.measurement.current_valid = true;
        item.current_sense.measurement.vbus_v = 12.0f;
        item.runtime.power_state = Axis::PowerState::Ready;
        item.command.mode = Axis::State::Current;
        item.command.iq_tgt_a = 0.2f;
        item.controlTick();
        input.now_ms += 100U;
        input.outputs_active = false;
        check(item.currentTick(input).enable, "重入运行态应成功");
        input.outputs_active = true;
        item.current_sense.measurement.current_a[0] = 1.50f;
        check(!item.currentTick(input).enable && item.runtime.error == Axis::Overcurrent,
              "再次严重过流应跳闸");
        item.current_sense.measurement.current_a[0] = 0.0f;
        input.outputs_active = false;
        input.now_ms += 600U;
        item.currentTick(input);
        if (strike == 2)
        {
            check(item.runtime.error == 0U && item.runtime.power_state == Axis::PowerState::Off,
                  "第 2 次硬过流仍允许 500 ms 自动清除");
        }
        else
        {
            check(item.runtime.error == Axis::Overcurrent &&
                      item.runtime.power_state == Axis::PowerState::Fault,
                  "5 秒内连续 3 次硬过流必须永久锁死，禁止再自动清除");
        }
    }
    item.command.mode = Axis::State::Off;
    item.command.clear_errors = true;
    item.currentTick(input);
    check(item.runtime.error == 0U && item.runtime.power_state == Axis::PowerState::Off,
          "手动清故障仍可解除 3 次锁死状态");
}
} // namespace
int main()
{
    testStartup();
    testStartup(Axis::State::Calibrating);
    testStartup(Axis::State::Calibrating, true);
    testFaults();
    testHardOvercurrentAntiGlitchAndAutoClear();
    testStopAndRecovery();
    testCalibrationDirections();
    testCurrentPlant(.2f);
    testCurrentPlant(-.2f);
    std::puts("轴状态与电流闭环测试通过：自动标定、故障、停止、回绕、真实电角度和 RL 电流跟踪。");
}
