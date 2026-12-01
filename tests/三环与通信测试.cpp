#include "axis.hpp"
#include "device_config.h"
#include "comm.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

extern void flash_reset();
namespace
{
void check(bool ok, const char* text)
{
    if (!ok)
    {
        std::fprintf(stderr, "失败：%s\n", text);
        std::exit(1);
    }
}
std::vector<uint8_t> frame(uint8_t cmd, std::vector<uint8_t> data = {}, uint8_t id = 3)
{
    std::vector<uint8_t> result{0x55, 0xAA, uint8_t(data.size() + 1U), id, cmd};
    result.insert(result.end(), data.begin(), data.end());
    uint8_t sum = 0;
    for (unsigned i = 2; i < result.size(); ++i)
    {
        sum += result[i];
    }
    result.push_back(sum);
    return result;
}
void reset()
{
    axis.initialize();
}
void testProtocol()
{
    flash_reset();
    reset();
    LegacyProtocol protocol(axis);
    protocol.reset({3, 3, 80, 60, 1000, 800, 1800});
    uint8_t out[128];
    auto send = [&](const std::vector<uint8_t>& in) {
        return protocol.process(in.data(), in.size(), out);
    };
    check(send(frame(0x30)) == 20 && axis.command.mode == Axis::State::Off,
          "G474 点名只能查询，不能自动请求位置零点");
    axis.command.mode = Axis::State::Calibrating;
    check(send(frame(0x30)) == 20 && axis.command.mode == Axis::State::Calibrating,
          "上电校准期间应正常应答且点名不能中止标定");
    check(send(frame(0x32, {0x29, 0, 5, 0})) == 20 && axis.command.pos_tgt_rad == 5 &&
              axis.command.mode == Axis::State::Position,
          "G474 在校准期间的位置命令应保留为校准后目标");
    axis.command.mode = Axis::State::Off;
    axis.estimate.vel_est_rad_s = -10;
    axis.estimate.pos_est_rad = 12.5f;
    axis.foc.iq_a = -.123f;
    check(send(frame(0x30)) == 20 && out[0] == 0xAA && out[1] == 0x55 && out[2] == 15,
          "点名回复长度和帧头应与 G474 一致");
    check(out[11] == 123 && out[12] == 0 && static_cast<int16_t>(out[13] | (out[14] << 8U)) == -95,
          "状态帧应返回绝对 Iq 毫安及有符号实际 rpm");
    auto damaged = frame(0x32, {0x29, 0, 100, 0});
    damaged.back() ^= 1;
    check(send(damaged) == 0 && axis.command.mode == Axis::State::Off, "损坏帧不能产生运动请求");
    check(send(frame(0x32, {0x29, 0, 100, 0}, 7)) == 0, "其他 ID 不能控制本轴");
    check(send(frame(0x32, {0x29, 0, 100})) == 0, "奇数寄存器载荷必须拒绝");
    check(send(frame(0x32, {0x29, 0, 0xFB, 0xFF})) == 20 && axis.command.pos_tgt_rad == -5 &&
              axis.command.mode == Axis::State::Position,
          "位置写入应按有符号电机轴 rad 接入三环");
    check(send(frame(0x33, {0x29, 0, 25, 0, 10, 0, 20, 0, 30, 0, 40, 0})) == 0 &&
              axis.command.pos_tgt_rad == 25,
          "同步位置应取 ID3 槽且不应答");
    axis.estimate.pos_est_rad = 50;
    check(send(frame(0x32, {0x18, 0, 1, 0})) == 20 && axis.estimate.pos_offset_rad == 50 &&
              axis.command.pos_tgt_rad == 50,
          "写机械零点应原地保持，不改变电角度校准");
    check(send(frame(0x32, {0x29, 0, 10, 0})) == 20 && axis.command.pos_tgt_rad == 60,
          "位置应应用机械零点");
    check(send(frame(0x32, {0x40, 0, 0xD0, 0x07, 0xC4, 0x09, 0xF4, 0x01})) == 20,
          "连续增益写入应成功保存");
    Controller::Config cfg{.0002f, 0, 0, 0, 20};
    check(loop_cfg::read(cfg) && cfg.pos_gain == 20 && cfg.vel_gain == .0025f &&
              cfg.vel_i_gain == .05f,
          "三个定点增益应正确保存并恢复");
    check(dev_cfg_read() == 0 && device_id_read() == 99, "空参数页应使用未分配 ID99");
    check(dev_cfg_write_identity(0, 4) && dev_cfg_write(1) && motor_slot_read() == 4 &&
              device_id_read() == 7,
          "修改左右手必须保留电机序号，复位读取为对应 ID");
    check(dev_cfg_write_identity(0, 1), "恢复默认身份后继续协议测试");
    const uint8_t right[8] = {0, 15, 7, 0, 3, 19, 11, 0};
    for (unsigned i = 0; i < 8; ++i)
    {
        check(dev_cfg_id(i, 0) == right[i], "右手全部地址组合应匹配 G491");
    }
    check(send(frame(0x32, {0x1A, 0, 1, 0})) == 20 && dev_cfg_read() == 1,
          "左右手参数应保存，重启后用于新 ID");
    check(send(frame(0x31, {0x16, 0, 35})) == 0, "超长读取应拒绝");
    axis.runtime.error = Axis::Overcurrent;
    check(send(frame(0x30)) == 20 && (out[18] & 4U), "硬过流应映射到 G474 原始 bit2");
    axis.runtime.error = 0;
    axis.encoder.calibration.status.error = 1;
    check(send(frame(0x30)) == 20 && (out[18] & 8U), "编码器错误应映射到 G474 原始 bit3");
}
void testHandConfiguration()
{
    for (uint8_t slot = 1; slot <= 5; ++slot)
    {
        flash_reset();
        reset();
        check(dev_cfg_write_identity(0, slot), "先保存该电机基础身份");
        const uint8_t base_id = device_id_read();
        LegacyProtocol protocol(axis);
        protocol.reset({base_id, 3, 80, 60, 1000, 800, 1800});
        uint8_t out[128];
        auto send = [&](uint8_t cmd, std::vector<uint8_t> data) {
            auto request = frame(cmd, data, base_id);
            return protocol.process(request.data(), request.size(), out);
        };
        axis.command.mode = Axis::State::Position;
        check(send(0x32, {0x1A, 0, 2, 0}) == 0 && dev_cfg_read() == 0,
              "非法左右手值必须拒绝且不能更改身份");
        check(send(0x32, {0x1A, 0, 1, 0, 1, 0}) == 0, "左右手配置禁止混入连续多寄存器写入");
        check(send(0x32, {0x1A, 0, 1, 0}) == 20 && out[3] == base_id &&
                  axis.command.mode == Axis::State::Off,
              "配置左手必须停机，并继续用旧 ID 应答");
        check(dev_cfg_read() == 1 && motor_slot_read() == slot && device_id_read() == 22 - base_id,
              "配置左手必须保留固定序号，并在下一次启动读取反序 ID");
        check(send(0x31, {0x1A, 0, 1}) == 10 && out[7] == 1 && out[8] == 0,
              "上位机应能在旧 ID 下读回已保存的左手参数");
        check(protocol.deviceId() == base_id, "写手别不能在应答之前切换运行 ID");
        check(send(0x32, {0x1A, 0, 0, 0}) == 20 && dev_cfg_read() == 0 &&
                  motor_slot_read() == slot && device_id_read() == base_id,
              "配置回右手后应恢复基础 ID，序号始终不变");
    }
}
void testHandBroadcast()
{
    for (uint8_t slot = 1; slot <= 5; ++slot)
    {
        flash_reset();
        reset();
        check(dev_cfg_write_identity(0, slot), "保存基础身份用于广播试验");
        const uint8_t id = device_id_read();
        LegacyProtocol protocol(axis);
        protocol.reset({id, 3, 80, 60, 1000, 800, 1800});
        uint8_t out[128];
        auto send = [&](const std::vector<uint8_t>& request) {
            return protocol.process(request.data(), request.size(), out);
        };
        axis.command.mode = Axis::State::Position;
        auto bad = frame(0x32, {0x1A, 0, 1, 0}, 0xFF);
        bad.back() ^= 1;
        check(send(bad) == 0 && dev_cfg_read() == 0 && axis.command.mode == Axis::State::Position,
              "损坏广播不能写 Flash 或停止运动");
        for (const auto &request :
             {frame(0x30, {}, 0xFF), frame(0x31, {0x1A, 0, 1}, 0xFF), frame(0x32, {0x29, 0, 5, 0}, 0xFF),
              frame(0x32, {0x1A, 0, 2, 0}, 0xFF), frame(0x32, {0x1A, 0, 1, 0, 1, 0}, 0xFF)})
        {
            check(send(request) == 0 && dev_cfg_read() == 0 &&
                      axis.command.mode == Axis::State::Position,
                  "广播查询、位置、非法手别及混合写入都必须无动作无应答");
        }
        check(send(frame(0x32, {0x1A, 0, 1, 0}, 0xFF)) == 0 &&
                  uart_debug.result == UartDebug::Result::HandBroadcast &&
                  axis.command.mode == Axis::State::Off,
              "合法广播应停机并保存，不生成串口应答");
        check(dev_cfg_read() == 1 && motor_slot_read() == slot && device_id_read() == 22 - id &&
                  protocol.deviceId() == id,
              "五颗广播切左手后保持各自序号与旧运行地址，复位后映射新 ID");
        check(send(frame(0x31, {0x1A, 0, 1}, id)) == 10 && out[7] == 1,
              "统一复位之前仍可单独用旧 ID 验证 Flash 手别");
        check(send(frame(0x32, {0x1A, 0, 0, 0}, 0xFF)) == 0 && dev_cfg_read() == 0 &&
                  device_id_read() == id,
              "广播回右手应恢复基础 ID，仍然不应答");
    }
}
void testFrames()
{
    FrameDecoder decoder;
    auto in = frame(0x30);
    unsigned frames = 0;
    for (auto byte : in)
    {
        if (decoder.push(byte, 0))
        {
            ++frames;
        }
    }
    for (auto byte : in)
    {
        if (decoder.push(byte, 1))
        {
            ++frames;
        }
    }
    check(frames == 2 && decoder.expected == 6, "分包粘包应逐帧提取");
    decoder.push(0x55, 2);
    decoder.push(0xAA, 2);
    decoder.push(70, 2);
    for (auto byte : in)
    {
        if (decoder.push(byte, 20))
        {
            ++frames;
        }
    }
    check(frames == 3, "残帧超时后应能接收新帧");
    decoder.reset();
    const uint8_t boot[14] = {0x1A, 0x7E, 14, 1, 3, 0x80, 0, 1, 0xFE, 0xAA, 0x55, 0, 14, 13};
    unsigned done = 0;
    for (auto byte : boot)
    {
        done += decoder.push(byte, 21);
    }
    check(done == 1 && decoder.expected == 14, "升级透传帧应使用固定 14 字节组帧");
}
void markReady()
{
    axis.runtime.power_state = Axis::PowerState::Running;
    axis.encoder.calibration.status.state = RotorCalibration::State::Ready;
    axis.encoder.calibration.status.direction = 1;
    axis.current_sense.state = CurrentSense::State::Ready;
    axis.current_sense.measurement.current_valid = true;
    axis.current_sense.measurement.vbus_v = 12.0f;
}
void testReferences()
{
    reset();
    markReady();
    axis.command.mode = Axis::State::Velocity;
    axis.command.vel_tgt_rad_s = 10;
    axis.controlTick();
    check(axis.controller.output.vel_ref_rad_s == 10, "默认速度给定没有斜坡");
    axis.config.vel_ramp_rate_rad_s2 = 100;
    axis.command.vel_tgt_rad_s = -10;
    axis.controlTick();
    check(std::abs(axis.controller.output.vel_ref_rad_s - 9.98f) < .00001f,
          "反向给定每拍应按加速度限制推进");
    axis.command.mode = Axis::State::Current;
    axis.command.iq_tgt_a = .2f;
    axis.controlTick();
    check(axis.controller.output.iq_ref_a == .2f, "正常电流给定不能恢复旧斜坡");
    axis.command.iq_tgt_a = -.2f;
    axis.controlTick();
    check(axis.controller.output.iq_ref_a == -.2f, "反向电流也应直接给定");
    axis.encoder.estimate.vel_rad_s = 5;
    axis.command.mode = Axis::State::Velocity;
    axis.controlTick();
    check(std::abs(axis.controller.output.vel_ref_rad_s - 4.98f) < .00001f,
          "进入速度斜坡应从反馈速度开始");
    axis.command.mode = Axis::State::Position;
    axis.command.pos_tgt_rad = 20;
    axis.controlTick();
    check(axis.trajectory_.state().vel_ref_rad_s < .01f, "与 G491 一致：进入位置模式从零轨迹速度起步");
}
void testG491PositionBehavior()
{
    reset();
    markReady();
    axis.config.pos_filter_bw_hz = 0.0f;
    check(axis.trajectory_.config().acc_lim_rad_s2 == 20000.0f &&
              axis.trajectory_.config().jerk_lim_rad_s3 == 250000.0f,
          "S 曲线应沿用 G491 加速度及加加速度");
    axis.command.mode = Axis::State::Position;
    axis.command.pos_tgt_rad = 0.0f;
    axis.encoder.estimate.pos_rad = -4.0f;
    axis.controlTick();
    /// 在终点建立已结束轨迹，验证输出端 1.0° 对应电机轴约 4.4986 rad 的死区。
    axis.trajectory_.reset(0.0f);
    axis.controlTick();
    check(axis.controller.output.vel_ref_rad_s == 0.0f,
          "距目标 4 rad 应处于到位死区内");
    axis.encoder.estimate.pos_rad = -5.0f;
    axis.controlTick();
    check(axis.controller.output.vel_ref_rad_s > 0.0f,
          "距目标 5 rad 应退出到位死区并纠偏");

    SCurveTrajectory profile;
    profile.initialize({0.0002f, 20000.0f, 250000.0f});
    profile.reset(0.0f);
    SCurveTrajectory::Reference ref{};
    float previous_acceleration = 0.0f;
    for (unsigned i = 0; i < 200U; ++i)
    {
        check(profile.update(2000.0f, 1800.0f, ref), "G491 压限位轨迹应正常规划");
        check(std::abs(ref.acc_ref_rad_s2 - previous_acceleration) <= 50.1f,
              "S 曲线加速度每 200 us 的变化不能超过 jerk×dt");
        previous_acceleration = ref.acc_ref_rad_s2;
    }
    check(ref.acc_ref_rad_s2 > 0.0f && ref.acc_ref_rad_s2 < 20000.0f,
          "S 曲线起步不能像梯形轨迹一样立即使用最大加速度");
}

void testStalledReverseResync()
{
    reset();
    markReady();
    axis.config.pos_filter_bw_hz = 0.0f;
    axis.command.mode = Axis::State::Position;
    axis.command.pos_tgt_rad = 2850.0f;
    axis.encoder.estimate.pos_rad = 934.0f;
    axis.encoder.estimate.vel_rad_s = 0.0f;
    /* 模拟在 934 rad 顶到机械限位，轨迹参考继续空跑到目标 2850 rad。 */
    for (unsigned i = 0; i < 10000U; ++i)
    {
        axis.controlTick();
    }
    check(axis.trajectory_.state().pos_ref_rad > 2000.0f, "顶限位期间开环轨迹参考会继续推进");
    check(axis.controller.output.iq_ref_a > 0.0f, "顶限位期间保持正向出力");

    /* 反向给定 0 rad：首拍即应拉回 934 rad 起步并立刻产生负向速度与电流指令。 */
    axis.command.pos_tgt_rad = 0.0f;
    axis.controlTick();
    check(axis.trajectory_.state().pos_ref_rad <= 934.0f,
          "顶限位反向新目标必须立即从实际位置重规划，不能从跑飞参考空退");
    check(axis.controller.output.vel_ref_rad_s < 0.0f && axis.controller.output.iq_ref_a < 0.0f,
          "顶限位反向首拍必须立刻输出负向控制");

    /* 负向限位同理：卡在 -50 rad、目标 -2000 rad 后反向给 +150 rad，首拍立即正向出力。 */
    axis.command.pos_tgt_rad = -2000.0f;
    axis.encoder.estimate.pos_rad = -50.0f;
    for (unsigned i = 0; i < 10000U; ++i)
    {
        axis.controlTick();
    }
    check(axis.trajectory_.state().pos_ref_rad < -1000.0f, "负向限位参考已跑飞");
    axis.command.pos_tgt_rad = 150.0f;
    axis.controlTick();
    check(axis.trajectory_.state().pos_ref_rad >= -50.0f &&
              axis.controller.output.vel_ref_rad_s > 0.0f &&
              axis.controller.output.iq_ref_a > 0.0f,
          "负向限位反向首拍必须立刻输出正向控制");
}

void testPosFilterSmoothingAndStall()
{
    reset();
    markReady();
    check(axis.config.pos_filter_bw_hz == 4.0f, "默认应启用 4 Hz 二阶临界阻尼位置滤波");
    axis.command.mode = Axis::State::Position;
    axis.encoder.estimate.pos_rad = 0.0f;
    axis.encoder.estimate.vel_rad_s = 0.0f;

    /* 模拟 15 Hz（每 333 拍 ≈ 66.6 ms）阶梯位置流：每步 +10 rad（平均约 150 rad/s）。 */
    float min_vel_after_warmup = 1e9f;
    float max_vel_after_warmup = 0.0f;
    for (unsigned step = 1U; step <= 12U; ++step)
    {
        axis.command.pos_tgt_rad = static_cast<float>(step * 10U);
        for (unsigned tick = 0U; tick < 333U; ++tick)
        {
            axis.controlTick();
            /* 模拟跟随滤波参考，验证滤波速度前馈本身连续不归零。 */
            axis.encoder.estimate.pos_rad = axis.pos_filter.pos_ref_rad;
            axis.encoder.estimate.vel_rad_s = axis.pos_filter.vel_ref_rad_s;
            if (step >= 4U)
            {
                min_vel_after_warmup = std::min(min_vel_after_warmup, axis.pos_filter.vel_ref_rad_s);
                max_vel_after_warmup = std::max(max_vel_after_warmup, axis.pos_filter.vel_ref_rad_s);
            }
        }
    }
    check(min_vel_after_warmup > 80.0f && max_vel_after_warmup < 240.0f,
          "15 Hz 阶梯流下二阶位置滤波速度必须连续平滑，不能在台阶间刹停归零");

    /* 模拟顶到限位卡在 934 rad，目标给到 2850 rad：滤波参考必须被钳位，反向首拍立刻负向出力。 */
    axis.encoder.estimate.pos_rad = 934.0f;
    axis.encoder.estimate.vel_rad_s = 0.0f;
    axis.pos_filter.pos_ref_rad = 934.0f;
    axis.pos_filter.vel_ref_rad_s = 0.0f;
    axis.command.pos_tgt_rad = 2850.0f;
    for (unsigned i = 0U; i < 5000U; ++i)
    {
        axis.controlTick();
    }
    check(axis.pos_filter.pos_ref_rad <= 934.0f + 25.01f,
          "顶限位时位置滤波参考必须受最大跟随超前钳位，不能空跑飞掉");
    axis.command.pos_tgt_rad = 0.0f;
    axis.controlTick();
    check(axis.pos_filter.pos_ref_rad <= 934.0f &&
              axis.controller.output.vel_ref_rad_s < 0.0f &&
              axis.controller.output.iq_ref_a < 0.0f,
          "位置滤波模式顶限位反向首拍必须立刻输出负向控制");

    /* 高速巡航（1700 rad/s）碰到 +25 rad 跟随超前钳位时，速度前馈必须贴合实际速度而不能跌零急刹。 */
    axis.encoder.estimate.pos_rad = 500.0f;
    axis.encoder.estimate.vel_rad_s = 1700.0f;
    axis.pos_filter.pos_ref_rad = 524.9f;
    axis.pos_filter.vel_ref_rad_s = 1750.0f;
    axis.command.pos_tgt_rad = 900.0f;
    axis.controlTick();
    check(axis.pos_filter.vel_ref_rad_s >= 1699.0f,
          "高速巡航触发跟随钳位时速度前馈不得清零导致速度深坑");
}

void testOuterPlant(Axis::State mode)
{
    reset();
    markReady();

    axis.config.curr_lim_a = .3f;
    axis.config.vel_lim_rad_s = 30;
    axis.command.mode = mode;
    axis.command.vel_tgt_rad_s = 10;
    axis.command.pos_tgt_rad = 5;
    double position = 0, velocity = 0;
    for (unsigned tick = 0; tick < 50000U; ++tick)
    {
        axis.encoder.estimate.pos_rad = position;
        axis.encoder.estimate.vel_rad_s = velocity;
        axis.controlTick();
        const auto output = axis.currentTick({tick / 5U, 0U, true, false, true, true});
        const float iq = axis.controller.output.iq_ref_a;
        check(output.enable && axis.foc.iq_ref_a == iq, "机械外环应把参考直接交给轴内 FOC");
        check(std::abs(iq) <= .300001f, "外环 Iq 必须受电流上限约束");
        /* 独立机械模型只验证级联反馈的数据流与基本收敛，不作为实机惯量。 */
        velocity += .0002 * (2000 * iq - 10 * velocity);
        position += .0002 * velocity;
        axis.foc.iq_a = iq;
    }
    if (mode == Axis::State::Velocity)
    {
        check(std::abs(velocity - 10) < .05, "速度 PI 应收敛到给定值");
    }
    else
    {
        check(std::abs(position - 5) < .8 &&
                  axis.pos_hold.phase == Axis::PositionHold::Phase::Holding,
              "位置三环应进入按实际减速比计算的到位保持窗口");
    }
}
void testSerialClearFault()
{
    flash_reset();
    reset();
    LegacyProtocol protocol(axis);
    protocol.reset({3, 3, 80, 60, 1000, 800, 1800});
    uint8_t out[128];
    auto send = [&](const std::vector<uint8_t>& in) {
        return protocol.process(in.data(), in.size(), out);
    };
    axis.command.mode = Axis::State::Position;
    axis.trip(Axis::Overcurrent);
    check(send(frame(0x30)) == 20 && (out[18] & 0x04U) != 0U, "硬过流锁存时状态帧应上报 bit2");
    check(send(frame(0x32, {0x2F, 0, 0, 0})) == 20, "串口写 0x2F=0 应正常应答");
    check(axis.command.mode == Axis::State::Off && axis.command.clear_errors,
          "串口写 0x2F=0 应停机并置位底层清故障请求");
    axis.currentTick({1U, 0U, true, false, false, false});
    check(axis.runtime.error == 0U && axis.runtime.power_state == Axis::PowerState::Off &&
              !axis.command.clear_errors,
          "清故障请求执行后应解除锁存并回到 Off 状态");
    check(send(frame(0x30)) == 20 && out[18] == 0U, "清故障后状态帧故障码应归零");
}
} // namespace
int main()
{
    testProtocol();
    testHandConfiguration();
    testHandBroadcast();
    testFrames();
    testReferences();
    testG491PositionBehavior();
    testStalledReverseResync();
    testPosFilterSmoothingAndStall();
    testSerialClearFault();
    testOuterPlant(Axis::State::Velocity);
    testOuterPlant(Axis::State::Position);
    std::puts("三环与通信测试通过：速度跟踪、位置保持、G474 字节布局及 Flash 参数。");
}
