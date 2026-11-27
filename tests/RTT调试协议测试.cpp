#include "debug_link.hpp"
#include "device_config.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
extern void flash_reset();
static std::vector<std::vector<uint8_t>> replies;
static bool sink(const uint8_t* data, size_t size)
{
    replies.emplace_back(data, data + size);
    return true;
}
static void check(bool ok, const char* message)
{
    if (!ok)
    {
        std::fprintf(stderr, "失败：%s\n", message);
        std::exit(1);
    }
}
static uint16_t crc(const uint8_t* p, unsigned size)
{
    uint16_t value = 0xFFFF;
    for (unsigned i = 0; i < size; ++i)
    {
        value ^= p[i];
        for (unsigned j = 0; j < 8; ++j)
        {
            value = (value >> 1) ^ ((value & 1) ? 0xA001 : 0);
        }
    }
    return value;
}
static std::vector<uint8_t> frame(uint8_t command, std::vector<uint8_t> payload)
{
    std::vector<uint8_t> result{0xAA, 0x55, command, static_cast<uint8_t>(payload.size())};
    result.insert(result.end(), payload.begin(), payload.end());
    const auto sum = crc(result.data() + 2, result.size() - 2);
    result.push_back(sum & 255);
    result.push_back(sum >> 8);
    return result;
}
static void feed(DebugLink& link, uint8_t command, const std::vector<uint8_t>& payload,
                 uint32_t time = 0)
{
    for (auto byte : frame(command, payload))
    {
        link.receive(byte, time);
    }
}
static std::vector<uint8_t> target(uint8_t mode, float value)
{
    std::vector<uint8_t> result(5);
    result[0] = mode;
    std::memcpy(result.data() + 1, &value, 4);
    return result;
}
static void parameter(DebugLink& link, uint16_t id, float value)
{
    std::vector<uint8_t> p(6);
    p[0] = id & 255;
    p[1] = id >> 8;
    std::memcpy(p.data() + 2, &value, 4);
    feed(link, 0x12, p);
}
int main()
{
    flash_reset();
    axis.initialize();
    DebugLink link(axis, sink);
    feed(link, 1, target(3, 10));
    check(axis.command.mode == Axis::State::Velocity && axis.command.vel_tgt_rad_s == 10,
          "速度目标应真实接入轴");
    check(link.owned, "调试运行应获得控制权");
    for (unsigned i = 0; i < 15000; ++i)
    {
        link.sample();
    }
    check(axis.command.mode == Axis::State::Velocity, "500ms内租约仍有效");
    link.sample();
    check(axis.command.mode == Axis::State::Off && link.lease_timeouts == 1,
          "主循环不执行时也必须按采样计数停机");
    feed(link, 1, target(2, 0.2f), 1000);
    feed(link, 4, {}, 1400);
    link.poll(1800);
    check(axis.command.mode == Axis::State::Current, "有效心跳应延长租约");
    link.poll(1901);
    check(axis.command.mode == Axis::State::Off, "超时应停机");
    feed(link, 1, target(1, 1));
    check(axis.command.mode == Axis::State::Off && replies.back()[5] == 1,
          "未实现的开环模式必须拒绝");
    feed(link, 1, target(2, 1.1f));
    check(axis.command.mode == Axis::State::Off, "超范围电流必须拒绝");
    parameter(link, 0x41, .004f);
    check(axis.controller.cfg.vel_gain == .004f, "停机时可以调整速度比例");
    feed(link, 1, target(3, 5));
    parameter(link, 0x41, .007f);
    check(axis.controller.cfg.vel_gain == .004f && replies.back()[10] == 0,
          "运行中参数写入应被拒绝");
    feed(link, 2, {0, 0, 0});
    parameter(link, 0x60, 1234);
    check(link.sample_hz == 1000, "不整除控制时基的频率必须拒绝");
    const auto old_offset = axis.config.adc_offset_ticks;
    parameter(link, 0x63, 4000);
    check(axis.config.adc_offset_ticks == old_offset, "破坏采样窗口的偏移必须拒绝");
    parameter(link, 0x63, 200);
    check(axis.config.adc_offset_ticks == 200, "停机时允许设置合法采样偏移");
    parameter(link, 0x60, 5000);
    check(link.sample_hz == 5000, "合法采样频率可以设置");
    auto bad = frame(1, target(3, 77));
    bad.back() ^= 1;
    for (auto b : bad)
    {
        link.receive(b, 2000);
    }
    check(axis.command.mode == Axis::State::Off, "错误校验和不能执行运动");
    axis.foc.iq_ref_a = .2f;
    axis.foc.iq_a = -.1f;
    axis.estimate.pos_offset_rad = 2;
    axis.command.pos_tgt_rad = 5;
    axis.estimate.pos_est_rad = 4;
    for (unsigned i = 0; i < 6; ++i)
    {
        link.sample();
    }
    replies.clear();
    link.poll(2000);
    check(!replies.empty() && replies[0][2] == 0x24 && replies[0].size() == 81,
          "遥测帧应匹配上位机75字节诊断载荷");
    // 单独实例避免前面堆积的旧样本影响当前快照校验。
    DebugLink clean(axis, sink);
    replies.clear();
    for (unsigned i = 0; i < 30; ++i)
    {
        clean.sample();
    }
    clean.poll(0);
    float fields[8];
    std::memcpy(fields, replies[0].data() + 15, 32);
    check(fields[0] == .2f && fields[1] == -.1f && fields[5] == 3 && fields[6] == 2,
          "遥测必须保持有符号反馈与统一机械零点");
    feed(clean, 2, {2, 0, 0}, 0);
    check(axis.command.mode == Axis::State::Calibrating, "校准命令应接入实际校准模式");
    std::puts("RTT调试协议通过：目标、拒绝非法帧、心跳、ISR超时、参数、采样与帧布局。");
}
