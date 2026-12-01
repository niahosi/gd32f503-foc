#include "boot_memory_map.h"
#include "device_config.h"
#include "comm.hpp"
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
extern "C"
{
#include "boot_crc.h"
#include "boot_flash.h"
#include "boot_protocol.h"
}
extern void flash_reset();
extern int flash_fail_after;
namespace
{
void check(bool ok, const char* message)
{
    if (!ok)
    {
        std::fprintf(stderr, "失败：%s\n", message);
        std::exit(1);
    }
}
using Frame = std::array<uint8_t, 14>;
Frame frame(uint8_t command, uint8_t sub, uint32_t value, uint8_t id = 3)
{
    Frame f{0x1A, 0x7E, 14, 1, id, command, sub, 0, 0, 0, 0, 0, 14, 13};
    std::memcpy(f.data() + 7, &value, 4);
    for (unsigned i = 2; i < 11; ++i)
    {
        f[11] += f[i];
    }
    return f;
}
uint32_t responseValue(const Frame& f)
{
    uint32_t value;
    std::memcpy(&value, f.data() + 7, 4);
    return value;
}
Frame answer{};
uint32_t send(const Frame& f)
{
    check(boot_protocol_process(f.data(), answer.data()) != BOOT_PROTOCOL_NO_RESPONSE,
          "合法升级帧应答");
    uint8_t sum = 0;
    for (unsigned i = 2; i < 11; ++i)
    {
        sum += answer[i];
    }
    check(answer[3] == 0x81 && answer[4] == 3 && answer[11] == sum, "升级应答 ID 和校验正确");
    return responseValue(answer);
}
std::vector<uint8_t> image()
{
    std::vector<uint8_t> bytes(1051U);
    for (unsigned i = 0; i < bytes.size(); ++i)
    {
        bytes[i] = static_cast<uint8_t>(i * 17U + 3U);
    }
    const uint32_t stack = 0x20002000U, reset = FLASH_APP_ADDR + 0x101U;
    std::memcpy(bytes.data(), &stack, 4);
    std::memcpy(bytes.data() + 4, &reset, 4);
    return bytes;
}
void stage(const std::vector<uint8_t>& bytes)
{
    check(send(frame(0x80, 0, BOOT_ELA_CONFIG_VALUE)) == 0x100, "配置握手应保留 G474 返回值");
    check(send(frame(0x80, 1, BOOT_IMAGE_CODE)) == 0, "镜像型号应接受");
    check(send(frame(0x80, 2, bytes.size())) == 0, "镜像长度应接受");
    check(send(frame(0x80, 0, BOOT_ELA_WRITE_IMAGE_VALUE)) == 0x200, "应答后进入镜像接收");
    uint8_t index = 0;
    for (unsigned offset = 0; offset < bytes.size(); offset += 4U, ++index)
    {
        const unsigned count = bytes.size() - offset < 4U ? bytes.size() - offset : 4U;
        uint32_t value = 0;
        std::memcpy(&value, bytes.data() + offset, count);
        const auto f = frame(count | (offset + count == bytes.size() ? 0x10U : 0U), index, value);
        check(send(f) == 0, "升级数据应按序写入，包括序号 255/0 回绕");
        if (offset == 0U || offset == 1024U)
        {
            check(send(f) == 0, "重复包只应答不能重复写入");
        }
    }
    check(boot_flash_written_size() == bytes.size(), "接收长度应严格等于声明长度");
    check(send(frame(0x80, 3, boot_crc32(bytes.data(), bytes.size()))) == 0, "镜像 CRC 应通过");
}
void testUpgrade()
{
    flash_reset();
    boot_protocol_init(3);
    const auto bytes = image();
    auto bad = frame(0x80, 0, BOOT_ELA_CONFIG_VALUE);
    bad[11] ^= 1;
    check(boot_protocol_process(bad.data(), answer.data()) == BOOT_PROTOCOL_NO_RESPONSE,
          "坏校验不能触发升级动作");
    bad = frame(0x80, 0, BOOT_ELA_CONFIG_VALUE, 7);
    check(boot_protocol_process(bad.data(), answer.data()) == BOOT_PROTOCOL_NO_RESPONSE,
          "其他设备帧不能触发升级");
    check(send(frame(0x40, 4, 0, 255)) == BOOT_ELA_BOOT_VERSION, "广播版本查询使用真实 ID 应答");
    check(send(frame(0x80, 0, BOOT_ELA_CONFIG_VALUE)) == 0x100, "重新握手应清理状态");
    check(send(frame(0x80, 1, 123)) == 2, "错误镜像型号应拒绝");
    check(send(frame(0x80, 2, FLASH_IMAGE_MAX_SIZE + 1U)) == 3, "超出暂存区的镜像长度应拒绝");
    stage(bytes);
    check(boot_flash_image_valid(), "提交后的暂存镜像应有效");
    const auto f = frame(0x80, 0, BOOT_ELA_RUN_APPLICATION_VALUE);
    check(boot_protocol_process(f.data(), answer.data()) == BOOT_PROTOCOL_INSTALL_AND_RUN,
          "运行请求应进入安装分支");
    check(boot_flash_install_image() && boot_flash_application_valid(),
          "应将暂存镜像安装到新应用地址");
    check(std::memcmp(reinterpret_cast<const void*>(FLASH_APP_ADDR), bytes.data(), bytes.size()) ==
              0,
          "应用内容应与接收固件一致");
    check(boot_flash_discard_image() && !boot_flash_image_valid() &&
              *reinterpret_cast<const uint32_t*>(FLASH_IMAGE_LEN_ADDR) == 0xFFFFFFFFU,
          "成功安装后应擦除恢复元数据页");
    check(*reinterpret_cast<const uint32_t*>(FLASH_HAND_ADDR) == 0xFFFFFFFFU &&
              *reinterpret_cast<const uint32_t*>(FLASH_LOOP_ADDR) == 0xFFFFFFFFU,
          "升级不能修改参数页");
}
void testIdentitySurvivesUpgrade()
{
    flash_reset();
    check(dev_cfg_write_identity(1, 4) && device_id_read() == 7, "先保存左手电机4身份");
    boot_protocol_init(3);
    const auto bytes = image();
    stage(bytes);
    check(boot_flash_install_image() && boot_flash_discard_image(), "带身份的升级应成功");
    check(dev_cfg_read() == 1 && motor_slot_read() == 4 && device_id_read() == 7,
          "升级应用必须完整保留左右手、电机序号与 ID");
}
void testInterruptedInstall()
{
    flash_reset();
    boot_protocol_init(3);
    const auto bytes = image();
    stage(bytes);
    flash_fail_after = 4;
    check(!boot_flash_install_image(), "注入 Flash 写失败应停止安装");
    check(boot_flash_image_valid(), "安装中断后必须保留暂存恢复镜像");
    /* 前两个向量可能已写入，此时不能凭向量有效就运行半写应用。 */
    check(boot_flash_application_valid(), "测试应覆盖向量合法但正文不完整的危险断电点");
    flash_fail_after = -1;
    check(boot_flash_install_image() && boot_flash_discard_image(), "再次安装应能恢复中断流程");
    check(std::memcmp(reinterpret_cast<const void*>(FLASH_APP_ADDR), bytes.data(), bytes.size()) ==
              0,
          "恢复后应完整一致");
}
void testInvalidVectors()
{
    flash_reset();
    auto bytes = image();
    const uint32_t wrong_stack = 0x20017800U;
    std::memcpy(bytes.data(), &wrong_stack, 4);
    check(boot_flash_begin_image(bytes.size()), "可接收载荷后再校验向量");
    for (unsigned offset = 0; offset < bytes.size(); offset += 4U)
    {
        check(boot_flash_append(
                  bytes.data() + offset,
                  static_cast<uint8_t>(bytes.size() - offset < 4U ? bytes.size() - offset : 4U)),
              "非法向量测试也应完整接收镜像");
    }
    check(!boot_flash_finish_image(boot_crc32(bytes.data(), bytes.size())) &&
              !boot_flash_image_valid(),
          "即使 CRC 正确，也不能接受超过 F503 RAM 范围的 G491 栈地址");
    check(!boot_flash_install_image() &&
              *reinterpret_cast<const uint32_t*>(FLASH_APP_ADDR) == 0xFFFFFFFFU,
          "非法向量必须在擦除应用之前拒绝");
}

void testFramingAndCrc()
{
    boot_protocol_init(3);
    auto f = frame(0x80, 0, BOOT_ELA_CONFIG_VALUE);
    Frame decoded{};
    unsigned ready = 0;
    boot_protocol_push_byte(0x1A, 0U, decoded.data());
    for (auto byte : f)
    {
        ready += boot_protocol_push_byte(byte, 0U, decoded.data());
    }
    check(ready == 1 && decoded == f, "升级帧应支持前导噪声与逐字节重组");
    boot_protocol_push_byte(0x1A, 0U, decoded.data());
    boot_protocol_init(3);
    ready = 0;
    for (auto byte : f)
    {
        ready += boot_protocol_push_byte(byte, 0U, decoded.data());
    }
    check(ready == 1, "协议重新初始化必须撤销旧半帧");
    ready = 0;
    for (unsigned i = 0; i < f.size(); ++i)
    {
        ready += boot_protocol_push_byte(f[i], i < 5U ? 10U : 31U, decoded.data());
    }
    check(ready == 0, "间隔超过 20 ms 的 AAC 半帧应丢弃");
    for (unsigned i = 0; i < 9U; ++i)
    {
        ready += boot_protocol_push_byte(f[i], 32U, decoded.data());
    }
    for (auto byte : f)
    {
        ready += boot_protocol_push_byte(byte, 32U, decoded.data());
    }
    check(ready == 1 && decoded == f, "AAC 坏帧应回扫并保留已收到的下一帧前缀");

    check(boot_flash_begin_image(8), "最短载荷可开始接收");
    const uint8_t zero[4] = {};
    check(boot_flash_append(zero, 4) && !boot_flash_finish_image(0), "少于声明长度不能提交 CRC");
    check(boot_flash_append(zero, 4) && !boot_flash_append(zero, 1), "不能超出声明长度");
    check(!boot_flash_finish_image(0), "错误 CRC 不能产生有效镜像");
}

std::vector<uint8_t> fastFrame(uint8_t command, uint8_t seq, const std::vector<uint8_t>& payload = {},
                               uint8_t target_id = 3U)
{
    std::vector<uint8_t> f{0xA5, 0x5A, target_id, command, seq, static_cast<uint8_t>(payload.size()),
                           static_cast<uint8_t>(payload.size() >> 8U)};
    f.insert(f.end(), payload.begin(), payload.end());
    const uint16_t crc = boot_fast_crc16(f.data() + 2U, f.size() - 2U);
    f.push_back(static_cast<uint8_t>(crc));
    f.push_back(static_cast<uint8_t>(crc >> 8U));
    return f;
}

void appendLe32(std::vector<uint8_t>& payload, uint32_t value)
{
    for (unsigned i = 0; i < 4U; ++i)
    {
        payload.push_back(static_cast<uint8_t>(value >> (8U * i)));
    }
}

void sendFast(const std::vector<uint8_t>& request, const std::vector<uint8_t>& reply = {},
              boot_protocol_result_t expected = BOOT_PROTOCOL_RESPONSE, uint8_t reply_id = 3U)
{
    uint8_t response[BOOT_FAST_MAX_RESPONSE];
    uint16_t length = 0;
    unsigned responses = 0;
    for (auto byte : request)
    {
        const auto result = boot_fast_push_byte(byte, 0U, response, &length);
        if (result != BOOT_PROTOCOL_NO_RESPONSE)
        {
            check(result == expected, "高速协议应返回预期动作");
            ++responses;
        }
    }
    if (expected == BOOT_PROTOCOL_NO_RESPONSE)
    {
        check(responses == 0, "无效或非本机 ID 高速帧应静默丢弃");
        return;
    }
    const auto frame = fastFrame(request[3] | 0x80U, request[4], reply, reply_id);
    check(responses == 1 && length == frame.size() && std::memcmp(response, frame.data(), length) == 0,
          "高速应答的 ID、命令、序号、长度、载荷和 CRC 应一致");
}

void testFastUpgrade()
{
    flash_reset();
    boot_protocol_init(3);
    const uint8_t crc_input[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    check(boot_fast_crc16(crc_input, sizeof(crc_input)) == 0x29B1U, "高速帧 CRC 应符合 CCITT-FALSE");
    const auto ping = fastFrame(0x01, 0x42, {}, 3U);
    auto bad_ping = ping;
    bad_ping.back() ^= 1U;
    sendFast(bad_ping, {}, BOOT_PROTOCOL_NO_RESPONSE);
    sendFast(fastFrame(0x01, 0x41, {}, 7U), {}, BOOT_PROTOCOL_NO_RESPONSE);
    std::vector<uint8_t> ping_reply{0U, 3U, 2U, 0U, 1U};
    appendLe32(ping_reply, BOOT_ELA_BOOT_VERSION);
    sendFast(ping, ping_reply);
    sendFast(fastFrame(0x01, 0x42, {}, 0xFFU), ping_reply);
    check(boot_protocol_is_idle(), "高速 PING 不能开启写入");
    sendFast(fastFrame(0x04, 0x43), {2U});

    FrameDecoder debug, host;
    unsigned debug_count = 0, host_count = 0;
    for (auto byte : ping)
    {
        debug_count += debug.push(byte, 0U, true);
        host_count += host.push(byte, 0U);
    }
    check(debug_count == 1 && debug.expected == ping.size() &&
              std::memcmp(debug.frame, ping.data(), ping.size()) == 0 && host_count == 0,
          "App 仅调试口应提取高速 PING");

    const auto bytes = image();
    std::vector<uint8_t> begin;
    appendLe32(begin, bytes.size());
    appendLe32(begin, boot_crc32(bytes.data(), bytes.size()));
    sendFast(fastFrame(0x02, 0x44, begin), {0U});
    check(!boot_protocol_is_idle(), "高速 BEGIN 应保持 Boot 等待镜像数据");
    sendFast(fastFrame(0x03, 0x45, {1U, 0U, 0U, 0U, 0xAAU}), {3U, 0U, 0U, 0U, 0U});
    sendFast(fastFrame(0x04, 0x46), {4U});

    uint8_t seq = 0x47;
    for (uint32_t offset = 0U; offset < bytes.size();)
    {
        const uint32_t left = bytes.size() - offset;
        const uint32_t count = offset == 256U ? 17U : left < 256U ? left : 256U;
        std::vector<uint8_t> payload;
        appendLe32(payload, offset);
        payload.insert(payload.end(), bytes.begin() + offset, bytes.begin() + offset + count);
        std::vector<uint8_t> reply{0U};
        appendLe32(reply, offset + count);
        const auto request = fastFrame(0x03, seq++, payload);
        sendFast(request, reply);
        sendFast(request, reply);
        offset += count;
        check(boot_flash_written_size() == offset, "高速重传应返回同一偏移且不重复追加");
        if (offset == 273U)
        {
            check(*reinterpret_cast<const uint8_t*>(FLASH_IMAGE_ADDR + 256U) == 0xFFU,
                  "不足 256 字节的余量应留在缓存中");
        }
    }

    const auto finish = fastFrame(0x04, seq);
    sendFast(finish, {0U}, BOOT_PROTOCOL_RESET);
    check(boot_flash_application_valid() && !boot_flash_image_valid() &&
              std::memcmp(reinterpret_cast<const void*>(FLASH_APP_ADDR), bytes.data(), bytes.size()) == 0,
          "高速 FINISH 应校验、安装完整镜像并清除暂存元数据");
    sendFast(finish, {0U}, BOOT_PROTOCOL_RESET);
}
} // namespace
int main()
{
    testUpgrade();
    testIdentitySurvivesUpgrade();
    testInterruptedInstall();
    testFramingAndCrc();
    testInvalidVectors();
    testFastUpgrade();
    std::puts("升级链路测试通过：G474 与高速帧、重传、序号回绕、CRC、安装、参数隔离与断电重装。");
}
