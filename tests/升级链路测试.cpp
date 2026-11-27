#include "boot_memory_map.h"
#include "device_config.h"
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
              *reinterpret_cast<const uint32_t*>(FLASH_IMAGE_LEN_ADDR) == 0U,
          "成功安装后应撤销恢复元数据");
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
    boot_protocol_push_byte(0x1A, decoded.data());
    for (auto byte : f)
    {
        ready += boot_protocol_push_byte(byte, decoded.data());
    }
    check(ready == 1 && decoded == f, "升级帧应支持前导噪声与逐字节重组");
    boot_protocol_push_byte(0x1A, decoded.data());
    boot_protocol_init(3);
    ready = 0;
    for (auto byte : f)
    {
        ready += boot_protocol_push_byte(byte, decoded.data());
    }
    check(ready == 1, "协议重新初始化必须撤销旧半帧");
    check(boot_flash_begin_image(8), "最短载荷可开始接收");
    const uint8_t zero[4] = {};
    check(boot_flash_append(zero, 4) && !boot_flash_finish_image(0), "少于声明长度不能提交 CRC");
    check(boot_flash_append(zero, 4) && !boot_flash_append(zero, 1), "不能超出声明长度");
    check(!boot_flash_finish_image(0), "错误 CRC 不能产生有效镜像");
}
} // namespace
int main()
{
    testUpgrade();
    testIdentitySurvivesUpgrade();
    testInterruptedInstall();
    testFramingAndCrc();
    testInvalidVectors();
    std::puts("升级链路测试通过：G474 帧、重传、序号回绕、CRC、安装、参数隔离与断电重装。");
}
