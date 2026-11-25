#include "device_config.h"

#include "flash_storage.h"
#include <limits.h>

#include <string.h>

namespace
{
constexpr uint32_t loop_magic = 0x4F334C50U;

/* 前一双字保存三个定点增益和校验，后一双字最后写入有效标记。 */
struct LoopRecord
{
    uint16_t pos_p;
    uint16_t vel_p;
    uint16_t vel_i;
    uint16_t check;    /// < 检查三个增益是否发生了数据变化
    uint32_t magic;    /// < 判断程序是否是本程序定义的参数记录
    uint32_t reserved; /// < 预留参数位置
};

bool encodeGain(float gain, float scale, uint16_t& value)
{
    const float scaled = __builtin_roundf(gain * scale);
    if (!__builtin_isfinite(gain) || gain < 0.0f || !__builtin_isfinite(scaled) ||
        scaled > INT16_MAX)
    {
        return false;
    }
    value = static_cast<uint16_t>(scaled);
    return true;
}

/* 内部约定：页首地址已分配，数据长度为 8 的倍数且不超过一页。
 * 两个保存入口均由主循环在停机后调用，擦写时允许中断运行。
 */
bool writePage(uint32_t address, const void *data, uint32_t size)
{
    return flash_storage_erase(address,FLASH_PAGE_BYTES) &&
           flash_storage_program(address,data,size);
}
} // namespace

/* 左右手保存；读取和 ID 映射位于 C/C++ 共用头文件中。 */
extern "C" bool dev_cfg_write(uint8_t hand)
{
    /* 修改左右手时保留本机电机序号，下一次复位后统一切换 App 与 Boot 地址。 */
    return dev_cfg_write_identity(hand, motor_slot_read());
}

/* 外环参数：检查完整记录后才覆盖 RAM 中的三个增益。 */
bool loop_cfg::read(Controller::Config& cfg)
{
    LoopRecord record;

    memcpy(&record, reinterpret_cast<const void *>(FLASH_LOOP_ADDR), sizeof(record));

    // 保存和读取时，结果用异或check校验
    const uint16_t check = record.pos_p ^ record.vel_p ^ record.vel_i ^ 0xA55AU;
    if (record.magic != loop_magic  //
        || record.check != check    //
        || record.pos_p > INT16_MAX //
        || record.vel_p > INT16_MAX //
        || record.vel_i > INT16_MAX //
    )
    {
        return false;
    }
    cfg.pos_gain = static_cast<float>(record.pos_p) / 100.0f;
    cfg.vel_gain = static_cast<float>(record.vel_p) / 1000000.0f;
    cfg.vel_i_gain = static_cast<float>(record.vel_i) / 10000.0f;
    return true;
}

bool loop_cfg::write(const Controller::Config& cfg, uint8_t first, uint8_t count)
{
    /* 先恢复旧记录，只覆盖本次修改的字段；擦页后仍写回一条完整记录。 */
    Controller::Config saved = cfg;
    (void)read(saved);
    if (first == 0U)
    {
        saved.pos_gain = cfg.pos_gain;
    }
    if (first <= 1U && first + count > 1U)
    {
        saved.vel_gain = cfg.vel_gain;
    }
    if (first + count > 2U)
    {
        saved.vel_i_gain = cfg.vel_i_gain;
    }

    LoopRecord record{};
    if (!encodeGain(saved.pos_gain, 100.0f, record.pos_p) ||
        !encodeGain(saved.vel_gain, 1000000.0f, record.vel_p) ||
        !encodeGain(saved.vel_i_gain, 10000.0f, record.vel_i))
    {
        return false;
    }
    record.check = record.pos_p ^ record.vel_p ^ record.vel_i ^ 0xA55AU;
    record.magic = loop_magic;
    if (memcmp(reinterpret_cast<const void *>(FLASH_LOOP_ADDR), &record, sizeof(record)) == 0)
    {
        return true;
    }
    return writePage(FLASH_LOOP_ADDR, &record, sizeof(record));
}
