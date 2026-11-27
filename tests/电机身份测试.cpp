#include "device_config.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
extern void flash_reset();
extern int flash_fail_after;
void check(bool valid, const char* message)
{
    if (!valid)
    {
        std::fprintf(stderr, "失败：%s\n", message);
        std::exit(1);
    }
}
int main()
{
    static_assert(sizeof(DevConfig) == 8, "身份记录应为一个双字");
    flash_reset();
    check(motor_slot_read() == MOTOR_SLOT && dev_cfg_read() == DEVICE_ID_REVERSED,
          "空白页应使用构建默认值");
    check(dev_cfg_initialize(), "首次启动应保存默认身份");
    const auto* record = reinterpret_cast<const DevConfig*>(FLASH_HAND_ADDR);
    check(record->slot == MOTOR_SLOT && record->hand == DEVICE_ID_REVERSED,
          "默认身份应真实写入参数页");
    flash_fail_after = 0;
    check(dev_cfg_initialize(), "已有有效身份不应重复擦写");
    flash_fail_after = -1;
    for (unsigned hand = 0; hand < 2; ++hand)
    {
        for (unsigned slot = 1; slot <= 5; ++slot)
        {
            check(dev_cfg_write_identity(hand, slot), "十种身份都应保存成功");
            const unsigned expected = hand ? 23 - 4 * slot : 4 * slot - 1;
            check(device_id_read() == expected && motor_slot_read() == slot &&
                      dev_cfg_read() == hand,
                  "应用和 Boot 的共用读取必须得到正确 ID");
            check(dev_cfg_initialize() && device_id_read() == expected,
                  "重新启动不能用构建默认值覆盖已有身份");
        }
    }
    check(!dev_cfg_write_identity(2, 1) && !dev_cfg_write_identity(0, 0) &&
              !dev_cfg_write_identity(0, 6),
          "非法输入不能写身份页");
    check(device_id_read() == 3, "拒绝写入后原身份应保留");
    flash_reset();
    const DevConfig legacy{DEV_CFG_MAGIC, 1, 0xFE, 0, 0};
    std::memcpy(reinterpret_cast<void*>(FLASH_HAND_ADDR), &legacy, sizeof(legacy));
    check(dev_cfg_read() == 1 && motor_slot_read() == MOTOR_SLOT,
          "旧左右手格式应保留手别并回退到默认电机序号");
    check(dev_cfg_initialize() && record->hand == 1 && record->slot == MOTOR_SLOT,
          "首次启动应将旧格式迁移为完整身份");
    flash_reset();
    flash_fail_after = 2;
    check(!dev_cfg_initialize(), "中途编程失败必须向上层报告");
    check(record->slot == 0xFF, "半写记录不能误认为有效身份");
    flash_fail_after = -1;
    check(dev_cfg_initialize(), "下一次重试应恢复有效记录");
    std::puts("电机身份测试通过：默认值、十种映射、复位保留、旧格式迁移和写入失败。");
}
