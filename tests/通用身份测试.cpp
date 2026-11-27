#include "device_config.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
extern void flash_reset();
extern int flash_fail_after;
static void check(bool ok, const char* message)
{
    if (!ok)
    {
        std::fprintf(stderr, "失败：%s\n", message);
        std::exit(1);
    }
}
int main()
{
    static_assert(MOTOR_SLOT == 0, "通用构建必须无预分配序号");
    flash_reset();
    flash_fail_after = 0;
    check(dev_cfg_initialize() && device_id_read() == 99 && motor_slot_read() == 0,
          "空白身份不写 Flash，保持 ID99");
    flash_fail_after = -1;
    for (unsigned hand = 0; hand < 2; ++hand)
    {
        for (unsigned slot = 1; slot <= 5; ++slot)
        {
            check(dev_cfg_write_identity(hand, slot), "量产身份写入应成功");
            const unsigned expected = hand ? 23 - 4 * slot : 4 * slot - 1;
            check(device_id_read() == expected, "左右手映射应正确");
            flash_fail_after = 0;
            check(dev_cfg_initialize() && device_id_read() == expected, "重启保留身份且不重复写入");
            flash_fail_after = -1;
        }
    }
    auto* record = reinterpret_cast<DevConfig*>(FLASH_HAND_ADDR);
    record->slot_check ^= 1;
    check(dev_cfg_initialize() && device_id_read() == 99 && motor_slot_read() == 0,
          "损坏身份应回到未分配 ID99，不能擅自认作电机1");
    check(!dev_cfg_write_identity(0, 0), "不允许保存非法序号");
    std::puts("通用 ID99 与十种 Flash 身份测试通过");
}
