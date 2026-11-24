#include "device_config.h"
#include "flash_storage.h"

static const DevConfig* identity_record(void)
{
    return (const DevConfig*)FLASH_HAND_ADDR;
}
static bool hand_valid(const DevConfig* record)
{
    return record->magic == DEV_CFG_MAGIC && record->hand <= 1U &&
           record->check == (uint8_t)(record->hand ^ 0xFFU);
}
static bool slot_valid(const DevConfig* record)
{
    return hand_valid(record) && record->slot >= 1U && record->slot <= 5U &&
           record->slot_check == (uint8_t)(record->slot ^ 0xFFU);
}
uint8_t dev_cfg_read(void)
{
    const DevConfig* record = identity_record();
    return hand_valid(record) ? record->hand : DEVICE_ID_REVERSED;
}
uint8_t motor_slot_read(void)
{
    const DevConfig* record = identity_record();
    return slot_valid(record) ? record->slot : MOTOR_SLOT;
}
uint8_t device_id_read(void)
{
    static const uint8_t right[5] = {3U, 7U, 11U, 15U, 19U};
    static const uint8_t left[5] = {19U, 15U, 11U, 7U, 3U};
    const uint8_t slot = motor_slot_read();
    if (slot < 1U || slot > 5U)
        return DEVICE_ID_UNASSIGNED;
    return dev_cfg_read() != 0U ? left[slot - 1U] : right[slot - 1U];
}
bool dev_cfg_write_identity(uint8_t hand, uint8_t slot)
{
    if (hand > 1U || slot < 1U || slot > 5U)
        return false;
    if (slot_valid(identity_record()) && dev_cfg_read() == hand && motor_slot_read() == slot)
        return true;
    const DevConfig record = {DEV_CFG_MAGIC, hand, (uint8_t)(hand ^ 0xFFU), slot,
                              (uint8_t)(slot ^ 0xFFU)};
    return flash_storage_erase(FLASH_HAND_ADDR, FLASH_HAND_SIZE) &&
           flash_storage_program(FLASH_HAND_ADDR, &record, sizeof(record));
}
bool dev_cfg_initialize(void)
{
    /* 通用程序在身份未分配时保持 ID99，不自动写成电机1。
     * 已有身份优先，旧的专用构建仍可按默认序号补齐记录。 */
    const uint8_t slot = motor_slot_read();
    return slot == 0U || dev_cfg_write_identity(dev_cfg_read(), slot);
}
