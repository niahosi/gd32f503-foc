#ifndef DEV_CFG_H
#define DEV_CFG_H

/**
 * @file device_config.h
 * @brief 统一管理左右手、电机序号和外环参数；Boot 共用身份读取及 ID 映射。
 */

#include "app_config.h"
#include "boot_memory_map.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DEV_CFG_MAGIC 0x4F334943UL

typedef struct
{
    uint32_t magic;    ///< 有效记录标记。
    uint8_t hand;      ///< 左右手：0 为右手，1 为左手。
    uint8_t check;     ///< hand 的逐位反码，用于校验。
    uint8_t slot;       ///< 电机序号，1～5；无有效序号时通用固件使用 ID99。
    uint8_t slot_check; ///< slot 的逐位反码。
} DevConfig;

/** @brief 优先读取 Flash 修正值（0 右、1 左）；无有效记录时使用固件默认值。 */
uint8_t dev_cfg_read(void);
uint8_t device_id_read(void);
uint8_t motor_slot_read(void);
/** @brief 通用程序无身份时保留ID99；专用构建可补齐身份；有效记录不擦写。 */
bool dev_cfg_initialize(void);
/** @brief 保存完整身份，0 右手、1 左手，电机序号 1～5；应用调用前需停机。 */
bool dev_cfg_write_identity(uint8_t hand, uint8_t slot);

/** @brief 将三位引脚编码映射为通信 ID，不访问或修改 Flash。 */
static inline uint8_t dev_cfg_id(uint8_t pins, uint8_t hand)
{
    static const uint8_t right_ids[8] = {0U, 15U, 7U, 0U, 3U, 19U, 11U, 0U};
    static const uint8_t left_ids[8] = {0U, 7U, 15U, 0U, 19U, 3U, 11U, 0U};

    /* pins = PB6×4 + PA12×2 + PA11，App 与 Boot 均保证范围为 0～7。 */
    return hand != 0U ? left_ids[pins] : right_ids[pins];
}

/**
 * @brief 擦除参数页并在页首保存一份左右手配置（0 右、1 左），相同值不重复写入。
 * @note 仅 App 提供实现；成功写入后在下一次复位时切换通信 ID。
 */
bool dev_cfg_write(uint8_t hand);

#ifdef __cplusplus
}

#include "controller.hpp"

/** @brief 外环增益的掉电保存，不保存控制周期和抗饱和增益。 */
namespace loop_cfg
{
/** @brief 读取有效 Flash 配置；无效时返回 false，保持 cfg 原值。 */
bool read(Controller::Config& cfg);
/**
 * @brief 保存指定增益，未选中的增益保留 Flash 旧值；无有效记录时使用 cfg 中的值。
 * @pre 主循环已停机；first 按位置 P、速度 P、速度 I 编号 0～2，count 为 1～(3-first)。
 * @note 默认保存全部三个增益；相同记录不重复擦写。
 */
bool write(const Controller::Config& cfg, uint8_t first = 0U, uint8_t count = 3U);
} // namespace loop_cfg
#endif

#endif
