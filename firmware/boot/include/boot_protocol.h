#ifndef BOOT_PROTOCOL_H
#define BOOT_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#include "boot_protocol_defs.h"

#define BOOT_FAST_HEADER0 0xA5U
#define BOOT_FAST_HEADER1 0x5AU
#define BOOT_FAST_PING 0x01U
#define BOOT_FAST_BEGIN 0x02U
#define BOOT_FAST_DATA 0x03U
#define BOOT_FAST_FINISH 0x04U
#define BOOT_FAST_RESPONSE 0x80U
#define BOOT_FAST_MAX_CHUNK 256U
#define BOOT_FAST_MAX_PAYLOAD (4U + BOOT_FAST_MAX_CHUNK)
#define BOOT_FAST_FRAME_OVERHEAD 9U
#define BOOT_FAST_MAX_RESPONSE (BOOT_FAST_FRAME_OVERHEAD + 9U)

/** @brief 计算高速帧从 ID 到载荷末尾的 CRC16-CCITT。 */
static inline uint16_t boot_fast_crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    while (length-- != 0U)
    {
        crc ^= (uint16_t)*data++ << 8U;
        for (unsigned bit = 0U; bit < 8U; ++bit)
        {
            crc = (uint16_t)((crc << 1U) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
        }
    }
    return crc;
}

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BOOT_PROTOCOL_NO_RESPONSE = 0,
    BOOT_PROTOCOL_RESPONSE,
    BOOT_PROTOCOL_INSTALL_AND_RUN,
    BOOT_PROTOCOL_RESET
} boot_protocol_result_t;

void boot_protocol_init(uint8_t device_id);
/** @brief 接收 AAC 字节，字节间隔超过 20 ms 时丢弃旧半帧。 */
bool boot_protocol_push_byte(uint8_t byte, uint32_t now_ms, uint8_t frame[BOOT_AAC_FRAME_SIZE]);
boot_protocol_result_t boot_protocol_process(const uint8_t request[BOOT_AAC_FRAME_SIZE],
                                             uint8_t response[BOOT_AAC_FRAME_SIZE]);
void boot_protocol_set_response_value(uint8_t response[BOOT_AAC_FRAME_SIZE], uint32_t value);
/** @brief 两路协议均处于启动后的空闲状态时返回 true。 */
bool boot_protocol_is_idle(void);

/** @brief 收齐并处理高速请求，返回复位指令时须先发完应答。 */
boot_protocol_result_t boot_fast_push_byte(uint8_t byte, uint32_t now_ms, uint8_t response[BOOT_FAST_MAX_RESPONSE],
                                           uint16_t *response_length);

#ifdef __cplusplus
}
#endif

#endif
