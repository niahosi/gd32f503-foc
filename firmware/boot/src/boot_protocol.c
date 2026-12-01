#include "boot_protocol.h"

#include "boot_flash.h"
#include "boot_memory_map.h"

#include <string.h>

typedef enum {
    BOOT_UPDATE_STATE_IDLE,
    BOOT_UPDATE_STATE_CONFIG,
    BOOT_UPDATE_STATE_WRITE,
    BOOT_UPDATE_STATE_READY
} boot_update_state_t;

typedef enum {
    BOOT_RESPONSE_INVALID_INDEX = 1U,
    BOOT_RESPONSE_INVALID_IMAGE_CODE = 2U,
    BOOT_RESPONSE_INVALID_IMAGE_SIZE = 3U,
    BOOT_RESPONSE_BEGIN_IMAGE_FAILED = 4U,
    BOOT_RESPONSE_IMAGE_CRC_FAILED = 5U,
    BOOT_RESPONSE_RUN_APPLICATION_FAILED = 6U,
    BOOT_RESPONSE_INVALID_OBJECT = 7U
} boot_response_code_t;

typedef struct {
    uint8_t device_id;
    boot_update_state_t state;
    uint8_t expected_index;
    uint8_t last_packet_index;
    bool has_last_packet;
    uint32_t image_code;
    uint32_t image_size;
} boot_protocol_context_t;

static boot_protocol_context_t context;
static uint8_t rx_buffer[BOOT_AAC_FRAME_SIZE];
static uint8_t rx_length;
static uint32_t rx_ms;

static struct {
    uint32_t expected_crc;
    uint32_t expected_offset;
    uint32_t last_offset;
    bool active;
    bool finalized;
    bool complete;
} fast;
static uint8_t fast_rx[BOOT_FAST_FRAME_OVERHEAD + BOOT_FAST_MAX_PAYLOAD];
static uint16_t fast_rx_length;
static uint32_t fast_rx_ms;

static uint8_t checksum(const uint8_t frame[BOOT_AAC_FRAME_SIZE]) {
    uint8_t sum = 0U;
    for (uint8_t i = BOOT_AAC_CHECKSUM_START;
         i < BOOT_AAC_CHECKSUM_START + BOOT_AAC_CHECKSUM_LENGTH; ++i) {
        sum = (uint8_t)(sum + frame[i]);
    }
    return sum;
}

static bool valid_request(const uint8_t frame[BOOT_AAC_FRAME_SIZE]) {
    return frame[0] == BOOT_AAC_HEADER0 && frame[1] == BOOT_AAC_HEADER1 &&
           frame[2] == BOOT_AAC_LENGTH && frame[3] == BOOT_AAC_REQUEST &&
           frame[BOOT_AAC_CHECKSUM_OFFSET] == checksum(frame) &&
           frame[12] == BOOT_AAC_TAIL0 && frame[13] == BOOT_AAC_TAIL1;
}

static void make_response(const uint8_t request[BOOT_AAC_FRAME_SIZE],
                          uint8_t response[BOOT_AAC_FRAME_SIZE], uint32_t data) {
    memcpy(response, request, BOOT_AAC_FRAME_SIZE);
    response[3] = BOOT_AAC_RESPONSE;
    /* 广播请求也必须由真实设备 ID 应答，与 Keil Boot 一致。 */
    response[BOOT_AAC_DEVICE_ID_OFFSET] = context.device_id;
    boot_protocol_set_response_value(response, data);
}

void boot_protocol_set_response_value(uint8_t response[BOOT_AAC_FRAME_SIZE], uint32_t value) {
    memcpy(&response[BOOT_AAC_DATA_OFFSET], &value, sizeof(value));
    response[BOOT_AAC_CHECKSUM_OFFSET] = checksum(response);
}

void boot_protocol_init(uint8_t device_id) {
    memset(&context, 0, sizeof(context));
    memset(&fast, 0, sizeof(fast));
    context.device_id = device_id;
    rx_length = 0U;
    fast_rx_length = 0U;
}

bool boot_protocol_is_idle(void) {
    return context.state == BOOT_UPDATE_STATE_IDLE && !fast.active;
}

bool boot_protocol_push_byte(uint8_t byte, uint32_t now_ms, uint8_t frame[BOOT_AAC_FRAME_SIZE]) {
    uint8_t *buffer = rx_buffer;
    if (now_ms - rx_ms > 20U) {
        rx_length = 0U;
    }
    rx_ms = now_ms;
    if (rx_length == 0U) {
        if (byte != BOOT_AAC_HEADER0)
        {
            return false;
        }
        buffer[0] = byte;
        rx_length = 1U;
        return false;
    }
    if ((rx_length == 1U && byte != BOOT_AAC_HEADER1) ||
        (rx_length == 2U && byte != BOOT_AAC_LENGTH) ||
        (rx_length == 3U && byte != BOOT_AAC_REQUEST)) {
        rx_length = byte == BOOT_AAC_HEADER0 ? 1U : 0U;
        if (rx_length != 0U)
        {
            buffer[0] = byte;
        }
        return false;
    }
    buffer[rx_length++] = byte;
    if (rx_length < BOOT_AAC_FRAME_SIZE)
    {
        return false;
    }
    if (!valid_request(buffer)) {
        /** @note 坏帧可能吞入下一个帧头，保留最早符合格式的后缀。 */
        rx_length = 0U;
        for (uint8_t i = 1U; i < BOOT_AAC_FRAME_SIZE; ++i) {
            const uint8_t remaining = BOOT_AAC_FRAME_SIZE - i;
            if (buffer[i] == BOOT_AAC_HEADER0 &&
                (remaining < 2U || buffer[i + 1U] == BOOT_AAC_HEADER1) &&
                (remaining < 3U || buffer[i + 2U] == BOOT_AAC_LENGTH) &&
                (remaining < 4U || buffer[i + 3U] == BOOT_AAC_REQUEST)) {
                memmove(buffer, buffer + i, remaining);
                rx_length = remaining;
                break;
            }
        }
        return false;
    }
    memcpy(frame, buffer, BOOT_AAC_FRAME_SIZE);
    rx_length = 0U;
    return true;
}

static boot_protocol_result_t process_object_write(const uint8_t request[BOOT_AAC_FRAME_SIZE],
                                                   uint8_t response[BOOT_AAC_FRAME_SIZE]) {
    const uint8_t index = request[BOOT_AAC_COMMAND_OFFSET] & 0x3FU;
    const uint8_t sub_index = request[BOOT_AAC_SUB_INDEX_OFFSET];
    uint32_t data;
    memcpy(&data, &request[BOOT_AAC_DATA_OFFSET], sizeof(data));
    uint32_t result = data;
    boot_protocol_result_t action = BOOT_PROTOCOL_RESPONSE;

    if (index != 0U) {
        result = BOOT_RESPONSE_INVALID_INDEX;
    } else if (sub_index == BOOT_ELA_SUB_INDEX_CONFIG && data == BOOT_ELA_CONFIG_VALUE) {
        context.state = BOOT_UPDATE_STATE_CONFIG;
        context.expected_index = 0U;
        context.has_last_packet = false;
        context.image_code = 0U;
        context.image_size = 0U;
        /* Keil Boot 对配置命令返回固定状态字。 */
        result = 0x00000100UL;
    } else if (sub_index == BOOT_ELA_SUB_INDEX_IMAGE_CODE &&
               context.state == BOOT_UPDATE_STATE_CONFIG) {
        context.image_code = data;
        if (data != BOOT_IMAGE_CODE)
        {
            result = BOOT_RESPONSE_INVALID_IMAGE_CODE;
        }
        else
        {
            result = 0U;
        }
    } else if (sub_index == BOOT_ELA_SUB_INDEX_IMAGE_SIZE &&
               context.state == BOOT_UPDATE_STATE_CONFIG) {
        context.image_size = data;
        if (data < 8U || data > FLASH_IMAGE_MAX_SIZE)
        {
            result = BOOT_RESPONSE_INVALID_IMAGE_SIZE;
        }
        else
        {
            result = 0U;
        }
    } else if (sub_index == BOOT_ELA_SUB_INDEX_CONFIG && data == BOOT_ELA_WRITE_IMAGE_VALUE) {
        if (fast.active || context.state != BOOT_UPDATE_STATE_CONFIG || context.image_code != BOOT_IMAGE_CODE ||
            !boot_flash_begin_image(context.image_size)) {
            result = BOOT_RESPONSE_BEGIN_IMAGE_FAILED;
        } else {
            context.state = BOOT_UPDATE_STATE_WRITE;
            context.expected_index = 0U;
            context.has_last_packet = false;
            result = 0x00000200UL;
        }
    } else if (sub_index == BOOT_ELA_SUB_INDEX_IMAGE_CRC &&
               context.state == BOOT_UPDATE_STATE_WRITE) {
        if (!boot_flash_finish_image(data)) {
            result = BOOT_RESPONSE_IMAGE_CRC_FAILED;
        } else {
            context.state = BOOT_UPDATE_STATE_READY;
            result = 0U;
        }
    } else if (sub_index == BOOT_ELA_SUB_INDEX_CONFIG && data == BOOT_ELA_RUN_APPLICATION_VALUE) {
        if (context.state != BOOT_UPDATE_STATE_READY || !boot_flash_image_valid()) {
            result = BOOT_RESPONSE_RUN_APPLICATION_FAILED;
        }
        else {
            result = 0x00000300UL;
            action = BOOT_PROTOCOL_INSTALL_AND_RUN;
        }
    } else {
        result = BOOT_RESPONSE_INVALID_OBJECT;
    }
    make_response(request, response, result);
    return action;
}

static boot_protocol_result_t process_object_read(const uint8_t request[BOOT_AAC_FRAME_SIZE],
                                                  uint8_t response[BOOT_AAC_FRAME_SIZE])
{
    const uint8_t index = request[BOOT_AAC_COMMAND_OFFSET] & 0x3FU;
    const uint8_t sub_index = request[BOOT_AAC_SUB_INDEX_OFFSET];
    const uint32_t value = (index == 0U && sub_index == 4U) ?
                               BOOT_ELA_BOOT_VERSION :
                               0U;
    make_response(request, response, value);
    return BOOT_PROTOCOL_RESPONSE;
}

static boot_protocol_result_t process_image_data(const uint8_t request[BOOT_AAC_FRAME_SIZE],
                                                 uint8_t response[BOOT_AAC_FRAME_SIZE]) {
    const uint8_t status = request[BOOT_AAC_COMMAND_OFFSET];
    const uint8_t length = status & 0x0FU;
    const uint8_t packet_index = request[BOOT_AAC_SUB_INDEX_OFFSET];
    const bool last = (status & 0x10U) != 0U;
    uint32_t result = 0U;

    if (context.state != BOOT_UPDATE_STATE_WRITE || length == 0U || length > 4U) {
        result = 1U;
    } else if (context.has_last_packet && packet_index == context.last_packet_index) {
        /* ACK 丢失后的重复数据包：只应答，不重复写入。 */
    } else if (packet_index != context.expected_index ||
               !boot_flash_append(&request[BOOT_AAC_DATA_OFFSET], length)) {
        result = 2U;
    } else {
        context.last_packet_index = packet_index;
        context.has_last_packet = true;
        ++context.expected_index;
        if (last && boot_flash_written_size() != context.image_size)
        {
            result = 3U;
        }
    }
    make_response(request, response, result);
    return BOOT_PROTOCOL_RESPONSE;
}

boot_protocol_result_t boot_protocol_process(const uint8_t request[BOOT_AAC_FRAME_SIZE],
                                             uint8_t response[BOOT_AAC_FRAME_SIZE]) {
    if (!valid_request(request)) {
        return BOOT_PROTOCOL_NO_RESPONSE;
    }
    if (request[BOOT_AAC_DEVICE_ID_OFFSET] != context.device_id &&
        request[BOOT_AAC_DEVICE_ID_OFFSET] != 0xFFU) {
        return BOOT_PROTOCOL_NO_RESPONSE;
    }
    const uint8_t command = request[BOOT_AAC_COMMAND_OFFSET] >> 6U;
    if (command == BOOT_ELA_COMMAND_OBJECT_READ)
    {
        return process_object_read(request, response);
    }
    if (command == BOOT_ELA_COMMAND_OBJECT_WRITE)
    {
        return process_object_write(request, response);
    }
    if (command == BOOT_ELA_COMMAND_IMAGE_DATA)
    {
        return process_image_data(request, response);
    }
    return BOOT_PROTOCOL_NO_RESPONSE;
}

typedef enum {
    FAST_OK = 0U,
    FAST_BAD_LENGTH = 1U,
    FAST_BAD_STATE = 2U,
    FAST_BAD_OFFSET = 3U,
    FAST_FLASH_FAILED = 4U,
    FAST_BAD_COMMAND = 5U
} fast_status_t;

static uint32_t read_le32(const uint8_t *data) {
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) | ((uint32_t)data[3] << 24U);
}

static void write_le32(uint8_t *data, uint32_t value) {
    for (unsigned i = 0U; i < 4U; ++i) {
        data[i] = (uint8_t)(value >> (8U * i));
    }
}

/** @brief 处理通过 CRC 校验的高速请求并填写应答载荷。 */
static fast_status_t process_fast(uint8_t command, const uint8_t *data, uint16_t length,
                                  uint8_t *reply, uint8_t *reply_length) {
    switch (command) {
    case BOOT_FAST_PING:
        if (length != 0U) {
            return FAST_BAD_LENGTH;
        }
        reply[1] = context.device_id;
        reply[2] = 2U;
        reply[3] = (uint8_t)BOOT_FAST_MAX_CHUNK;
        reply[4] = BOOT_FAST_MAX_CHUNK >> 8U;
        write_le32(reply + 5U, BOOT_ELA_BOOT_VERSION);
        *reply_length = 9U;
        return FAST_OK;
    case BOOT_FAST_BEGIN:
        if (length != 8U) {
            return FAST_BAD_LENGTH;
        }
        if (fast.finalized || context.state == BOOT_UPDATE_STATE_WRITE || context.state == BOOT_UPDATE_STATE_READY) {
            return FAST_BAD_STATE;
        }
        if (!boot_flash_begin_image(read_le32(data))) {
            return FAST_FLASH_FAILED;
        }
        fast.expected_crc = read_le32(data + 4U);
        fast.expected_offset = 0U;
        fast.active = true;
        return FAST_OK;
    case BOOT_FAST_DATA: {
        fast_status_t status = FAST_OK;
        const uint32_t offset = length >= 4U ? read_le32(data) : 0U;
        if (length < 5U) {
            status = FAST_BAD_LENGTH;
        } else if (!fast.active || fast.complete) {
            status = FAST_BAD_STATE;
        } else if (fast.expected_offset != 0U && offset == fast.last_offset) {
            /** @note 只确认已接收的最后一包，保留下一偏移。 */
        } else if (fast.finalized) {
            status = FAST_BAD_STATE;
        } else if (offset != fast.expected_offset) {
            status = FAST_BAD_OFFSET;
        } else if (!boot_flash_append(data + 4U, length - 4U)) {
            status = FAST_FLASH_FAILED;
        } else {
            fast.last_offset = offset;
            fast.expected_offset += length - 4U;
        }
        write_le32(reply + 1U, fast.expected_offset);
        *reply_length = 5U;
        return status;
    }
    case BOOT_FAST_FINISH:
        if (length != 0U) {
            return FAST_BAD_LENGTH;
        }
        if (!fast.active) {
            return FAST_BAD_STATE;
        }
        if (fast.complete) {
            return FAST_OK;
        }
        if (!fast.finalized) {
            if (!boot_flash_finish_image(fast.expected_crc)) {
                return FAST_FLASH_FAILED;
            }
            fast.finalized = true;
        }
        fast.complete = boot_flash_install_image() && boot_flash_discard_image();
        return fast.complete ? FAST_OK : FAST_FLASH_FAILED;
    default:
        return FAST_BAD_COMMAND;
    }
}

boot_protocol_result_t boot_fast_push_byte(uint8_t byte, uint32_t now_ms, uint8_t response[BOOT_FAST_MAX_RESPONSE],
                                           uint16_t *response_length) {
    if (now_ms - fast_rx_ms > 20U) {
        fast_rx_length = 0U;
    }
    fast_rx_ms = now_ms;
    if (fast_rx_length == 0U || (fast_rx_length == 1U && byte != BOOT_FAST_HEADER1)) {
        fast_rx[0] = byte;
        fast_rx_length = byte == BOOT_FAST_HEADER0 ? 1U : 0U;
        return BOOT_PROTOCOL_NO_RESPONSE;
    }
    fast_rx[fast_rx_length++] = byte;
    if (fast_rx_length < 7U) {
        return BOOT_PROTOCOL_NO_RESPONSE;
    }
    const uint16_t length = fast_rx[5] | ((uint16_t)fast_rx[6] << 8U);
    if (length > BOOT_FAST_MAX_PAYLOAD) {
        fast_rx_length = byte == BOOT_FAST_HEADER0 ? 1U : 0U;
        fast_rx[0] = byte;
        return BOOT_PROTOCOL_NO_RESPONSE;
    }
    if (fast_rx_length < BOOT_FAST_FRAME_OVERHEAD + length) {
        return BOOT_PROTOCOL_NO_RESPONSE;
    }
    fast_rx_length = 0U;
    const uint16_t crc = fast_rx[7U + length] | ((uint16_t)fast_rx[8U + length] << 8U);
    const uint8_t target_id = fast_rx[2];
    const uint8_t command = fast_rx[3];
    if (crc != boot_fast_crc16(fast_rx + 2U, 5U + length) || (command & BOOT_FAST_RESPONSE)) {
        return BOOT_PROTOCOL_NO_RESPONSE;
    }
    /* 共享总线按 ID 过滤：仅响应本机 ID 或 0xFF 单机广播，非本机保持开漏静默。 */
    if (target_id != context.device_id && target_id != 0xFFU) {
        return BOOT_PROTOCOL_NO_RESPONSE;
    }

    uint8_t reply_length = 1U;
    const fast_status_t status = process_fast(command, fast_rx + 7U, length, response + 7U, &reply_length);
    response[0] = BOOT_FAST_HEADER0;
    response[1] = BOOT_FAST_HEADER1;
    response[2] = context.device_id;
    response[3] = command | BOOT_FAST_RESPONSE;
    response[4] = fast_rx[4];
    response[5] = reply_length;
    response[6] = 0U;
    response[7] = status;
    const uint16_t reply_crc = boot_fast_crc16(response + 2U, 5U + reply_length);
    response[7U + reply_length] = (uint8_t)reply_crc;
    response[8U + reply_length] = (uint8_t)(reply_crc >> 8U);
    *response_length = BOOT_FAST_FRAME_OVERHEAD + reply_length;
    return command == BOOT_FAST_FINISH && status == FAST_OK ? BOOT_PROTOCOL_RESET : BOOT_PROTOCOL_RESPONSE;
}
