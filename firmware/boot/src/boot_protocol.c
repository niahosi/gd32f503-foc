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
    context.device_id = device_id;
    rx_length = 0U;
}

bool boot_protocol_push_byte(uint8_t byte, uint8_t frame[BOOT_AAC_FRAME_SIZE]) {
    uint8_t *buffer=rx_buffer;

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
        rx_length = byte == BOOT_AAC_HEADER0 ? 1U : 0U;
        if (rx_length != 0U)
        {
            buffer[0] = byte;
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
        if (context.state != BOOT_UPDATE_STATE_CONFIG || context.image_code != BOOT_IMAGE_CODE ||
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
