#ifndef BOOT_PROTOCOL_H
#define BOOT_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#include "boot_protocol_defs.h"

typedef enum {
    BOOT_PROTOCOL_NO_RESPONSE = 0,
    BOOT_PROTOCOL_RESPONSE,
    BOOT_PROTOCOL_INSTALL_AND_RUN
} boot_protocol_result_t;

void boot_protocol_init(uint8_t device_id);
bool boot_protocol_push_byte(uint8_t byte, uint8_t frame[BOOT_AAC_FRAME_SIZE]);
boot_protocol_result_t boot_protocol_process(const uint8_t request[BOOT_AAC_FRAME_SIZE],
                                             uint8_t response[BOOT_AAC_FRAME_SIZE]);
void boot_protocol_set_response_value(uint8_t response[BOOT_AAC_FRAME_SIZE], uint32_t value);

#endif
