#ifndef BOOT_FLASH_H
#define BOOT_FLASH_H

#include <stdbool.h>
#include <stdint.h>

bool boot_flash_begin_image(uint32_t image_size);
/** @brief 追加 1 至 256 字节，满 256 字节时编程暂存区。 */
bool boot_flash_append(const uint8_t *data, uint16_t length);
bool boot_flash_finish_image(uint32_t expected_crc);
bool boot_flash_image_valid(void);
bool boot_flash_install_image(void);
bool boot_flash_discard_image(void);
bool boot_flash_application_valid(void);
uint32_t boot_flash_written_size(void);

#endif
