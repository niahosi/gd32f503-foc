#include "boot_flash.h"

#include "boot_crc.h"
#include "boot_memory_map.h"
#include "flash_storage.h"

#include <string.h>

typedef struct
{
    uint32_t configured_size;
    uint32_t write_offset;
    uint8_t pending[256] __attribute__((aligned(8)));
    uint16_t pending_length;
    bool failed;
} boot_flash_writer_t;

static boot_flash_writer_t writer __attribute__((aligned(8)));

/** @brief 将缓存按 8 字节边界补齐并写入暂存区。 */
static bool flush_pending(void)
{
    if (writer.pending_length == 0U)
    {
        return true;
    }
    const uint16_t length = (writer.pending_length + 7U) & ~7U;
    memset(writer.pending + writer.pending_length, 0xFF, length - writer.pending_length);
    if (!flash_storage_program(FLASH_IMAGE_ADDR + writer.write_offset - writer.pending_length, writer.pending, length))
    {
        /** @note 编程失败可能已写入部分字，须重新开始并擦除暂存区。 */
        writer.failed = true;
        return false;
    }
    writer.pending_length = 0U;
    return true;
}

bool boot_flash_begin_image(uint32_t image_size)
{
    if (image_size < 8U || image_size > FLASH_IMAGE_MAX_SIZE)
    {
        return false;
    }
    memset(&writer, 0, sizeof(writer));
    const uint32_t erase_length = (image_size + FLASH_PAGE_BYTES - 1U) & ~(FLASH_PAGE_BYTES - 1U);
    const uint32_t metadata_page = FLASH_IMAGE_ADDR + FLASH_IMAGE_SIZE - FLASH_PAGE_BYTES;
    if (!flash_storage_erase(FLASH_IMAGE_ADDR, erase_length))
    {
        return false;
    }
    if (FLASH_IMAGE_ADDR + erase_length <= metadata_page && !flash_storage_erase(metadata_page, FLASH_PAGE_BYTES))
    {
        return false;
    }
    writer.configured_size = image_size;
    return true;
}

bool boot_flash_append(const uint8_t *data, uint16_t length)
{
    if (writer.failed || data == NULL || length == 0U || length > sizeof(writer.pending) ||
        writer.write_offset + length > writer.configured_size)
    {
        return false;
    }
    const uint32_t start = writer.write_offset;
    const uint16_t pending_start = writer.pending_length;
    while (length != 0U)
    {
        const uint16_t available = sizeof(writer.pending) - writer.pending_length;
        const uint16_t count = length < available ? length : available;
        memcpy(writer.pending + writer.pending_length, data, count);
        writer.pending_length += count;
        writer.write_offset += count;
        if (writer.pending_length == sizeof(writer.pending) && !flush_pending())
        {
            writer.write_offset = start;
            writer.pending_length = pending_start;
            return false;
        }
        data += count;
        length -= count;
    }
    return true;
}

static bool vectors_valid(uintptr_t address, uint32_t length)
{
    const uint32_t stack = *(const uint32_t *)address;
    const uint32_t reset = *(const uint32_t *)(address + 4U);
    return stack > 0x20000000UL && stack <= BOOT_REQUEST_ADDR && (stack & 7U) == 0U && (reset & 1U) != 0U &&
           reset >= FLASH_APP_ADDR && reset - FLASH_APP_ADDR < length;
}

bool boot_flash_finish_image(uint32_t expected_crc)
{
    uint8_t crc_metadata[8];
    uint8_t length_metadata[8];
    if (writer.failed || writer.write_offset != writer.configured_size || !flush_pending() ||
        !vectors_valid(FLASH_IMAGE_ADDR, writer.configured_size) ||
        boot_crc32((const void *)FLASH_IMAGE_ADDR, writer.configured_size) != expected_crc)
    {
        return false;
    }
    memset(crc_metadata, 0xFF, sizeof(crc_metadata));
    memset(length_metadata, 0xFF, sizeof(length_metadata));
    memcpy(crc_metadata, &expected_crc, sizeof(expected_crc));
    memcpy(length_metadata, &writer.configured_size, sizeof(writer.configured_size));
    /* 对方 Boot 的长度位于 CRC 后 8 字节，保留中间 4 字节作为兼容空洞。 */
    return flash_storage_program(FLASH_IMAGE_CRC_ADDR, crc_metadata, 8U) &&
           flash_storage_program(FLASH_IMAGE_LEN_ADDR, length_metadata, 8U);
}

bool boot_flash_image_valid(void)
{
    const uint32_t length = *(const uint32_t *)FLASH_IMAGE_LEN_ADDR;
    const uint32_t crc = *(const uint32_t *)FLASH_IMAGE_CRC_ADDR;
    return length >= 8U && length <= FLASH_IMAGE_MAX_SIZE && vectors_valid(FLASH_IMAGE_ADDR, length) &&
           boot_crc32((const void *)FLASH_IMAGE_ADDR, length) == crc;
}

/**
 * @brief 校验应用向量表中的栈顶地址和复位入口地址。
 *
 * @return true 表示应用向量表位于合法地址范围内。
 */
bool boot_flash_application_valid(void)
{
    return vectors_valid(FLASH_APP_ADDR, FLASH_APP_SIZE);
}

bool boot_flash_install_image(void)
{
    if (!boot_flash_image_valid())
    {
        return false;
    }
    const uint32_t length = *(const uint32_t *)FLASH_IMAGE_LEN_ADDR;
    const uint32_t erase_length = (length + FLASH_PAGE_BYTES - 1U) & ~(FLASH_PAGE_BYTES - 1U);
    if (!flash_storage_erase(FLASH_APP_ADDR, erase_length))
    {
        return false;
    }
    const uint32_t programmed_length = (length + 7U) & ~7U;
    if (!flash_storage_program(FLASH_APP_ADDR, (const void *)FLASH_IMAGE_ADDR, programmed_length))
    {
        return false;
    }
    return memcmp((const void *)FLASH_APP_ADDR, (const void *)FLASH_IMAGE_ADDR, length) == 0 &&
           boot_flash_application_valid();
}

bool boot_flash_discard_image(void)
{
    /* 擦除暂存区最后一页清除末尾 CRC 与长度元数据，避免对未擦除地址直接编程触发 FMC PGERR。 */
    const uint32_t metadata_page = FLASH_IMAGE_ADDR + FLASH_IMAGE_SIZE - FLASH_PAGE_BYTES;
    if (!flash_storage_erase(metadata_page, FLASH_PAGE_BYTES))
    {
        return false;
    }
    memset(&writer, 0, sizeof(writer));
    return true;
}

uint32_t boot_flash_written_size(void)
{
    return writer.write_offset;
}
