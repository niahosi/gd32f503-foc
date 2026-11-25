#include "boot_flash.h"

#include "boot_crc.h"
#include "boot_memory_map.h"
#include "flash_storage.h"

#include <string.h>

typedef struct
{
    uint32_t configured_size;
    uint32_t write_offset;
    uint8_t pending[8];
    uint8_t pending_length;
} boot_flash_writer_t;

static boot_flash_writer_t writer __attribute__((aligned(8)));

/* F503 擦写通过共用接口完成，每个操作均检查实际返回值和地址边界。 */
static bool erase_range(uint32_t address, uint32_t length)
{
    return flash_storage_erase(address, length);
}
static bool program_doubleword(uint32_t address, const uint8_t bytes[8])
{
    return flash_storage_program(address, bytes, 8U);
}

static bool flush_pending(void)
{
    if (writer.pending_length == 0U)
    {
        return true;
    }
    memset(writer.pending + writer.pending_length, 0xFF, sizeof(writer.pending) - writer.pending_length);
    if (!program_doubleword(FLASH_IMAGE_ADDR + writer.write_offset - writer.pending_length, writer.pending))
    {
        return false;
    }
    writer.pending_length = 0U;
    return true;
}

bool boot_flash_erase_image(void)
{
    memset(&writer, 0, sizeof(writer));
    return erase_range(FLASH_IMAGE_ADDR, FLASH_IMAGE_SIZE);
}

bool boot_flash_begin_image(uint32_t image_size)
{
    if (image_size < 8U || image_size > FLASH_IMAGE_MAX_SIZE)
    {
        return false;
    }
    if (!boot_flash_erase_image())
    {
        return false;
    }
    writer.configured_size = image_size;
    return true;
}

bool boot_flash_append(const uint8_t *data, uint8_t length)
{
    if (data == NULL || length == 0U || length > 4U || writer.write_offset + length > writer.configured_size)
    {
        return false;
    }
    for (uint8_t i = 0U; i < length; ++i)
    {
        writer.pending[writer.pending_length++] = data[i];
        ++writer.write_offset;
        if (writer.pending_length == sizeof(writer.pending) && !flush_pending())
        {
            return false;
        }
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
    if (writer.write_offset != writer.configured_size || !flush_pending() ||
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
    return program_doubleword(FLASH_IMAGE_CRC_ADDR, crc_metadata) &&
           program_doubleword(FLASH_IMAGE_LEN_ADDR, length_metadata);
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
    if (!boot_flash_image_valid() || !erase_range(FLASH_APP_ADDR, FLASH_APP_SIZE))
    {
        return false;
    }
    const uint32_t length = *(const uint32_t *)FLASH_IMAGE_LEN_ADDR;
    const uint32_t programmed_length = (length + 7U) & ~7U;
    if (!flash_storage_program(FLASH_APP_ADDR, (const void *)FLASH_IMAGE_ADDR, programmed_length))
        return false;
    return memcmp((const void *)FLASH_APP_ADDR, (const void *)FLASH_IMAGE_ADDR, length) == 0 &&
           boot_flash_application_valid();
}

bool boot_flash_discard_image(void)
{
    static const uint8_t invalid_metadata[8] = {0U};

    /* 安装完成后清零长度；不能只清 CRC，因为合法镜像的 CRC 也可能为零。 */
    if (!program_doubleword(FLASH_IMAGE_LEN_ADDR, invalid_metadata))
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
