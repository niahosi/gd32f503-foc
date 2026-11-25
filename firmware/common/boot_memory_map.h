#ifndef BOOT_MEMORY_MAP_H
#define BOOT_MEMORY_MAP_H

/**
 * @file boot_memory_map.h
 * @brief App 与 Boot 共用的 Flash 布局、升级型号和 SRAM 启动请求。
 * @note FLASH_ 表示 Flash 区域；BOOT_ 表示升级协议和进入 Boot 的请求。
 */

#include <stdint.h>

/* 1. 芯片 Flash：总共 512 KB，每页 2 KB，结束地址不包含在有效范围内。 */
#define FLASH_BASE_ADDR 0x08000000UL
#define FLASH_END_ADDR 0x08080000UL
#define FLASH_PAGE_BYTES 0x00000800UL

/* 2. 程序区：Boot 32 KB，App 236 KB。 */
#define FLASH_BOOT_ADDR 0x08000000UL
#define FLASH_BOOT_SIZE 0x00008000UL
#define FLASH_APP_ADDR 0x08008000UL
#define FLASH_APP_SIZE 0x0003B000UL

/* 3. 升级暂存区：总共 236 KB，末尾两个双字保存 CRC32 和镜像长度。
 * MAX_SIZE 是可写入的最大固件载荷，不包括末尾 16 字节元数据。
 */
#define FLASH_IMAGE_ADDR 0x08043000UL
#define FLASH_IMAGE_SIZE 0x0003B000UL
#define FLASH_IMAGE_CRC_ADDR 0x0807DFF0UL
#define FLASH_IMAGE_LEN_ADDR 0x0807DFF8UL
#define FLASH_IMAGE_MAX_SIZE (FLASH_IMAGE_SIZE - 16UL)

/* 4. 参数和预留页：每页单独擦除，按地址从低到高排列。 */
#define FLASH_LOOP_ADDR 0x0807E000UL
#define FLASH_LOOP_SIZE 0x00000800UL /**< 外环增益，2 KB。 */

#define FLASH_RESERVED1_ADDR 0x0807E800UL
#define FLASH_RESERVED1_SIZE 0x00000800UL /**< 预留页 1，2 KB。 */

#define FLASH_HAND_ADDR 0x0807F000UL
#define FLASH_HAND_SIZE 0x00000800UL /**< 左右手及电机序号，2 KB，App 与 Boot 共用。 */

#define FLASH_RESERVED2_ADDR 0x0807F800UL
#define FLASH_RESERVED2_SIZE 0x00000800UL /**< 预留页 2，2 KB。 */

/* 5. 升级协议型号：ELA_Boot 对象 [0,1] 使用的硬件系列代码。 */
#define BOOT_IMAGE_CODE 0x07000001UL

/* 6. SRAM 启动请求：App 写入标记并复位，Boot 读取后进入升级。
 * 该地址属于 RAM，不是 Flash 参数页；避开 SRAM 顶部预留的 1 KB 启动请求区；链接器仅使用前 63 KB。
 */
#define BOOT_REQUEST_ADDR 0x2000FC00UL
#define BOOT_REQUEST_MAGIC 0xB00710ADUL

/* 7. 分区校验：防止修改布局后出现重叠、空洞或越界。 */
#if (FLASH_BOOT_ADDR + FLASH_BOOT_SIZE) != FLASH_APP_ADDR
#error "Boot 与 App 分区不连续"
#endif
#if (FLASH_APP_ADDR + FLASH_APP_SIZE) != FLASH_IMAGE_ADDR
#error "App 与升级暂存区不连续"
#endif
#if (FLASH_IMAGE_ADDR + FLASH_IMAGE_SIZE) != FLASH_LOOP_ADDR
#error "升级暂存区与外环参数页不连续"
#endif
#if (FLASH_LOOP_ADDR + FLASH_LOOP_SIZE) != FLASH_RESERVED1_ADDR ||                                 \
    (FLASH_RESERVED1_ADDR + FLASH_RESERVED1_SIZE) != FLASH_HAND_ADDR ||                            \
    (FLASH_HAND_ADDR + FLASH_HAND_SIZE) != FLASH_RESERVED2_ADDR
#error "外环参数、预留页 1、左右手和预留页 2 不连续"
#endif
#if (FLASH_RESERVED2_ADDR + FLASH_RESERVED2_SIZE) != FLASH_END_ADDR
#error "Flash 分区未覆盖完整 Flash 空间"
#endif

#if FLASH_IMAGE_CRC_ADDR != (FLASH_IMAGE_ADDR + FLASH_IMAGE_MAX_SIZE) ||                           \
    FLASH_IMAGE_LEN_ADDR != (FLASH_IMAGE_CRC_ADDR + 8UL) ||                                        \
    (FLASH_IMAGE_LEN_ADDR + 8UL) != FLASH_LOOP_ADDR
#error "升级元数据必须占用暂存区末尾两个 Flash 双字"
#endif
#if FLASH_IMAGE_MAX_SIZE > FLASH_APP_SIZE
#error "升级镜像最大载荷不能超过 App 分区"
#endif

#if (FLASH_BOOT_SIZE % FLASH_PAGE_BYTES) != 0UL || (FLASH_APP_SIZE % FLASH_PAGE_BYTES) != 0UL ||   \
    (FLASH_IMAGE_SIZE % FLASH_PAGE_BYTES) != 0UL || (FLASH_LOOP_SIZE % FLASH_PAGE_BYTES) != 0UL || \
    (FLASH_RESERVED1_SIZE % FLASH_PAGE_BYTES) != 0UL ||                                            \
    (FLASH_HAND_SIZE % FLASH_PAGE_BYTES) != 0UL ||                                                 \
    (FLASH_RESERVED2_SIZE % FLASH_PAGE_BYTES) != 0UL
#error "Flash 分区大小必须按擦除页对齐"
#endif

#endif
