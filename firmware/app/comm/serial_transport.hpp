#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif
    void serial_port_init(void);
    bool serial_port_read(unsigned port, uint8_t *byte);
    bool serial_port_send(unsigned port, const uint8_t *data, uint16_t length);
    bool serial_port_busy(unsigned port);
#ifdef __cplusplus
}
#endif

/** @brief 两路串口共用逐字节组帧，支持分包、粘包及运行/升级两种帧头。 */
class FrameDecoder
{
public:
    uint8_t frame[128]{}; ///< 已完整接收的帧数据，有效长度为 expected。
    uint16_t expected{};  ///< 当前帧期望总字节数。

    void reset()
    {
        length_ = expected = 0U;
    }

    bool push(uint8_t byte, uint32_t now_ms)
    {
        if (length_ && now_ms - last_ms_ > 10U)
        {
            reset();
        }
        last_ms_ = now_ms;
        if (length_ == 0U)
        {
            if (byte == 0x55U || byte == 0x1AU)
            {
                frame[length_++] = byte;
            }
            return false;
        }
        if ((length_ == 1U && byte != (frame[0] == 0x55U ? 0xAAU : 0x7EU)) ||
            (length_ == 2U && (frame[0] == 0x55U ? (byte < 1U || byte > 70U) : (byte != 14U))))
        {
            reset();
            if (byte == 0x55U || byte == 0x1AU)
            {
                frame[length_++] = byte;
            }
            return false;
        }
        frame[length_++] = byte;
        if (length_ == 3U)
        {
            expected = frame[0] == 0x55U ? byte + 5U : 14U;
        }
        if (expected && length_ == expected)
        {
            length_ = 0U;
            return true;
        }
        return false;
    }

private:
    uint16_t length_{};
    uint32_t last_ms_{};
};

struct SerialDebug
{
    volatile uint32_t rx_bytes{}, rx_overflow{}, rx_errors{}, tx_frames{}, tx_busy{}, tx_done{};
};
extern SerialDebug serial_debug[2];
void serial_init();
void serial_process();
