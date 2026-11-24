#pragma once
#include <stdint.h>

/** @brief 两路串口共用逐字节组帧，支持分包、粘包及运行/升级两种帧头。 */
class FrameDecoder
{
  public:
    bool push(uint8_t byte, uint32_t now_ms);
    void reset();
    const uint8_t *data() const
    {
        return frame_;
    }
    uint16_t size() const
    {
        return expected_;
    }

  private:
    uint8_t frame_[128]{};
    uint16_t length_{}, expected_{};
    uint32_t last_ms_{};
};
struct SerialDebug
{
    volatile uint32_t rx_bytes{}, rx_overflow{}, rx_errors{}, tx_frames{}, tx_busy{}, tx_done{};
};
extern SerialDebug serial_debug[2];
void serial_init();
void serial_process();
void serial_rx_restart();
uint8_t serial_device_id();
