#include "serial_transport.hpp"
void FrameDecoder::reset()
{
    length_ = expected_ = 0;
}
bool FrameDecoder::push(uint8_t byte, uint32_t now_ms)
{
    if (length_ && now_ms - last_ms_ > 10U)
        reset();
    last_ms_ = now_ms;
    if (length_ == 0U)
    {
        if (byte == 0x55U || byte == 0x1AU)
            frame_[length_++] = byte;
        return false;
    }
    if ((length_ == 1U && byte != (frame_[0] == 0x55U ? 0xAAU : 0x7EU)) ||
        (length_ == 2U && (frame_[0] == 0x55U ? (byte < 1U || byte > 70U) : (byte != 14U))))
    {
        reset();
        if (byte == 0x55U || byte == 0x1AU)
            frame_[length_++] = byte;
        return false;
    }
    frame_[length_++] = byte;
    if (length_ == 3U)
        expected_ = frame_[0] == 0x55U ? byte + 5U : 14U;
    if (expected_ && length_ == expected_)
    {
        length_ = 0U;
        return true;
    }
    return false;
}
