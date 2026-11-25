#include "rtt_debug.h"
#include "SEGGER_RTT.h"
#include "app.h"
#include "debug_link.hpp"

namespace
{
char up_buffer[16384];
char down_buffer[1024];
volatile bool initialized = false;
bool transmit(const uint8_t* bytes, size_t size)
{
    // 非阻塞整帧写入，探针未连接或缓冲满时丢帧，不等待探针。
    return SEGGER_RTT_WriteNoLock(1U, bytes, static_cast<unsigned>(size)) == size;
}
} // namespace
DebugLink rtt_debug(axis, transmit);
extern "C" void rtt_debug_init()
{
    SEGGER_RTT_Init();
    SEGGER_RTT_ConfigUpBuffer(1U, "F503_Debug", up_buffer, sizeof(up_buffer),
                              SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    SEGGER_RTT_ConfigDownBuffer(1U, "F503_Command", down_buffer, sizeof(down_buffer),
                                SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    initialized = true;
}
extern "C" void rtt_debug_sample()
{
    if (initialized)
        rtt_debug.sample();
}
extern "C" bool rtt_debug_owns_control()
{
    return initialized && rtt_debug.owned;
}
extern "C" void rtt_debug_process()
{
    if (!initialized)
        return;
    uint8_t bytes[256];
    const unsigned size = SEGGER_RTT_ReadNoLock(1U, bytes, sizeof(bytes));
    for (unsigned i = 0; i < size; ++i)
        rtt_debug.receive(bytes[i], app_uptime_ms);
    rtt_debug.poll(app_uptime_ms);
}
