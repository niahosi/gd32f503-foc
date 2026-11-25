#pragma once
#include <stdbool.h>
#ifdef __cplusplus
extern "C"
{
#endif
    void rtt_debug_init(void);
    void rtt_debug_process(void);
    void rtt_debug_sample(void);
    bool rtt_debug_owns_control(void);
#ifdef __cplusplus
}
#endif
