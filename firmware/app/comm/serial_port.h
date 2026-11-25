#pragma once
#include <stdbool.h>
#include <stdint.h>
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
