#include "axis.hpp"
#include "device_config.h"
#include "legacy_protocol.hpp"
#include <cstdio>
#include <cstring>
#include <vector>
extern void flash_reset();
int main()
{
    flash_reset();
    if (!dev_cfg_write_identity(0, 1)) return 3;
    axis.initialize();
    axis.estimate.pos_est_rad = -6;
    axis.estimate.vel_est_rad_s = -100;
    axis.foc.iq_a = -.123f;
    LegacyProtocol protocol(axis);
    protocol.reset({3, 3, 80, 60, 1000, 800, 1800});
    char line[1024];
    while (std::fgets(line, sizeof(line), stdin))
    {
        std::vector<unsigned char> request;
        unsigned value;
        for (unsigned i = 0; i + 1 < std::strlen(line); i += 2)
        {
            if (std::sscanf(line + i, "%2x", &value) != 1) return 2;
            request.push_back(value);
        }
        unsigned char response[128];
        const unsigned size = protocol.process(request.data(), request.size(), response);
        for (unsigned i = 0; i < size; ++i) std::printf("%02x", response[i]);
        std::putchar('\n');
    }
}
