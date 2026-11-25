#include "debug_link.hpp"
#include <cstdio>
#include <cstring>
extern void flash_reset();
static bool output(const uint8_t* data, size_t size)
{
    for (size_t i = 0; i < size; ++i) std::printf("%02x", data[i]);
    std::putchar('\n'); return true;
}
int main()
{
    flash_reset();axis.initialize();DebugLink link(axis,output);
    axis.foc.iq_ref_a=.2f;axis.foc.iq_a=-.1f;axis.foc.id_a=.01f;
    axis.current_sense.measurement.vbus_v=12;
    char line[1024];
    while(std::fgets(line,sizeof(line),stdin))
    {
        if(std::strncmp(line,"tick",4)==0)
        { for(unsigned i=0;i<30;++i)link.sample();link.poll(0);continue; }
        for(unsigned i=0;i+1<std::strlen(line);i+=2)
        { unsigned value;if(std::sscanf(line+i,"%2x",&value)!=1)return 2;link.receive(value,0); }
    }
}
