#include "bus.h"
SResult lis_init(const SensorBus *b,uint8_t addr)
{
    if(addr!=0x1c && addr!=0x1e) return S_CONFIG;
    uint8_t id;
    if(!reg_read(b,addr,0x0f,&id,1)) return S_IO;
    if(id!=0x3d) return S_ID;
    /* Enter power-down before setting 80 Hz, ultra-high performance,
       +/-4 gauss, BDU, little endian. Last write enables continuous mode. */
    const uint8_t settings[][2]={{0x22,3},{0x20,0x7c},{0x21,0},{0x23,0x0c},
                                  {0x24,0x40},{0x22,0}};
    for(unsigned j=0;j<6;j++) {
        uint8_t reg=settings[j][0],v=settings[j][1],check;
        if(!reg_write(b,addr,reg,v) || !reg_read(b,addr,reg,&check,1)) return S_IO;
        if(check!=v) return S_CONFIG;
    }
    return S_OK;
}
SResult lis_read(const SensorBus *b,uint8_t addr,uint32_t now,Magnetic *out)
{
    uint8_t status,d[6];
    if(!reg_read(b,addr,0x27,&status,1)) return S_IO;
    if(!(status&8u)) return S_WAIT;
    /* Auto-increment on I2C. Drain the complete block also on overrun. */
    if(!reg_read(b,addr,0xa8,d,6)) return S_IO;
    if(status&0xf0u) return S_OVERRUN;
    Magnetic m;
    m.us=now;
    for(unsigned j=0;j<3;j++) {
        int32_t v=sx16(le16u(d+2*j));
        if(v<=-32767 || v>=32767) return S_CLIP;
        m.ut[j]=(float)v*(100.0f/6842.0f);
    }
    *out=m;
    return S_OK;
}
