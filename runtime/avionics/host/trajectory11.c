/* SPDX-License-Identifier: GPL-3.0-or-later
 * Big-endian test records. Serialize named fields, never struct padding.
 * The trace is written by the host observer, never an APEX service. */
#include "trajectory11.h"
#include <stdio.h>
#include <float.h>
#include <math.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
_Static_assert(sizeof(double)==8&&DBL_MANT_DIG==53&&DBL_MAX_EXP==1024,"binary64 test host");

bool trajectory11_open(void)
{
#ifdef _WIN32
    if(_setmode(_fileno(stdout),_O_BINARY)<0)return false;
#endif
    const double one=1.;
    uint64_t bits;
    memcpy(&bits,&one,sizeof bits);
    return bits==UINT64_C(0x3ff0000000000000);
}

static void append(uint8_t *dest,unsigned *offset,uint64_t value,unsigned bytes)
{
    for(unsigned j=0;j<bytes;j++)
        dest[(*offset)++]=(uint8_t)(value>>(8u*(bytes-1u-j)));
}

bool trajectory11_write(const M11Run *s)
{
    if(!s||!s->initialized||s->terminal||!s->next||s->next!=s->last.frame+1u)return false;
    const M11Record *r=&s->last;
    const O10Truth *b=&s->plant.body;
    const F11Actuators *a=&s->plant.actual,*u=&s->last_command;
    const unsigned header[]={r->frame,r->phase,r->votes,r->selected,r->air_flags,r->supply_lost,
                             r->limited,r->failed};
    const struct {const double *value;unsigned n;} fields[]={
        {b->p,3},{b->v,3},{b->q,4},{b->omega,3},
        {a->thrust,6},{a->tilt,6},{a->surface,4},
        {u->thrust,6},{u->tilt,6},{u->surface,4}
    };
    uint8_t output[8u*4u+45u*8u];
    unsigned offset=0;
    for(unsigned i=0;i<sizeof header/sizeof header[0];i++){
        if(offset+4u>sizeof output)return false;
        append(output,&offset,header[i],4);
    }
    for(unsigned i=0;i<sizeof fields/sizeof fields[0];i++){
        for(unsigned j=0;j<fields[i].n;j++){
            uint64_t bits;
            if(offset+8u>sizeof output||!isfinite(fields[i].value[j]))return false;
            memcpy(&bits,fields[i].value+j,sizeof bits);
            append(output,&offset,bits,8);
        }
    }
    return offset==sizeof output&&fwrite(output,1,sizeof output,stdout)==sizeof output;
}
