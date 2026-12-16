/* SPDX-License-Identifier: GPL-3.0-or-later
 * Faults are applied to one copy of the synthetic inputs, not by changing
 * recorded results or using expected status codes in the control program. */
#include "cases12.h"
#include <string.h>

enum Scenario {
    CLEAN, SILENT_A, SILENT_B, CRC_A, OLD_A, OLD_BOTH, BOOT_OLD, ECHO, CONFLICT, COHERENT,
    CUT, GAP, NODE_TIME, WIRE_LATE, BLACKOUT, REORDER, ALTERNATE, VETO, WATCH, NO_DONE,
    EARLY, LATE, SINGLE_FREEZE, WATCH_FREEZE, DUAL_FREEZE, BLIND, ALL_FREEZE,
    SLIP, SLIP_BOTH, BACKREAD, CPU_OFF, SPI_FAIL, AUX_FAIL, I2C_COMMON, GNSS_GAP,
    AIR_DRIFT, HEIGHT_ALL, THRUST_LOSS, COM_ERROR,
    SPLIT_DP, SPLIT_BARO, SPLIT_MAG, TOTAL
};
static const S12Case catalog[TOTAL]={
    {"nominal",0,0,0,0},           {"path-a",200,600,7,0},
    {"path-b",200,600,7,0},        {"crc-a",200,50,7,0},
    {"replay-a",200,20,7,0},       {"replay-both",200,1,7,0},
    {"old-epoch",200,1,7,0},       {"duplicate",200,10,7,0},
    {"conflict",200,30,1,0},       {"coherent",200,1,7,0},
    {"split",200,1,1,9},           {"gap",200,1,3,4},
    {"node-clock",200,1,7,7},      {"late-link",200,1,7,0},
    {"blackout",200,1,7,0},        {"reverse",0,27600,7,0},
    {"alternate",0,27600,7,0},     {"monitor",200,1,2,0},
    {"watchdog",200,1,1,0},        {"missing",200,1,1,0},
    {"early",200,1,2,0},           {"late",200,1,4,0},
    {"clock",200,1,1,0},           {"witness",200,1,2,0},
    {"dual-clock",200,1,4,0},      {"blind",200,200,1,0},
    {"freeze-all",200,200,7,0},    {"slip",200,1,7,0},
    {"slip-twice",200,2,7,0},      {"readback",200,1,4,0},
    {"power",200,1,1,0},           {"spi",200,1,2,0},
    {"i2c",200,40,2,0},            {"i2c-common",7600,240,7,0},
    {"gnss",200,800,2,0},          {"airspeed",7600,20000,7,0},
    {"height",7600,20000,7,0},     {"loss0",1000,26600,7,0},
    {"command",200,50,1,0},
    {"branch-air",7600,240,7,0},  {"branch-baro",7600,240,7,0},
    {"branch-mag",7600,240,7,0}
};

static unsigned lookup(const char *name)
{
    if(name)for(unsigned j=0;j<TOTAL;j++)if(!strcmp(name,catalog[j].name))return j;
    return TOTAL;
}
unsigned s12_count(void){return TOTAL;}
const char *s12_name(unsigned i){return i<TOTAL?catalog[i].name:NULL;}
bool s12_lookup(const char *name,S12Case *out)
{
    unsigned index=lookup(name);
    if(!out||index==TOTAL)return false;
    *out=catalog[index];
    return true;
}

bool s12_stimulus(const S12Case *s,unsigned k,M11Input *u,B12Faults *f)
{
    if(!s||!u||!f||k>=M11_FRAMES||s->node>=10u||s->onset>=M11_FRAMES||
       s->lanes>7u||s->span>M11_FRAMES)return false;
    unsigned scenario=lookup(s->name);
    if(scenario==TOTAL)return false;
    *u=(M11Input){.frame=k,.substeps=2,.cruise_mps=62.};
    f11_defaults(&u->world);
    b12_defaults(f);
    if(k<s->onset||k-s->onset>=s->span)return true;
    unsigned m=s->lanes;
    switch(scenario){
    case CLEAN: break;
    case SILENT_A: f->silence[0]=m;break;
    case SILENT_B: f->silence[1]=m;break;
    case CRC_A: f->corrupt[0]=m;break;
    case OLD_A: f->replay[0]=m;break;
    case OLD_BOTH: f->replay[0]=f->replay[1]=m;break;
    case BOOT_OLD: f->old_epoch[0]=f->old_epoch[1]=m;break;
    case ECHO: f->repeat[0]=f->repeat[1]=m;break;
    case CONFLICT: f->conflict[1]=m;break;
    case COHERENT: f->conflict[0]=f->conflict[1]=m;break;
    case CUT: case GAP: f->cut[s->node][0]=f->cut[s->node][1]=m;break;
    case NODE_TIME: f->rx_offset_us[s->node]=201;break;
    case WIRE_LATE: f->delay_us[0]=f->delay_us[1]=201;break;
    case BLACKOUT: f->silence[0]=f->silence[1]=m;break;
    case REORDER: f->reverse_order=true;break;
    case ALTERNATE:
        if(k%3u==1u)f->silence[0]=m;
        if(k%3u==2u)f->corrupt[1]=m;
        f->reverse_order=(k%2u)==1u;
        break;
    case VETO: f->monitor_veto=m;break;
    case WATCH: f->slow_watchdog=m;break;
    case NO_DONE: f->missing_done=m;break;
    case EARLY: case LATE:
        for(unsigned j=0;j<3;j++)if(m&(1u<<j))f->completion[j]=scenario==EARLY?1u:32u;
        break;
    case SINGLE_FREEZE: f->freeze_clock=m;break;
    case WATCH_FREEZE: f->freeze_witness=m;break;
    case DUAL_FREEZE: f->freeze_clock=f->freeze_witness=m;break;
    case BLIND: case ALL_FREEZE: f->blind_echo=f->freeze_clock=f->freeze_witness=m;break;
    case SLIP: case SLIP_BOTH: f->skip_clock=m;break;
    case BACKREAD: f->false_echo=m;break;
    case CPU_OFF: f->power_loss=m;break;
    case SPI_FAIL: case AUX_FAIL: case I2C_COMMON: case GNSS_GAP:
        for(unsigned j=0;j<3;j++)if(m&(1u<<j))
            u->sensor_fault[j]=(scenario==SPI_FAIL)?O10_IMU_IO:(scenario==GNSS_GAP?O10_GNSS_GAP:O10_I2C_IO);
        break;
    case AIR_DRIFT:
        for(unsigned j=0;j<3;j++)if(m&(1u<<j))u->pitot_offset[j]=18.;
        break;
    case HEIGHT_ALL:
        for(unsigned j=0;j<3;j++)if(m&(1u<<j))u->height_offset[j]=1.;
        break;
    case THRUST_LOSS: u->world.failed=1;break;
    case COM_ERROR: u->command_fault=m;break;
    case SPLIT_DP: case SPLIT_BARO: case SPLIT_MAG:
        for(unsigned j=0;j<3;j++)if(m&(1u<<j))
            u->sensor_fault[j]=scenario==SPLIT_DP?O12_DP_IO:
                               scenario==SPLIT_BARO?O12_BARO_IO:O12_MAG_IO;
        break;
    default:return false;
    }
    return true;
}
