/* SPDX-License-Identifier: GPL-3.0-or-later
 * Synthetic three-clock comparison. The test observer knows elapsed time.
 * Both clocks exposed to the partition can pause together. No actual waits. */
#include "sil11.h"
#include "binding11.h"
#include "epoch11.h"
#include <errno.h>
#include <limits.h>
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef NDEBUG
#error Test assertions required
#endif
enum { SINGLE, SEPARATE, SHARED };
/* Additional two-frame stress test. A delay begins at one named checkpoint.
 * No host timer is read in this path. The observer is hidden from the adapter. */
enum { VISIBLE_LOCAL, VISIBLE_BOTH, FROZEN_LOCAL, FROZEN_BOTH };
static bool stress;
static unsigned wiring,begin_at,delay_ns;
static unsigned session=12;
static bool warm=true;
static unsigned mode,late,stall,finish,tail,fault,k,phase,points,sends,hm,stopped,breach;
static uint8_t mailbox[L11_SIZE];
static int64_t writing;
static S11Trial images;
static T10Run saved;
static P11Application application;
static void (*entry)(void);
static int64_t release(void){return INT64_C(7000000000)+(int64_t)k*L11_PERIOD_NS;}

static int64_t ideal(unsigned point)
{
    unsigned pre=k?finish:1400u;
    const unsigned offsets[]={100,180,1210,pre,pre+(k?tail:40u)};
    assert(point<5);
    return release()+(int64_t)offsets[point]*1000;
}
static int64_t elapsed(unsigned point)
{
    int64_t extra=k?(int64_t)late+(point>=P11_COMPUTED?stall:0u):0;
    if(stress)return ideal(point)+(k&&point>=begin_at?(int64_t)delay_ns:0);
    return ideal(point)+extra*1000;
}
static int64_t local(unsigned point)
{
    if(!stress||wiring>=FROZEN_LOCAL)return ideal(point);
    return elapsed(point)/P11_TICK_NS*P11_TICK_NS;
}
static bool tap(P11Stamp *stamp)
{
    unsigned point=points++%5u;
    assert(point<=P11_AFTER);
    if(k&&point==P11_BEFORE&&fault==16)return true;
    *stamp=P11Stamp{session,k,point,2,mode==SHARED?local(point):elapsed(point)};
    if(!k)return true;
    if(point==P11_BEFORE){
        switch(fault){
        case 1:return false;
        case 2:stamp->point=P11_RECEIVE;break;
        case 3:stamp->epoch--;break;
        case 4:stamp->frame--;break;
        case 5:stamp->source=1;break;
        case 6:stamp->ns=local(P11_COMPUTED);break;
        case 7:stamp->ns=-1;break;
        default:break;
        }
    }
    if(point==P11_RELEASE&&(fault==9||fault==10))stamp->ns+=fault==9?20000:21000;
    return !(point==P11_AFTER&&fault==8);
}

void GET_PARTITION_STATUS(PARTITION_STATUS_TYPE *p,RETURN_CODE_TYPE *rc)
{
    p->PERIOD=L11_PERIOD_NS/P11_TICK_NS;
    p->DURATION=4000000/P11_TICK_NS;
    p->OPERATING_MODE=warm?WARM_START:COLD_START;
    *rc=NO_ERROR;
}
void CREATE_SAMPLING_PORT(NAME_TYPE name,MESSAGE_SIZE_TYPE n,PORT_DIRECTION_TYPE dir,
                          SYSTEM_TIME_TYPE refresh,SAMPLING_PORT_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    assert(name[0]=='T'&&n==48&&refresh==L11_MAX_AGE_NS/P11_TICK_NS);
    *id=(SAMPLING_PORT_ID_TYPE)(dir==DESTINATION?7:8);
    *rc=NO_ERROR;
}
void GET_SAMPLING_PORT_STATUS(SAMPLING_PORT_ID_TYPE id,SAMPLING_PORT_STATUS_TYPE *p,RETURN_CODE_TYPE *rc)
{
    p->MAX_MESSAGE_SIZE=48;
    p->REFRESH_PERIOD=L11_MAX_AGE_NS/P11_TICK_NS;
    p->PORT_DIRECTION=id==7?DESTINATION:SOURCE;
    *rc=NO_ERROR;
}
void CREATE_PROCESS(PROCESS_ATTRIBUTE_TYPE *a,PROCESS_ID_TYPE *id,RETURN_CODE_TYPE *rc)
{
    entry=a->ENTRY_POINT;
    *id=13;
    *rc=NO_ERROR;
}
void START(PROCESS_ID_TYPE id,RETURN_CODE_TYPE *rc){assert(id==13);*rc=NO_ERROR;}
void SET_PARTITION_MODE(OPERATING_MODE_TYPE m,RETURN_CODE_TYPE *rc){assert(m==NORMAL);*rc=NO_ERROR;}
void GET_TIME(SYSTEM_TIME_TYPE *now,RETURN_CODE_TYPE *rc)
{
    unsigned point=phase++%4u;
    if(!point)memcpy(&saved,s11_current(&images),sizeof saved);
    *now=local(point)/P11_TICK_NS;
    *rc=NO_ERROR;
}

/* Only the last arrival is retained. A fresh arrival does not imply a
 * fresh sensor sample. An old image or frame can carry a valid CRC. */
static void produce(void)
{
    if(k&&fault==12)return;
    int64_t source=release()-(k&&fault==11?1810000:100000);
    if(k&&fault==17)source=release()+200000;
    L11Sample s={.type=L11_INPUT,.epoch=session,.frame=k,.profile=610,
                 .timestamp_ns=(uint64_t)source,.field={300,-200,-400,40}};
    if(k&&fault==13)s.epoch--;
    if(k&&fault==14)s.frame--;
    writing=release()-100000;
    assert(l11_encode(&s,mailbox));
}
void READ_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE buf,MESSAGE_SIZE_TYPE *n,
                           VALIDITY_TYPE *v,RETURN_CODE_TYPE *rc)
{
    assert(id==7);
    memcpy(buf,mailbox,sizeof mailbox);
    *n=L11_SIZE;
    *v=local(P11_RECEIVE)-writing<=L11_MAX_AGE_NS?VALID:INVALID;
    *rc=NO_ERROR;
}
void WRITE_SAMPLING_MESSAGE(SAMPLING_PORT_ID_TYPE id,MESSAGE_ADDR_TYPE buf,MESSAGE_SIZE_TYPE n,
                            RETURN_CODE_TYPE *rc)
{
    L11Sample diag;
    assert(id==8&&n==48&&s11_pending(&images));
    assert(l11_decode(static_cast<const uint8_t *>(buf),48,L11_PREPARED,session,k,610,(uint64_t)local(P11_COMPUTED)+10000u,&diag)==L11_OK);
    sends++;
    *rc=NO_ERROR;
}
void PERIODIC_WAIT(RETURN_CODE_TYPE *rc)
{
    assert(k==0&&s11_current(&images)->sink.committed==1);
    k++;
    produce();
    *rc=NO_ERROR;
}
void RAISE_APPLICATION_ERROR(ERROR_CODE_TYPE code,MESSAGE_ADDR_TYPE message,MESSAGE_SIZE_TYPE n,
                             RETURN_CODE_TYPE *rc)
{
    assert(code==P11_HM_CODE&&n==8&&((uint8_t *)message)[3]==p11_review().status);
    assert(!s11_pending(&images));
    hm++;
    *rc=NO_ERROR;
}
void STOP_SELF(void){stopped++;}

static bool commit(void *state,unsigned epoch,unsigned frame)
{
    if(!application.commit(state,epoch,frame))return false;
    /* Independent test oracle. Only committed frames enter the tally. */
    if(elapsed(P11_RELEASE)-release()>L11_START_NS)breach|=1;
    if(elapsed(P11_RECEIVE)-writing>L11_MAX_AGE_NS)breach|=2;
    if(elapsed(P11_COMPUTED)-release()>=L11_PREPARE_NS)breach|=4;
    if(elapsed(P11_AFTER)-release()>=L11_FINISH_NS)breach|=8;
    return true;
}
static bool number(const char *arg,unsigned *out,unsigned lo,unsigned hi)
{
    char *end=NULL;
    errno=0;
    unsigned long a=strtoul(arg,&end,10);
    if(!arg[0]||strspn(arg,"0123456789")!=strlen(arg)||*end||errno||a<lo||a>hi)return false;
    *out=(unsigned)a;
    return true;
}
typedef struct { E11Bank bank; unsigned floor_epoch,failure; } Retained;
static bool advance(void *ctx,unsigned old,unsigned next,unsigned *observed)
{
    Retained *r=static_cast<Retained *>(ctx);
    if(old!=r->floor_epoch||next!=old+1u||r->failure==1)return false;
    r->floor_epoch=next;
    if(r->failure==2)return false;
    if(r->failure==3)return true;
    if(r->failure==4)r->bank.bytes[next&1u][5]^=1;
    *observed=next;
    return true;
}
static bool unhex(const char *text,uint8_t *dest,unsigned count)
{
    const char *alphabet="0123456789abcdef";
    if(strlen(text)!=2u*count)return false;
    for(unsigned i=0;i<count;i++){
        const char *a=strchr(alphabet,text[2u*i]),*b=strchr(alphabet,text[2u*i+1]);
        if(!a||!b)return false;
        dest[i]=(uint8_t)(16*(a-alphabet)+(b-alphabet));
    }
    return true;
}
static void hex(const uint8_t *src,unsigned count)
{
    for(unsigned i=0;i<count;i++)printf("%02x",(unsigned)src[i]);
}
/* A new OS host process per reset. The parent supplies exactly the bytes
 * left by the previous run, plus a separate simulated monotonic counter. */
static int restart(int argc,char **argv)
{
    Retained state={};
    unsigned bytes=0;
    if(argc!=7||!number(argv[2],&state.floor_epoch,0,UINT_MAX)||
       !unhex(argv[3],(uint8_t *)&state.bank.bytes,2u*E11_BYTES)||
       !number(argv[4],&bytes,0,E11_BYTES)||!number(argv[5],&state.failure,0,4))return 2;
    bool fresh=!strcmp(argv[6],"fresh");
    if(!fresh&&!unhex(argv[6],mailbox,sizeof mailbox))return 2;
    warm=state.floor_epoch!=0;
    P11Plan p={.profile=610,.frames=1,.release_ns=release(),.warm_restart=warm};
    unsigned result=e11_reserve(&p,&state.bank,P11_FAMILY_ID,state.floor_epoch,bytes,advance,&state);
    if(!result){
        session=p.epoch;
        assert(state.floor_epoch==session);
        if(fresh)produce();
        else writing=release()-100000;
        application=p11_sil(&images);
        assert(p11_install_checked(&p,&application,tap)&&entry);
        entry();
        assert(stopped==1&&!s11_pending(&images));
        assert(s11_current(&images)->sink.committed==p11_review().committed);
    }else assert(!p.epoch&&!p.previous_epoch&&!entry);
    P11Review r=p11_review();
    printf("%u %u %u %u %u %u %u %u ",result,state.floor_epoch,p.epoch,
           r.status,r.cause,r.committed,r.diagnostics,hm);
    hex((const uint8_t *)&state.bank.bytes,2u*E11_BYTES);
    putchar(' ');
    hex(mailbox,sizeof mailbox);
    putchar('\n');
    return 0;
}
int main(int argc,char **argv)
{
    if(argc>1&&!strcmp(argv[1],"--restart"))return restart(argc,argv);
    if(argc>1&&!strcmp(argv[1],"--delay")){
        if(argc!=5||!number(argv[2],&wiring,VISIBLE_LOCAL,FROZEN_BOTH)||
           !number(argv[3],&begin_at,P11_RELEASE,P11_AFTER)||
           !number(argv[4],&delay_ns,0,1000000000u))return 2;
        stress=true;
        finish=1400;
        tail=40;
        mode=wiring==VISIBLE_LOCAL?SINGLE:wiring==FROZEN_BOTH?SHARED:SEPARATE;
    }else if(argc!=7||!number(argv[1],&mode,0,2)||!number(argv[2],&late,0,3000)||
       !number(argv[3],&stall,0,3000)||!number(argv[4],&finish,1300,3600)||
       !number(argv[5],&tail,1,3000)||!number(argv[6],&fault,0,17))return 2;
    P11Plan p={.epoch=12,.previous_epoch=11,.profile=610,.frames=2,
               .release_ns=release(),.warm_restart=true};
    application=p11_sil(&images);
    P11Application wrapped=application;
    wrapped.commit=commit;
    produce();
    bool ok=mode==SINGLE?p11_install(&p,&wrapped):p11_install_checked(&p,&wrapped,fault==15?NULL:tap);
    if(ok){assert(entry);entry();}
    P11Review r=p11_review();
    assert(r.diagnostics==sends&&stopped==(unsigned)ok&&!s11_pending(&images));
    if(ok){
        const T10Run *live=s11_current(&images);
        assert(live&&live->sink.committed==r.committed&&r.committed<=2);
        if(r.committed==1)assert(!memcmp(live,&saved,sizeof saved));
    }
    printf("%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",(unsigned)P11_FAMILY_ID,r.status,
           r.cause,r.point,r.committed,r.discarded,r.diagnostics,r.failed_after_commit,breach,hm,r.checked);
    return 0;
}
