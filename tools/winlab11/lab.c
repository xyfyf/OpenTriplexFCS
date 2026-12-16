/* SPDX-License-Identifier: GPL-3.0-or-later
 * Host-only reader for fixed, audited SIL cases in OpenTriplexFCS v0.11. */
#include "lab.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stdlib.h>
#include "lab_index.h"

#define COUNT(x) (sizeof(x)/sizeof((x)[0]))
_Static_assert(COUNT(cases)==12048,"incomplete case index");
_Static_assert(COUNT(images)==10,"incomplete tool set");

typedef struct {
    bool en, csv, single;
    const char *name;
    unsigned part, total;
} Options;
static Observation sample;
static void say(const char *format,...)
{
    char line[4096];
    va_list args;
    va_start(args,format);
    int size=vsnprintf(line,sizeof line,format,args);
    va_end(args);
    if(size>0&&(size_t)size<sizeof line)write_text(line);
}
static bool eq(const char *a,const char *b){return strcmp(a,b)==0;}
static void usage(void)
{
    write_text("OpenTriplex Lab v0.11 | Windows x64 | OFFLINE SIL ONLY\n"
        "  OpenTriplex-Lab.exe [--lang zh|en] [--suite NAME | --case ID] [--csv] [--part I/N]\n"
        "  NAME = demo | rtos | start | window | delay | restart | tilt | explore\n"
        "         height | pad | outages | platform | tilt-full | common | all\n"
        "  EXAMPLES    --case vx/tilt_checked_pre     --case gh/delay/blind\n"
        "              --case loss-hover              --suite platform --csv\n"
        "  Use cases.csv for IDs. No vendor runtime, hardware I/O or flight authority.\n");
}
static bool part(const char *s,Options *o)
{
    if(!s[0]||strlen(s)>5||strspn(s,"0123456789/")!=strlen(s))return false;
    char *end=NULL;
    unsigned long a=strtoul(s,&end,10);
    if(*end!='/')return false;
    unsigned long b=strtoul(end+1,&end,10);
    if(*end||a<1||a>b||b>32)return false;
    o->part=(unsigned)a;
    o->total=(unsigned)b;
    return true;
}
static bool parse(int argc,char **argv,Options *o)
{
    bool section=false,shard=false,lang=false;
    for(int i=1;i<argc;i++){
        const char *key=argv[i];
        if(eq(key,"--csv")&&!o->csv){o->csv=true;continue;}
        if(++i>=argc)return false;
        const char *v=argv[i];
        if(eq(key,"--lang")&&!lang&&(eq(v,"en")||eq(v,"zh"))){
            o->en=eq(v,"en");lang=true;
        }else if((eq(key,"--case")||eq(key,"--suite"))&&!section){
            o->single=eq(key,"--case");o->name=v;section=true;
        }else if(eq(key,"--part")&&!shard&&part(v,o))shard=true;
        else return false;
    }
    return !o->single||!shard;
}
static bool chosen(const Trial *t,const Options *o)
{
    if(o->single)return eq(t->id,o->name);
    if(eq(o->name,"all"))return true;
    if(eq(o->name,"demo"))return t->demo;
    if(eq(o->name,"tilt-full"))return eq(t->group,"tilt")||eq(t->group,"explore");
    if(eq(o->name,"platform"))return eq(t->group,"rtos")||eq(t->group,"start")||
        eq(t->group,"window")||eq(t->group,"delay")||eq(t->group,"restart");
    if(eq(o->name,"common"))return eq(t->group,"height")||eq(t->group,"pad")||eq(t->group,"outages");
    return eq(t->group,o->name);
}
static void field(const char *key)
{
    const char *pos=strstr(sample.line,key);
    if(pos)say("  %.*s",(int)strcspn(pos," "),pos);
}
static void compact(const Trial *t,bool en)
{
    say("  %-24s",t->id);
    if(eq(t->group,"rtos")){
        field("committed=");field("discarded=");field("after_commit=");
    }else if(eq(t->group,"tilt")||eq(t->group,"explore")){
        field("outcome=");field("frames=");field("code=");
        if(eq(t->id,"nominal"))field("max_h_error=");
    }else if(eq(t->group,"height")){
        field("peak_up=");field("first_alert=");
    }else if(eq(t->group,"pad")){
        field("peak_m=");field("flag=");
    }else if(eq(t->group,"outages")){
        write_text(en?"  832 outage rows, SHA-256 matched":"  832 条失联记录的 SHA-256 一致");
    }else if(eq(t->group,"start")){
        unsigned f,boot,r,e,ctr,a,s,z,c,ticks;
        if(sscanf(sample.line,"%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",&f,&boot,&r,&e,&ctr,&a,&s,&z,&c,&ticks)==10)
            say("  boot=%u  counter=%u  committed=%u",boot,ctr,ticks);
    }else if(eq(t->group,"delay")||eq(t->group,"window")){
        unsigned f,st,c,p,k,d,tx,post,over,hm;
        if(sscanf(sample.line,"%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",&f,&st,&c,&p,&k,&d,&tx,&post,&over,&hm)==10)
            say("  committed=%u  after_commit=%u  breach=%u  hm=%u",k,post,over,hm);
    }else if(eq(t->group,"restart")){
        say("  %.*s ...",24,sample.line);
    }
    write_text("\n");
}
static void intro(bool en)
{
    write_text("\n  OpenTriplexFCS    /    v0.11    /    Windows x64    /    SIL\n");
    write_text(en?
        "  OFFLINE SOFTWARE-IN-THE-LOOP     No aircraft I/O or flight approval\n"
        "  vx and gh identify synthetic interfaces. No commercial kernel runs.\n\n":
        "  离线软件在环     无航空器输入输出，未获飞行批准\n"
        "  vx 和 gh 是两套合成接口。本程序不会启动商业内核。\n\n");
}
static void explain(bool en)
{
    write_text(en?
        "\n  Read the counterexamples\n"
        "  pre / post      A late commit can be reported but cannot be retracted.\n"
        "  delay/blind     Two clocks freeze together. breach=8, hm=0.\n"
        "  loss-hover      At 2,400 kg there is no exit in this model.\n"
        "  retain0         At 2,100 kg the simulated aircraft holds locally.\n"
        "  locked_coupled  Shared reference drift can look valid. flag=-1.\n"
        "  A match means that the archived result, including failures, recurred.\n":
        "\n  如何解读这些反例\n"
        "  pre / post      提交前可以丢弃，提交后只能报告，不能撤回。\n"
        "  delay/blind     两钟同时停滞，越限标志 breach=8，未报告 hm=0。\n"
        "  loss-hover      2,400 kg 模型失站后没有已知退出方案。\n"
        "  retain0         2,100 kg 模型进入局部保持，未验证着陆。\n"
        "  locked_coupled  全部高度基准共同漂移时，flag=-1 表示未告警。\n"
        "  一致仅表示重现了存档结果，包含漏检和故障后停算。\n");
}
static int run(const Options *o)
{
    size_t total=0,checked=0,failed=0,matched=0;
    for(size_t i=0;i<COUNT(cases);i++)if(chosen(cases+i,o)){
        if(matched%o->total==o->part-1u)total++;
        matched++;
    }
    if(!total){
        fprintf(stderr,"No matching case, suite or part. See cases.csv or --help.\n");
        return 2;
    }
    if(!bind_images(images,COUNT(images))){
        fprintf(stderr,"Cannot validate all ten programs. Re-extract the verified ZIP.\n");
        return 4;
    }
    if(o->csv)puts("id,group,expected_exit,observed_exit,match,summary");
    else say(o->en?"  Running %s  |  %zu calls  |  part %u/%u\n\n":
                    "  正在执行 %s  |  %zu 次调用  |  第 %u/%u 组\n\n",
                    o->name,total,o->part,o->total);
    matched=0;
    int result=0;
    for(size_t i=0;i<COUNT(cases);i++){
        const Trial *t=cases+i;
        if(!chosen(t,o)||matched++%o->total!=o->part-1u)continue;
        if(!invoke_trial(t,&sample)){
            fprintf(stderr,"Incomplete execution or invalid output: %s\n",t->id);
            result=4;break;
        }
        checked++;
        bool ok=sample.exit_code==t->expected_exit&&eq(t->expected,sample.line);
        if(!ok){
            failed++;
            fprintf(stderr,"DIFFERENCE %s\nexpected (%u) %s\nobserved (%u) %s\n",
                t->id,t->expected_exit,t->expected,sample.exit_code,sample.line);
        }
        if(o->csv){
            if(printf("%s,%s,%u,%u,%d,\"%s\"\n",t->id,t->group,t->expected_exit,
                      sample.exit_code,(int)ok,sample.line)<0||fflush(stdout)!=0){
                result=5;break;
            }
        }else if(o->single){
            say("  bin/%ls %s\n\n  Exit %u  |  %s\n  %s\n",
                images[t->image].file,t->arguments,sample.exit_code,ok?"MATCH":"DIFFERENCE",sample.line);
        }else if(ok&&(total<=40||t->demo))compact(t,o->en);
        else if(checked%100==0||checked==total)say("  %zu / %zu\n",checked,total);
    }
    unbind_images();
    if(!o->csv){
        if(!result&&!failed&&!o->single&&eq(o->name,"demo"))explain(o->en);
        say(o->en?"\n  Matched %zu / %zu    Differences %zu    Unfinished %zu\n":
                  "\n  与存档一致 %zu / %zu    差异 %zu    未完成 %zu\n",
                  checked-failed,total,failed,total-checked);
    }
    if(result)return result;
    return failed?3:0;
}
int main(int argc,char **argv)
{
    Options o={.name="demo",.part=1,.total=1};
    if(argc>1){
        if(argc==2&&eq(argv[1],"--help")){usage();return 0;}
        if(!parse(argc,argv,&o)){usage();return 2;}
        if(!o.csv)intro(o.en);
        return run(&o);
    }
    char answer[64];
    int status=0;
    for(;;){
        intro(o.en);
        write_text(o.en?
            "  [1] Quick review, 32 calls     [2] Both APEX fixtures, 185 calls\n"
            "  [3] Checked starts, 110 calls  [4] Tilt regression, 88 calls\n"
            "  [5] Common causes              [6] Restart trials, 528 calls\n"
            "  [L] 中文                       [Q] Exit\n\n  Enter = 1  > ":
            "  [1] 快速演示，32 次调用       [2] 两套 APEX 接口，185 次\n"
            "  [3] 受控启动，110 次           [4] 倾转回归，88 次\n"
            "  [5] 共因与失联试验             [6] 重启试验，528 次\n"
            "  [L] English                    [Q] 退出\n\n  回车默认为 1  > ");
        if(!fgets(answer,sizeof answer,stdin))return status;
        if(answer[0]=='Q'||answer[0]=='q')return status;
        if(answer[0]=='L'||answer[0]=='l'){o.en=!o.en;continue;}
        if(*answer=='\n'||*answer=='\r')*answer='1';
        if(*answer<'1'||*answer>'6')continue;
        const char *groups[]={"demo","rtos","start","tilt","common","restart"};
        o.name=groups[*answer-'1'];
        write_text("\n");
        int rc=run(&o);
        if(rc)status=rc;
        write_text(o.en?"\n  Enter for menu, Q to exit > ":"\n  回车返回菜单，Q 退出 > ");
        if(!fgets(answer,sizeof answer,stdin)||answer[0]=='Q'||answer[0]=='q')return status;
    }
}
