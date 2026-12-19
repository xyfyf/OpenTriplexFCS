/* SPDX-License-Identifier: GPL-3.0-or-later
 * Local, read-only console transport. All child names and argument vectors
 * originate in lab_index.h. No shell, command file, network or SDK required. */
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <bcrypt.h>
#include <wchar.h>
#include <stdio.h>
#include <string.h>
#include <limits.h>
#include "lab.h"

enum { FILES=10, MAX_NAME=4096 };
static HANDLE locks[FILES];
static wchar_t programs[FILES][MAX_NAME], base[MAX_NAME];
static BCRYPT_ALG_HANDLE provider;
static bool bound;

void write_text(const char *s)
{
    HANDLE out=GetStdHandle(STD_OUTPUT_HANDLE);
    DWORD mode=0;
    wchar_t line[4096];
    if(GetConsoleMode(out,&mode)){
        int n=MultiByteToWideChar(CP_UTF8,MB_ERR_INVALID_CHARS,s,-1,line,4096);
        if(n>0){
            DWORD written=0;
            if(WriteConsoleW(out,line,(DWORD)n-1u,&written,NULL))return;
        }
    }
    fputs(s,stdout);
    fflush(stdout);
}
static void release(HANDLE h)
{
    if(h && h!=INVALID_HANDLE_VALUE)CloseHandle(h);
}
static bool digest(HANDLE file,const char *memory,size_t size,char hex[65])
{
    static const char digits[]="0123456789abcdef";
    BCRYPT_HASH_HANDLE hash=NULL;
    unsigned char bytes[32],block[16384];
    if(BCryptCreateHash(provider,&hash,NULL,0,NULL,0,0)!=0)return false;
    bool ok=true;
    if(memory){
        ok=size<=ULONG_MAX && BCryptHashData(hash,(PUCHAR)memory,(ULONG)size,0)==0;
    }else for(;;){
        DWORD got=0;
        if(!ReadFile(file,block,sizeof block,&got,NULL)){ok=false;break;}
        if(!got)break;
        if(BCryptHashData(hash,block,got,0)!=0){ok=false;break;}
    }
    if(ok)ok=BCryptFinishHash(hash,bytes,sizeof bytes,0)==0;
    (void)BCryptDestroyHash(hash);
    if(!ok)return false;
    for(size_t i=0;i<sizeof bytes;i++){
        hex[2*i]=digits[bytes[i]>>4];
        hex[2*i+1]=digits[bytes[i]&15];
    }
    hex[64]=0;
    return true;
}
void unbind_images(void)
{
    bound=false;
    for(unsigned i=0;i<FILES;i++){release(locks[i]);locks[i]=NULL;}
    if(provider)(void)BCryptCloseAlgorithmProvider(provider,0);
    provider=NULL;
}
bool bind_images(const Image *images,size_t n)
{
    if(bound||n!=FILES)return false;
    DWORD used=GetModuleFileNameW(NULL,base,MAX_NAME);
    if(!used||used>=MAX_NAME)return false;
    wchar_t *slash=wcsrchr(base,L'\\');
    if(!slash)return false;
    slash[1]=0;
    if(BCryptOpenAlgorithmProvider(&provider,BCRYPT_SHA256_ALGORITHM,NULL,0)!=0)return false;
    for(unsigned i=0;i<FILES;i++){
        const Image image=images[i];
        int len=swprintf(programs[i],MAX_NAME,L"%lsbin\\%ls",base,image.file);
        if(len<=0||len>=MAX_NAME){unbind_images(); return false;}
        locks[i]=CreateFileW(programs[i],GENERIC_READ,FILE_SHARE_READ,NULL,
                             OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,NULL);
        char actual[65];
        if(locks[i]==INVALID_HANDLE_VALUE||!digest(locks[i],NULL,0,actual)||
           strcmp(actual,image.digest)!=0){
            fprintf(stderr,"Missing or changed bin/%ls\n",image.file);
            unbind_images();
            return false;
        }
    }
    bound=true;
    return true;
}
static bool normalize(Observation *o,DWORD size,bool table)
{
    size_t n=0;
    for(DWORD i=0;i<size;i++){
        unsigned char ch=(unsigned char)o->line[i];
        if(ch=='\r'&&i+1u<size&&o->line[i+1]=='\n')continue;
        if(ch!='\n'&&(ch<32||ch>126||ch=='"'))return false;
        o->line[n++]=(char)ch;
    }
    if(!n||o->line[n-1]!='\n')return false;
    o->line[n]=0;
    if(table){
        char hex[65];
        if(!digest(NULL,o->line,n,hex))return false;
        return snprintf(o->line,sizeof o->line,"SHA256 %s",hex)==71;
    }
    o->line[--n]=0;
    return n>0 && n<2048 && !strchr(o->line,'\n');
}
bool invoke_trial(const Trial *t,Observation *o)
{
    if(!bound||t->image>=FILES)return false;
    const wchar_t *program=programs[t->image];
    wchar_t arguments[512], command[MAX_NAME+520];
    if(!MultiByteToWideChar(CP_UTF8,MB_ERR_INVALID_CHARS,t->arguments,-1,arguments,512))return false;
    int n=swprintf(command,MAX_NAME+520,L"\"%ls\" %ls",program,arguments);
    if(n<0||n>=MAX_NAME+520)return false;
    bool on_stderr=!strcmp(t->group,"height")||!strcmp(t->group,"pad")||
                   !strcmp(t->group,"tilt")||!strcmp(t->group,"explore");
    bool table=!strcmp(t->group,"outages");
    HANDLE input=NULL,output=NULL,read_end=NULL,write_end=NULL;
    PROCESS_INFORMATION child={};
    STARTUPINFOW cfg={};
    SECURITY_ATTRIBUTES sa={sizeof sa,NULL,TRUE};
    DWORD code=0,got=0,size=0,state=WAIT_TIMEOUT;
    ULONGLONG started=0;
    bool ok=false;
    if(!CreatePipe(&read_end,&write_end,&sa,65536)||
       !SetHandleInformation(read_end,HANDLE_FLAG_INHERIT,0))goto end;
    input=CreateFileW(L"NUL",GENERIC_READ,FILE_SHARE_READ|FILE_SHARE_WRITE,
                      &sa,OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,NULL);
    output=CreateFileW(L"NUL",GENERIC_WRITE,FILE_SHARE_READ|FILE_SHARE_WRITE,
                       &sa,OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,NULL);
    if(input==INVALID_HANDLE_VALUE||output==INVALID_HANDLE_VALUE)goto end;
    cfg.cb=sizeof cfg;
    cfg.dwFlags=STARTF_USESTDHANDLES;
    cfg.hStdInput=input;
    cfg.hStdOutput=on_stderr?output:write_end;
    cfg.hStdError=write_end;
    if(!CreateProcessW(program,command,NULL,NULL,TRUE,CREATE_NO_WINDOW,NULL,base,&cfg,&child))goto end;
    release(write_end);
    write_end=NULL;
    /* Fixed programs emit one line or a table below 60 kB. Reject truncated,
     * non-ASCII or unexpected output. Bound even a stalled child. */
    started=GetTickCount64();
    while(state==WAIT_TIMEOUT){
        state=WaitForSingleObject(child.hProcess,6);
        if(GetTickCount64()-started>60000u||state==WAIT_FAILED)goto abort_child;
        for(;;){
            DWORD available=0;
            if(!PeekNamedPipe(read_end,NULL,0,NULL,&available,NULL)){
                if(GetLastError()==ERROR_BROKEN_PIPE)break;
                goto abort_child;
            }
            if(!available)break;
            if(available>=sizeof o->line-size||
               !ReadFile(read_end,o->line+size,available,&got,NULL)||!got)goto abort_child;
            size+=got;
        }
    }
    if(state!=WAIT_OBJECT_0||!GetExitCodeProcess(child.hProcess,&code))goto end;
    o->exit_code=(unsigned)code;
    ok=normalize(o,size,table);
    goto end;
abort_child:
    if(WaitForSingleObject(child.hProcess,0)==WAIT_TIMEOUT){
        (void)TerminateProcess(child.hProcess,9);
        (void)WaitForSingleObject(child.hProcess,1000);
    }
end:
    release(child.hProcess);release(child.hThread);
    release(input);release(output);release(read_end);release(write_end);
    return ok;
}
