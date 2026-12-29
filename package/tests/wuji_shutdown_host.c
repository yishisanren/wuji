// SPDX-License-Identifier: MIT
// power.inc contains the actual syscall, timers, mirror locking and firmware dispatch.
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <setjmp.h>
#include <string.h>
#include <errno.h>
#include <sys/wait.h>
#include <unistd.h>
enum { kPEHaltCPU, kPEUPSDelayHaltCPU, kPERestartCPU, kPEPanicRestartCPU, kPEPanicRestartCPUNoCallouts, kPEPanicSync,
       kPEPagingOff, kPEPanicBegin, kPEPanicEnd, kPEPanicDiagnosticsDone, kPEPanicDiagnosticsInProgress };
#include "BootPower.h"
#define DEVELOPMENT 1
#define CONFIG_MACF 1
#define RB_HALT 8
#define RB_UPSDELAY 512
#define RB_QUICK 1024
#define RB_NOSYNC 4
#define RB_PANIC 2048
#define kPanicStringMaxLen 256
#define NSEC_PER_MSEC 1000000ULL
#define NSEC_PER_SEC 1000000000ULL
#define USER_ADDR_NULL NULL
#define __unused
#define THREAD_NULL NULL
#define THREAD_CONTINUE_NULL 0
#define KERN_SUCCESS 0
#define TRUE 1
#define FALSE 0
#define MIN(a,b) ((a)<(b)?(a):(b))
#define AUDIT_ARG(a,b) ((void)0)
#define OSIncrementAtomic(p) ((*(p))++)
#define OSBitOrAtomic(a,b) ((void)0)
#define os_atomic_load(p,o) __atomic_load_n(p,__ATOMIC_ACQUIRE)
#define os_atomic_store(p,v,o) __atomic_store_n(p,v,__ATOMIC_RELEASE)
#define os_atomic_cmpxchg(p,a,b,o) __sync_bool_compare_and_swap(p,a,b)
#define os_atomic_xchg(p,v,o) __atomic_exchange_n(p,v,__ATOMIC_ACQ_REL)
#define kalloc_data(n,f) calloc(1,n)
#define kfree_data(p,n) free(p)
#define copyinstr(p,b,n,g) 1
#define proc_getpid(p) 1
#define suser(c,a) denied
#define mac_system_check_reboot(c,opt) mac_denied
#define printf(...) note(__VA_ARGS__)
#define IOLog(...) note(__VA_ARGS__)
#define WUJI_LOG(...) note(__VA_ARGS__)
#define note(...) do {snprintf(lines+strlen(lines),sizeof(lines)-strlen(lines),__VA_ARGS__);} while (0)
typedef int wait_result_t, SInt32, boolean_t;
typedef void *thread_t, *thread_call_param_t, *thread_call_t;
struct proc { char *p_name; };
struct reboot_args { int opt; char *msg; };
static jmp_buf env;
enum { HELD=1, OFF, RESET2, RESET, WAIT, NATIVE, END, PANIC };
static uint64_t clock_ns=200*NSEC_PER_SEC, stopped, due, reached;
static int denied, mac_denied, hold=1, boot=900, fail_worker, no_timer, no_off, no_warm, off_ret, warm_ret, reset_ret;
static int cell_ms, sync_ms, data_ms, log_ms, disk_ms, sync_bad, data_bad, log_bad, disk_bad, changed;
static unsigned wdt_stopped;
static void real_stop(void);
static int guard, late_reset;
void wuji_autoreset_note_reboot(void);
volatile int wuji_console_frozen;
thread_t volatile wuji_console_owner;
#define current_thread() NULL
static int frozen, pending, wuji_reboot_held, wuji_log_on=1, wuji_log_lock;
static char trace[256], lines[4096], saved[4096];
static struct { int errors, final; } wuji_log_hdr;
static volatile uint32_t boot_log_rounds;
static void (*timer_fn)(void *,void *);
static void *timer_arg;
static void event(char c) { size_t n=strlen(trace); if(n>=sizeof(trace)-2) abort(); trace[n]=c; }
static void __attribute__((noreturn)) finish(int what) {longjmp(env,what);}
static void advance(int ms) {
    uint64_t end=clock_ns+(uint64_t)ms*NSEC_PER_MSEC;
    if (due && due<=end) { clock_ns=due; due=0; timer_fn(NULL,timer_arg); }
    clock_ns=end;
}
/* Drive the real root-domain owner at deterministic points in the syscall. */
static uint32_t gWillShutdown;
static int let_go, try_sleep, stolen, waiting;
void wuji_sleep_disown(void);
static void IOSleep(unsigned ms) {
    advance(ms);
    if (!gWillShutdown) abort();
    waiting += ms;
    if (let_go && waiting >= let_go) { event('u'); wuji_sleep_disown(); }
}
#include "ownership.inc"
static int has_drivers, disk_busy_ms;
static int sleep_hook(int event, uint32_t round) {
    if (event==5) return has_drivers;
    if (event!=4) abort();
    while (waiting<disk_busy_ms) IOSleep(5);

    return 1;
}
int (*wuji_sleep_pm_hook)(int, uint32_t);
static thread_call_t thread_call_allocate(void (*fn)(void*,void*),void *a) {timer_fn=fn; return no_timer?NULL:&due;}
static int thread_call_enter1_delayed(thread_call_t t,void *a,uint64_t when) {timer_arg=a;due=when;return 0;}
static int thread_call_cancel(thread_call_t t) {int r=!!due;due=0;return r;}
static void clock_interval_to_deadline(unsigned ms, uint64_t unit, uint64_t *end){*end=clock_ns+ms*unit;}
static uint64_t mach_absolute_time(void){return clock_ns;}
static void absolutetime_to_nanoseconds(uint64_t t,uint64_t *v){*v=t;}
static void delay(int us){advance(us/1000);}
#define assert_wait_timeout(a,b,t,u) pending=(t)
#define assert_wait(a,b) pending=0
static void thread_block(int c){if(!pending)finish(HELD); advance(pending); if(clock_ns>225*NSEC_PER_SEC)finish(END);}
static void thread_deallocate(void *t){}
static int kernel_thread_start(void (*f)(void*,int),void *a,thread_t *t){return fail_worker;}
static int PE_parse_boot_argn(char *name,int *v,size_t size){*v=strstr(name,"hold")?hold:boot;return 1;}
static void IOPMRootDomainWillShutdown(void);
static int reboot_kernel(int opt,char *msg){if(!(opt&RB_PANIC))IOPMRootDomainWillShutdown();finish((opt&RB_PANIC)?PANIC:NATIVE);}
static void wuji_reboot_replay(void){event('p');}
static void wuji_torch_restart(void){}
static void wuji_audio_quiesce(void){if(try_sleep)stolen=wuji_sleep_own();event('a');}
static void boot_reset_watchdog_stop(void);
static void wuji_cell_reset(void){
    event('c');
    if(guard)boot_reset_watchdog_stop();
    if(guard || late_reset)wuji_autoreset_note_reboot();
    advance(cell_ms);
}
static void boot_reset_watchdog_stop(void){real_stop();if(!stopped){event('s');stopped=clock_ns;}}
static int boot_reset_watchdog(uint32_t u,char *t,unsigned n){return 0;}
static int wuji_sync_volumes(void){event('v');advance(sync_ms);return sync_bad;}
static int wuji_data_disk_sync(void){event('d');advance(data_ms);return data_bad;}
static int wuji_data_disk_changed(void){return changed;}
static int platform_halt_restart(unsigned);
static int wuji_ufs_sleep_quiesce(uint32_t ms){
    event('q'); if(ms>3000)abort(); advance(disk_ms); frozen=!disk_bad;
    return disk_bad;
}
static uint64_t psci(uint64_t fid,uint64_t a) {
    if(fid==0x84000000)return 0x10001;
    if(fid==0x8400000a) {
        if(a==BootPowerOff){event('f');return no_off?0xffffffffULL:0;}
        return no_warm?0xffffffffULL:0;
    }
    if(!reached) reached=clock_ns;
    if(fid==BootPowerOff){event('O');if(!off_ret)finish(OFF);return off_ret==2?0:0xffffffffULL;}
    if(fid==0xc4000012){event('W');if(!warm_ret)finish(RESET2);return 0xffffffffULL;}
    if(fid==BootPowerReset){event('R');if(!reset_ret)finish(RESET);return 0xffffffffULL;}
    abort();
}
static uint64_t wuji_psci(uint64_t f,uint64_t a,uint64_t b){return psci(f,a);}
static void wuji_log_start(void){}
static uint64_t wuji_log_seq(void){return 0;}
static void wuji_ufs_stall_text(char *t,size_t n){}
static void lck_mtx_lock(int *l){if(frozen || *l)abort();*l=1;}
static int lck_mtx_try_lock(int *l){lck_mtx_lock(l);return 1;}
static void lck_mtx_unlock(int *l){*l=0;}
static bool wuji_cmd_trylock(void){if(frozen)abort();return true;}
static void wuji_cmd_unlock(void){}
static void wuji_log_flush_body(int final){
    if(frozen)abort();
    event(final?'l':'b'); advance(log_ms); wuji_log_hdr.final=final;wuji_log_hdr.errors+=log_bad;
    strcpy(saved,lines);
}
static uint32_t gSleepOrShutdownPending, notifications;
#define OSCompareAndSwap(old,new,p) os_atomic_cmpxchg(p,old,new,acq_rel)
#include "normal.inc"
#include "power.inc"
static int ask(int flags) {
    int r=setjmp(env); if(r)return r;
    struct proc p={"launchd"}; struct reboot_args a={flags,NULL};
    return -reboot(&p,&a,NULL);
}
static int tick(void){int r=setjmp(env);if(r)return r;wuji_autoreset_thread(NULL,0);return 0;}
static int run(int flags){int r=ask(flags);return r==HELD?tick():r;}
static int platform(int type){int r=setjmp(env);return r?r:platform_halt_restart(type);}
#define check(x) do {if(!(x)){fprintf(stderr,"FAIL %-20s line %d %s trace=%s\n",name,__LINE__,#x,trace);return 1;}}while(0)
#define test(label) if(!strcmp(name,label))
static int one(const char *name){
    wuji_autoreset_secs=900; platform_off_available=platform_reset_available=1;
    if(!strncmp(name,"prepare-",8)){
        wuji_sleep_pm_hook=sleep_hook; has_drivers=1;
        check(wuji_sleep_own());
        if(!strcmp(name,"prepare-files")) disk_busy_ms=5200;
        if(!strcmp(name,"prepare-disk")) disk_busy_ms=3000;
        if(!strcmp(name,"prepare-last")) disk_busy_ms=300;
        if(!strcmp(name,"prepare-resuming")) wuji_sleep_disown();
        sync_ms=1100;data_ms=300;log_ms=220;disk_ms=2000;
        off_ret=1;
        check(run(RB_HALT)==RESET2);
        check(gWillShutdown && !strpbrk(trace,"ac") && strstr(trace,"vd") && strstr(trace,"lqOW"));
        check(waiting==disk_busy_ms && reached-200*NSEC_PER_SEC < 13500*NSEC_PER_MSEC && frozen);
        return 0;
    }
    test("restart-busy"){wuji_sleep_pm_hook=sleep_hook;has_drivers=1;check(wuji_sleep_own());check(run(0)==RESET2);check(gWillShutdown&&!strpbrk(trace,"ac"));}
    test("sleep-stop"){check(wuji_sleep_own());let_go=300;check(run(RB_HALT)==OFF);check(strstr(trace,"u")&&strchr(trace,'u')<strchr(trace,'a')&&waiting==300);}
    test("wake-disk"){check(wuji_sleep_own());let_go=700;check(run(RB_UPSDELAY)==OFF);check(waiting==700&&strchr(trace,'u')&&strchr(trace,'u')<strchr(trace,'d')&&strchr(trace,'u')<strchr(trace,'q'));}
    test("halt-sleep"){try_sleep=1;check(run(RB_HALT)==OFF);check(gWillShutdown&&!stolen&&!wuji_sleep_own());}
    test("sleep-stuck"){check(wuji_sleep_own());check(run(RB_HALT)==RESET2);check(waiting>0&&waiting<13500&&stopped&&!strpbrk(trace,"acvdlqO"));}
    test("shutdown"){check(run(RB_HALT)==OFF);check(strstr(trace,"vd")&&strstr(trace,"lqO")&&frozen&&stopped);check(strchr(trace,'a')&&strchr(trace,'c'));check(reached-stopped<5*NSEC_PER_SEC);}
    test("restart"){check(run(0)==RESET2);check(!strchr(trace,'O')&&!strchr(trace,'v'));check(reached-stopped>=5*NSEC_PER_SEC);check(strstr(saved,"end of log"));}
    test("cancel"){check(tick()==END);check(!trace[0]);clock_ns=200*NSEC_PER_SEC;check(run(0)==RESET2);}
    test("mac-denied"){mac_denied=EPERM;check(ask(RB_HALT)==-EPERM);check(!trace[0]);mac_denied=0;check(run(0)==RESET2);}
    test("auth"){denied=EPERM;check(ask(RB_HALT)==-EPERM);check(!trace[0]);}
    test("panic"){denied=EPERM;check(ask(RB_HALT|RB_PANIC)==PANIC);check(!trace[0]);}
    test("ups"){check(run(RB_UPSDELAY|RB_QUICK)==OFF);check(strstr(trace,"vd"));}
    test("nosync"){check(run(RB_HALT|RB_QUICK|RB_NOSYNC)==OFF);check(!strchr(trace,'v')&&strchr(trace,'d'));}
    test("quick"){check(run(RB_QUICK|RB_NOSYNC)==RESET2);}
    test("serial-first"){wuji_autoreset_note_reboot();advance(2000);check(ask(RB_HALT)==HELD);check(tick()==RESET2);check(!strchr(trace,'O')&&!strchr(trace,'v'));}
    test("halt-first"){check(run(RB_HALT)==OFF);wuji_autoreset_note_reboot();check(tick()==END);check(!strchr(trace,'W'));}
    test("timeout"){wuji_autoreset_secs=1;check(tick()==RESET2);check(strstr(saved,"timeout"));check(ask(RB_HALT)==HELD);}
    test("snapshot"){wuji_snapshot_taken=1;check(tick()==RESET2);check(strstr(saved,"crash-loop"));}
    test("unsupported-hook"){wuji_sleep_pm_hook=sleep_hook;no_off=1;check(run(RB_HALT)==RESET2);check(strstr(saved,"SYSTEM_OFF unsupported, reset") && strstr(trace,"vdslqW"));}
    test("unsupported"){no_off=1;check(run(RB_HALT)==RESET2);check(strstr(saved,"unsupported"));check(!strchr(trace,'q')&&!strchr(trace,'O'));}
    test("off-return"){off_ret=1;check(run(RB_HALT)==RESET2);check(strstr(trace,"qOW")&&strstr(lines,"returned"));check(strchr(trace,'l')==strrchr(trace,'l'));}
    test("off-zero"){off_ret=2;no_warm=1;check(run(RB_HALT)==RESET);check(strstr(trace,"qOR"));}
    test("all-return"){off_ret=warm_ret=reset_ret=1;check(run(RB_HALT)==WAIT);check(strstr(trace,"OWR")&&stopped&&wdt_stopped);}
    test("platform-halt"){off_ret=1;check(platform(kPEHaltCPU)==RESET2);check(stopped&&strstr(trace,"OW"));}
    test("platform-ups"){no_off=1;platform_off_available=0;check(platform(kPEUPSDelayHaltCPU)==RESET2);check(stopped&&!strchr(trace,'O'));}
    test("platform-notice"){check(platform(kPEPagingOff)==0);check(!trace[0]);check(platform(kPEPanicRestartCPU)==RESET);check(!stopped);}
    test("vfs-fail"){sync_bad=EIO;check(run(RB_HALT)==RESET2);check(strchr(trace,'v')&&!strchr(trace,'O')&&!strchr(trace,'q'));}
    test("data-fail"){data_bad=EIO;check(run(RB_HALT|RB_NOSYNC)==RESET2);check(strchr(trace,'d')&&!strchr(trace,'O'));}
    test("log-fail"){log_bad=1;check(run(RB_HALT)==RESET2);check(strchr(trace,'l')&&!strchr(trace,'q')&&!strchr(trace,'O'));}
    test("disk-fail"){disk_bad=EIO;check(run(RB_HALT)==RESET2);check(strchr(trace,'q')&&!strchr(trace,'O'));}
    test("write-race"){changed=1;check(run(RB_HALT)==RESET2);check(strchr(trace,'q')&&!strchr(trace,'O'));}
    test("guard-late"){guard=1;cell_ms=10000;sync_ms=4000;data_ms=500;log_ms=1500;disk_ms=2999;
        check(run(RB_HALT)==RESET2);check(reached-stopped<=14*NSEC_PER_SEC&&!strchr(trace,'O'));}
    test("serial-late"){late_reset=1;check(run(RB_HALT)==OFF);check(strstr(trace,"vdslqO")&&!wuji_reboot_asked_ns);}
    test("snapshot-late"){check(run(RB_HALT)==OFF);wuji_snapshot();check(!wuji_console_frozen&&!wuji_snapshot_taken);}
    test("snapshot-first"){wuji_snapshot();check(ask(RB_HALT)==HELD);check(tick()==RESET2&&!strchr(trace,'O'));}
    test("platform-late"){check(run(RB_HALT)==OFF);check(platform(kPERestartCPU)==WAIT);check(!strchr(trace,'R')&&!strchr(trace,'W'));}
    test("clock"){cell_ms=10000;sync_ms=1000;data_ms=500;log_ms=1000;disk_ms=950;check(run(RB_HALT)==OFF);check(stopped&&reached-stopped<=14*NSEC_PER_SEC);check(reached<stopped+20*NSEC_PER_SEC);}
    test("sync-late"){sync_ms=30000;check(run(RB_HALT)==RESET2);check(strstr(lines,"timeout")&&!strchr(trace,'O'));}
    test("log-late"){log_ms=30000;check(run(RB_HALT)==RESET2);check(reached-stopped<=2*NSEC_PER_SEC&&!strchr(trace,'O'));}
    test("disk-late"){disk_ms=30000;check(run(RB_HALT)==RESET2);check(reached-stopped<=14*NSEC_PER_SEC&&!strchr(trace,'O'));}
    test("no-worker"){fail_worker=1;wuji_autoreset_start();check(ask(RB_HALT)==OFF);}
    test("no-timer"){no_timer=1;check(run(RB_HALT)==RESET2);check(!strchr(trace,'O'));}
    test("diagnostic"){wuji_autoreset_secs=0;check(ask(RB_HALT)==HELD);check(!strchr(trace,'O'));}
    if(!strncmp(name,"notify-",7)){
        wuji_sleep_pm_hook=sleep_hook;
        if(!strcmp(name,"notify-direct")){
            hold=0;
            check(ask(0)==NATIVE);
            check(notifications==1 && gSleepOrShutdownPending==1);
        } else if(!strcmp(name,"notify-halt")) {check(run(RB_HALT)==OFF);}
        else if(!strcmp(name,"notify-restart")) {check(run(0)==RESET2);}
        else if(!strcmp(name,"notify-auto")) {wuji_autoreset_secs=1;check(tick()==RESET2);}
        else {wuji_sleep_pm_hook=NULL;}
        check(!wuji_sleep_pm_hook || gWillShutdown);
        IOPMRootDomainWillShutdown();
        IOPMRootDomainWillShutdown();
        check(gWillShutdown && notifications==1 && gSleepOrShutdownPending==1);
    }
    test("native"){hold=0;check(ask(RB_HALT)==NATIVE);check(!stopped);}
    test("final"){wuji_log_flush_final();wuji_log_flush(FALSE);wuji_log_flush_emergency();check(!strcmp(trace,"l"));}
    return 0;
}
int main(void){
    char tests[]="notify-direct notify-halt notify-restart notify-auto notify-plain prepare-before prepare-half prepare-files prepare-disk prepare-last prepare-resuming restart-busy sleep-stop wake-disk halt-sleep sleep-stuck shutdown restart cancel mac-denied auth panic ups nosync quick serial-first halt-first timeout snapshot unsupported-hook unsupported off-return off-zero all-return platform-halt platform-ups platform-notice vfs-fail data-fail log-fail disk-fail write-race guard-late serial-late snapshot-late snapshot-first platform-late clock sync-late log-late disk-late no-worker no-timer diagnostic native final";
    int failed=0,n=0;
    for(char *name=strtok(tests," ");name;name=strtok(NULL," ")){
        pid_t child=fork(); if(child<0)return 2;
        if(!child){alarm(2);_exit(one(name));}
        int status;waitpid(child,&status,0);n++;
        if(status){failed++;if(WIFSIGNALED(status))fprintf(stderr,"SIGNAL %s %d\n",name,WTERMSIG(status));}
        else fprintf(stdout,"PASS %s\n",name);
    }
    fprintf(stdout,"%d tests, %d failed\n",n,failed);
    return !!failed;
}
