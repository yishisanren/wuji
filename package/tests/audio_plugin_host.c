// Host test of the plug-in's input: the real hal/ShengAudioPlugIn.c (audio_plugin_host.sh takes out what reads Mach-O images and thread
// policies) against a played service, a played timer and a clock that is a variable; then the same calls from four real threads.
#include "plugin.inc"

_Thread_local int in_io;
static _Atomic uint64_t now = 19200000ull * 100;                  /* 19.2 MHz */
uint64_t mach_absolute_time(void) {return now;}
static uint8_t control[4096] __attribute__((aligned(4096)));
static int16_t rings[2][SHENG_AUDIO_RING_FRAMES * 2];
static char calls[1 << 20];                                       /* one letter a request: O o output on, off; I i input on, off */
static unsigned called;
static int refuse_input;
kern_return_t IOConnectMapMemory64(io_connect_t c, uint32_t type, int task, mach_vm_address_t *address, mach_vm_size_t *size, uint32_t options)
{
    (void)c; (void)task; (void)size; (void)options;
    *address = type == ShengAudioMemoryControl ? (uintptr_t)control : (uintptr_t)rings[type - 1];
    return 0;
}
kern_return_t IOConnectCallScalarMethod(io_connect_t c, uint32_t selector, const uint64_t *in, uint32_t count, uint64_t *out, uint32_t *outs)
{
    (void)c; (void)in; (void)count; (void)out; (void)outs;
    assert(!in_io && selector < 4 && called < sizeof calls - 1);
    assert(pthread_mutex_trylock(&gLock));                        /* every request is made under the lock: they cannot pass each other */
    calls[called++] = "OoIi"[selector];
    calls[called] = 0;
    return selector == ShengAudioStartInput && refuse_input ? KERN_FAILURE : 0;
}
static struct source timer = {1, 0};
static _Atomic int resumed;
dispatch_source_t dispatch_source_create(int type, uintptr_t handle, uintptr_t mask, void *queue) {(void)type; (void)handle; (void)mask; (void)queue; return &timer;}
void dispatch_source_set_event_handler_f(dispatch_source_t s, void (*f)(void *)) {s->handler = f;}
void dispatch_source_set_timer(dispatch_source_t s, uint64_t start, uint64_t interval, uint64_t leeway) {(void)s; assert(!start && interval == 50 * NSEC_PER_MSEC && leeway < interval);}
void dispatch_resume(dispatch_source_t s) {assert(s->suspended-- == 1); resumed = 1;}
void dispatch_suspend(dispatch_source_t s) {assert(s->suspended++ == 0); resumed = 0;}

static AudioServerPlugInDriverRef driver;
static void pass(unsigned ms) {for (; ms; ms -= 50) {now += 19200 * 50; if (resumed) timer.handler(0);}}
static float io(UInt32 op, UInt32 stream)
{
    static _Thread_local Float32 samples[2048];
    AudioServerPlugInIOCycleInfo info = {0};
    info.mInputTime.mSampleTime = 1000;
    info.mOutputTime.mSampleTime = 200000;
    in_io = 1;
    assert(!(*driver)->DoIOOperation(driver, 2, stream, 1, op, 512, &info, samples, 0));
    in_io = 0;
    return samples[0];
}
static void readInput(void) {(void)io(kAudioServerPlugInIOOperationReadInput, 4);}
static void writeMix(void) {(void)io(kAudioServerPlugInIOOperationWriteMix, 3);}
static void start(void) {assert(!(*driver)->StartIO(driver, 2, 1));}
static void stop(void) {assert(!(*driver)->StopIO(driver, 2, 1));}
static void expect(const char *what, int line)
{
    if (strcmp(calls, what)) {printf("FAILED line %d: requests %s, wanted %s\n", line, calls, what); exit(1);}
    called = 0;
    calls[0] = 0;
}
#define EXPECT(what) expect(what, __LINE__)
static UInt32 get(AudioObjectID o, UInt32 selector, UInt32 scope)
{
    const AudioObjectPropertyAddress a = {selector, scope, 0};
    UInt32 v = 0, n = 0;
    assert(!(*driver)->GetPropertyData(driver, o, 1, &a, 0, 0, sizeof v, &n, &v) && n == sizeof v);
    return v;
}

static _Atomic int over;
static void *timerThread(void *p) {while (!over) {if (resumed) timer.handler(0); usleep(20);} return p;}
static void *clockThread(void *p) {while (!over) {now += 19200 * 20; usleep(10);} return p;}   /* 2 s of it in about 6 ms */
static void *readThread(void *p) {for (unsigned n = 0; !over; ++n) {if (n / 400 % 2) readInput(); usleep(10);} return p;}

int main(void)
{
    ShengAudioControl *c = (ShengAudioControl *)control;
    c->magic = SHENG_AUDIO_MAGIC; c->version = SHENG_AUDIO_VERSION; c->lead_frames = 14400;
    c->ticks_per_frame_q32 = (uint64_t)400 << 32;
    c->in_written = 1256;                                         /* half of what io() reads is there */
    for (unsigned i = 0; i < SHENG_AUDIO_RING_FRAMES; ++i) rings[1][i] = 16384;
    driver = ShengAudio_Create(0, kAudioServerPlugInTypeUUID);
    assert(driver && !(*driver)->Initialize(driver, 0));
    EXPECT("");

    /* playback alone never asks for the input */
    start(); writeMix(); pass(5000); writeMix(); stop(); EXPECT("Ooi");
    /* a read turns it on once, 2 s without one turn it off, playback goes on */
    start(); pass(1000); EXPECT("O");
    readInput(); EXPECT(""); pass(50); EXPECT("I");
    for (unsigned i = 0; i < 100; ++i) {readInput(); pass(50);}
    EXPECT("");
    pass(1900); EXPECT(""); pass(200); EXPECT("i"); pass(5000); EXPECT("");
    readInput(); pass(50); EXPECT("I");
    /* the last user's stop stops both, whatever the timer still does; the next start knows nothing of the last reads */
    stop(); EXPECT("oi"); timer.handler(0); readInput(); timer.handler(0); EXPECT("");
    start(); pass(3000); EXPECT("O"); readInput(); pass(50); EXPECT("I"); stop(); EXPECT("oi");
    /* two users: only the last one's stop counts */
    start(); start(); readInput(); pass(50); stop(); pass(100); EXPECT("OI"); stop(); EXPECT("oi");
    /* a refused start is not asked for again with every tick */
    refuse_input = 1; start(); for (unsigned i = 0; i < 20; ++i) {readInput(); pass(50);} EXPECT("OI"); pass(2100); stop(); refuse_input = 0; called = 0; calls[0] = 0;
    /* what is read: the captured half, then silence */
    assert(io(kAudioServerPlugInIOOperationReadInput, 4) == 0.5f);

    /* the delays: the input scope has the recording's own, every other scope what it had */
    assert(get(2, kAudioDevicePropertyLatency, kAudioObjectPropertyScopeInput) == 480 && get(2, kAudioDevicePropertySafetyOffset, kAudioObjectPropertyScopeInput) == 1920);
    static const UInt32 scopes[] = {kAudioObjectPropertyScopeOutput, kAudioObjectPropertyScopeGlobal, 0};
    for (unsigned i = 0; i < 3; ++i)
        assert(get(2, kAudioDevicePropertyLatency, scopes[i]) == 14400 && get(2, kAudioDevicePropertySafetyOffset, scopes[i]) == 14400 + 960);

    /* four threads at once: the requests stay in pairs */
    pthread_t t[3];
    pthread_create(&t[0], 0, timerThread, 0); pthread_create(&t[1], 0, clockThread, 0); pthread_create(&t[2], 0, readThread, 0);
    for (unsigned i = 0; i < 400; ++i) {start(); usleep(i % 8 ? i * 7 % 3000 : 20000); stop();}
    over = 1;
    for (unsigned i = 0; i < 3; ++i) pthread_join(t[i], 0);
    int out = 0, in = 0;
    unsigned ins = 0, idle = 0;
    for (const char *p = calls; *p; ++p) {
        switch (*p) {
        case 'O': assert(!out && !in); out = 1; break;
        case 'I': assert(out && !in); in = 1; ++ins; break;
        case 'i': assert(in || p[-1] == 'o'); idle += out; in = 0; break;
        case 'o': assert(out && p[1] == 'i'); out = 0; break;
        }
    }
    assert(!out && !in && ins > 50 && idle > 5);
    printf("audio_plugin_host: passed (threads: %u input starts, %u stops while the output ran on)\n", ins, idle);
    return 0;
}
