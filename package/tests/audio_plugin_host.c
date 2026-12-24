// Host test of the plug-in's input and of the external display's device: the real hal/ShengAudioPlugIn.c (audio_plugin_host.sh takes out what reads
// Mach-O images and thread policies) against a played service, played timers and a clock that is a variable; then the same calls from real threads.
//   t               the test
//   t dump KERNEL   what the built-in objects say to everything, and what IO on them leaves: KERNEL 0 a service that refuses the display's memory,
//                   1 one that has it, 2 with a display on. OLD_PLUGIN: only this, of the plug-in before the display's sound
#include "plugin.inc"

_Thread_local int in_io, held;
static _Atomic uint64_t now = 19200000ull * 100;                  /* 19.2 MHz */
uint64_t mach_absolute_time(void) {return now;}
static uint8_t control[4096] __attribute__((aligned(4096)));
static int16_t rings[2][SHENG_AUDIO_RING_FRAMES * 2];
static char calls[1 << 20];                                       /* one letter a request: O o output on, off; I i input on, off */
static unsigned called;
static int refuse_input;
static int knows;                                                 /* the service knows of the display's sound; 2: but its page is another version's; 3: it has the page, but no ring;
                                                                     4, 5: its page, its ring is too short; 6: as 1, but its page does not say whether the ring is open */
static uint8_t page[4096] __attribute__((aligned(4096)));
static uint32_t display_ring[SHENG_AUDIO_RING_FRAMES];
static unsigned maps[8], unmaps[8];
static int shorter = -1;                                          /* a memory of the built-in device that is a byte too short */
static int refuse_display;
static unsigned closes;
void IOServiceClose(io_connect_t c) {assert(c); ++closes;}
kern_return_t IOConnectMapMemory64(io_connect_t c, uint32_t type, int task, mach_vm_address_t *address, mach_vm_size_t *size, uint32_t options)
{
    static const mach_vm_size_t sizes[] = {4096, 65536 * 4, 65536 * 2, 4096, 65536 * 4};       /* WujiAudio.cpp's */
    (void)c; (void)task; (void)options;
    ++maps[type & 7];
    if (type > 4) return KERN_FAILURE;
    *size = type == 3 && knows == 4 ? sizeof(ShengAudioDisplay) - 1 : !type && !shorter ? SHENG_AUDIO_TRACE_OFFSET + sizeof(ShengAudioTrace) - 1 : sizes[type] - ((type == 4 && knows == 5) || (int)type == shorter);
    if (type > ShengAudioMemoryInput) {
        if (!knows || (knows == 3 && type == 4)) return KERN_FAILURE;
        *address = type == 3 ? (uintptr_t)page : (uintptr_t)display_ring;
        return 0;
    }
    *address = type == ShengAudioMemoryControl ? (uintptr_t)control : (uintptr_t)rings[type - 1];
    return 0;
}
kern_return_t IOConnectUnmapMemory64(io_connect_t c, uint32_t type, int task, mach_vm_address_t address)
{
    (void)c; (void)task;
    assert(type < 5 && unmaps[type]++ < maps[type] && address == (type == 3 ? (uintptr_t)page : type == 4 ? (uintptr_t)display_ring : type ? (uintptr_t)rings[type - 1] : (uintptr_t)control));
    return 0;
}
kern_return_t IOConnectCallScalarMethod(io_connect_t c, uint32_t selector, const uint64_t *in, uint32_t count, uint64_t *out, uint32_t *outs)
{
    (void)c; (void)in; (void)count; (void)out; (void)outs;
    assert(!in_io && (selector < 4 || (knows && (selector == 5 || selector == 6))) && called < sizeof calls - 1);
    assert(pthread_mutex_trylock(&gLock));                        /* every request is made under the lock: they cannot pass each other */
    calls[called++] = "OoIi?Dd"[selector];
    calls[called] = 0;
    if (selector == 5 && refuse_display) return KERN_FAILURE;
    return selector == ShengAudioStartInput && refuse_input ? KERN_FAILURE : 0;
}
static struct source timers[2] = {{1, 0, 0}, {1, 0, 0}}, *input, *display;
static unsigned sources;
static _Atomic int resumed;                                       /* the input's */
dispatch_source_t dispatch_source_create(int type, uintptr_t handle, uintptr_t mask, void *queue) {(void)type; (void)handle; (void)mask; (void)queue; assert(sources < 2); return &timers[sources++];}
void dispatch_source_set_event_handler_f(dispatch_source_t s, void (*f)(void *)) {s->handler = f;}
void dispatch_source_set_timer(dispatch_source_t s, uint64_t start, uint64_t interval, uint64_t leeway) {assert(!start && leeway < interval && (interval == 50 * NSEC_PER_MSEC || interval == 500 * NSEC_PER_MSEC)); s->interval = interval; *(interval > 50 * NSEC_PER_MSEC ? &display : &input) = s;}
void dispatch_resume(dispatch_source_t s) {assert(s->suspended-- == 1); if (s == input) resumed = 1;}
void dispatch_suspend(dispatch_source_t s) {assert(s->suspended++ == 0 && s == input); resumed = 0;}

static AudioServerPlugInDriverRef driver;
static void pass(unsigned ms) {for (; ms; ms -= 50) {now += 19200 * 50; if (resumed) input->handler(0);}}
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
static void *timerThread(void *p) {while (!over) {if (resumed) input->handler(0); usleep(20);} return p;}
static void *clockThread(void *p) {while (!over) {now += 19200 * 20; usleep(10);} return p;}   /* 2 s of it in about 6 ms */
static void *readThread(void *p) {for (unsigned n = 0; !over; ++n) {if (n / 400 % 2) readInput(); usleep(10);} return p;}

/* ---- the external display ---- */
static ShengAudioDisplay *const dp = (ShengAudioDisplay *)page;
static char told[256];                                            /* who was said to have changed; L: the plug-in's lists */
static UInt32 devices(AudioObjectID *list, UInt32 selector, UInt32 room)
{
    const AudioObjectPropertyAddress a = {selector, kAudioObjectPropertyScopeGlobal, 0};
    UInt32 n = 0;
    assert(!(*driver)->GetPropertyData(driver, 1, 1, &a, 0, 0, room, &n, list) && n <= room);
    return n / 4;
}
static OSStatus changed(const void *h, AudioObjectID o, UInt32 n, const AudioObjectPropertyAddress *a)
{
    AudioObjectID list[4];
    (void)h;
    assert(!held && !in_io && n == 2);                             /* it may ask at once */
    if (o == 1) {
        assert(a[0].mSelector == kAudioPlugInPropertyDeviceList && a[1].mSelector == kAudioObjectPropertyOwnedObjects);
        (void)devices(list, kAudioPlugInPropertyDeviceList, sizeof list);
        strcat(told, "L");
    } else sprintf(told + strlen(told), "%u ", o);
    return 0;
}
static const AudioServerPlugInHostInterface host = {changed};
static void setUp(void)
{
    ShengAudioControl *c = (ShengAudioControl *)control;
    c->magic = SHENG_AUDIO_MAGIC; c->version = SHENG_AUDIO_VERSION; c->lead_frames = 14400;
    c->ticks_per_frame_q32 = (uint64_t)400 << 32;
    c->in_written = 1256;                                         /* half of what io() reads is there */
    for (unsigned i = 0; i < SHENG_AUDIO_RING_FRAMES; ++i) rings[1][i] = 16384;
#ifndef OLD_PLUGIN
    dp->ring = knows == 6 ? 0 : ShengAudioRingOpen;
#endif
    dp->magic = SHENG_AUDIO_DISPLAY_MAGIC; dp->version = SHENG_AUDIO_DISPLAY_VERSION + (knows == 2); dp->ring_frames = SHENG_AUDIO_RING_FRAMES; dp->lead_frames = SHENG_AUDIO_DISPLAY_LEAD;
    driver = ShengAudio_Create(0, kAudioServerPlugInTypeUUID);
}
/* The service writes while the plug-in reads; what is read half is thrown away. */
__attribute__((no_sanitize("thread"))) static void monitor(UInt32 plug, UInt32 uid, const char *name)
{
    __atomic_add_fetch(&dp->seq, 1, __ATOMIC_SEQ_CST);
    dp->plug = plug; dp->uid = uid;
    for (unsigned i = 0; i < sizeof dp->name; ++i) dp->name[i] = i < strlen(name) ? name[i] : 0;
    __atomic_add_fetch(&dp->seq, 1, __ATOMIC_SEQ_CST);
}
static int isText(UInt32 s)
{
    static const UInt32 texts[] = {kAudioObjectPropertyName, kAudioObjectPropertyManufacturer, kAudioDevicePropertyDeviceUID, kAudioDevicePropertyModelUID, kAudioObjectPropertyModelName,
        kAudioObjectPropertySerialNumber, kAudioObjectPropertyFirmwareVersion, kAudioObjectPropertyElementName, kAudioDevicePropertyConfigurationApplication, kAudioPlugInPropertyResourceBundle};
    for (unsigned i = 0; i < sizeof texts / 4; ++i) if (texts[i] == s) return 1;
    return 0;
}
static void ask(AudioObjectID o, UInt32 s, UInt32 scope)
{
    static const UInt32 rooms[] = {0, 2, 4, 8, 16, 1024};
    const AudioObjectPropertyAddress a = {s, scope, 0};
    CFStringRef uid = CFSTR("ShengAudioDevice"), other = CFSTR("another");
    Boolean settable = 9;
    UInt32 size = 0;
    const int has = (*driver)->HasProperty(driver, o, 1, &a), can = (*driver)->IsPropertySettable(driver, o, 1, &a, &settable);
    const int sized = (*driver)->GetPropertyDataSize(driver, o, 1, &a, 0, 0, &size);
    printf("%u %u %x: %d %d %d %d %u", o, s, scope, has, can, settable, sized, size);
    for (unsigned i = 0; i < 6 * 3; ++i) {
        uint8_t data[1024];
        UInt32 n = 0;
        memset(data, 0x3f, sizeof data);                          /* 0.747 as a Float32: what the conversions are given */
        const OSStatus r = (*driver)->GetPropertyData(driver, o, 1, &a, i < 6 ? 0 : 8, i < 6 ? 0 : i < 12 ? &uid : &other, rooms[i % 6], &n, data);
        printf(" | %d %u ", r, n);
        if (!r && isText(s)) printf("%s", *(char **)data); else for (unsigned k = 0; k < (r ? 0 : n); ++k) printf("%02x", data[k]);
        for (unsigned k = r ? 0 : n; k < sizeof data; ++k) if (data[k] != 0x3f) {printf(" beyond"); break;}
    }
    puts("");
}
static int dump(int kernel)
{
    static const UInt32 scopes[] = {kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyScopeInput, kAudioObjectPropertyScopeOutput}, more[] = {'accs', 'auto', 'taps', 'none'};
    knows = kernel > 0;
    assert(!(*driver)->Initialize(driver, &host));
    if (kernel == 2) {monitor(3, 0x1234, "MON"); display->handler(0);}
    for (unsigned round = 0; round < 3; ++round) {                /* at rest, while it runs with another volume, and after it */
        const Float32 v = 0.3f;
        const AudioObjectPropertyAddress volume = {kAudioLevelControlPropertyScalarValue, kAudioObjectPropertyScopeGlobal, 0};
        if (round == 1) {start(); printf("volume %d\n", (*driver)->SetPropertyData(driver, 5, 1, &volume, 0, 0, 4, &v)); writeMix(); readInput(); pass(200); writeMix();}
        if (round == 2) stop();
        for (AudioObjectID o = 0; o < 7; ++o) {
            if (kernel == 2 && o == 1) continue;                  /* the lists are longer then */
            for (unsigned s = 0; s < 4; ++s) for (unsigned i = 0; i < 3; ++i) ask(o, more[s], scopes[i]);
            for (UInt32 s = 1000; s < 1000 + kConstants; ++s) for (unsigned i = 0; i < 3; ++i) ask(o, s, scopes[i]);
        }
        Float64 sample; UInt64 at, seed; Boolean will[2];
        assert(!(*driver)->GetZeroTimeStamp(driver, 2, 1, &sample, &at, &seed));
        printf("stamp %f %lu %lu\n", sample, at, seed);
        for (UInt32 op = 1000; op < 1000 + kConstants; ++op) if (!(*driver)->WillDoIOOperation(driver, 2, 1, op, &will[0], &will[1]) && will[0]) printf("does %u %d\n", op, will[1]);
        printf("IO on none: %d %d\n", (*driver)->StartIO(driver, 3, 1), (*driver)->StopIO(driver, 4, 1));
    }
    printf("calls %s\n", calls);
    for (unsigned i = 0; i < sizeof control; i += 4) if (((UInt32 *)control)[i / 4]) printf("control %u: %x\n", i, ((UInt32 *)control)[i / 4]);
    for (unsigned i = 0; i < 2 * SHENG_AUDIO_RING_FRAMES; ++i) if (rings[0][i]) printf("out %u: %d\n", i, rings[0][i]);
    return 0;
}

#ifndef OLD_PLUGIN
static AudioObjectID there(void)                                  /* the display's device, in both lists */
{
    AudioObjectID a[4] = {0}, b[4] = {0};
    const UInt32 n = devices(a, kAudioPlugInPropertyDeviceList, sizeof a);
    assert(n == devices(b, kAudioObjectPropertyOwnedObjects, sizeof b) && !memcmp(a, b, sizeof a) && n >= 1 && n <= 2 && a[0] == 2);
    assert(devices(b, kAudioPlugInPropertyDeviceList, 4) == 1 && devices(b, kAudioPlugInPropertyDeviceList, 7) == 1 && devices(b, kAudioPlugInPropertyDeviceList, 3) == 0);
    return n == 2 ? a[1] : 0;
}
static const char *text(AudioObjectID o, UInt32 s)
{
    const AudioObjectPropertyAddress a = {s, kAudioObjectPropertyScopeGlobal, 0};
    const char *v = 0; UInt32 n = 0;
    assert(!(*driver)->GetPropertyData(driver, o, 1, &a, 0, 0, 8, &n, &v) && n == 8);
    return v;
}
static OSStatus asked(AudioObjectID o, UInt32 s)
{
    const AudioObjectPropertyAddress a = {s, kAudioObjectPropertyScopeGlobal, 0};
    uint8_t data[1024]; UInt32 n = 0;
    return (*driver)->GetPropertyData(driver, o, 1, &a, 0, 0, sizeof data, &n, data);
}
static AudioObjectID byUid(const char *uid)
{
    const AudioObjectPropertyAddress a = {kAudioPlugInPropertyTranslateUIDToDevice, kAudioObjectPropertyScopeGlobal, 0};
    CFStringRef q = uid; UInt32 v = 9, n = 0;
    assert(!(*driver)->GetPropertyData(driver, 1, 1, &a, 8, &q, 4, &n, &v) && n == 4);
    return v;
}
static UInt32 list(AudioObjectID o, UInt32 s, UInt32 scope, AudioObjectID *to)
{
    const AudioObjectPropertyAddress a = {s, scope, 0};
    UInt32 n = 0;
    assert(!(*driver)->GetPropertyData(driver, o, 1, &a, 0, 0, 16, &n, to));
    return n / 4;
}
static Float32 number(AudioObjectID o, UInt32 s) {const UInt32 v = get(o, s, kAudioObjectPropertyScopeGlobal); Float32 f; memcpy(&f, &v, 4); return f;}
static OSStatus setNumber(AudioObjectID o, UInt32 s, Float32 v) {const AudioObjectPropertyAddress a = {s, kAudioObjectPropertyScopeGlobal, 0}; return (*driver)->SetPropertyData(driver, o, 1, &a, 0, 0, 4, &v);}
static void mix(AudioObjectID device, Float64 at, Float32 left, Float32 right)
{
    static _Thread_local Float32 samples[1024];
    AudioServerPlugInIOCycleInfo info = {0};
    for (unsigned i = 0; i < 512; ++i) {samples[2 * i] = left; samples[2 * i + 1] = right;}
    info.mOutputTime.mSampleTime = at;
    in_io = 1;
    assert(!(*driver)->DoIOOperation(driver, device, device + 1, 1, kAudioServerPlugInIOOperationWriteMix, 512, &info, samples, 0));
    in_io = 0;
}
static void look(void) {if (display) display->handler(0);}
#define TOLD(what) do {if (strcmp(told, what)) {printf("FAILED line %d: told %s, wanted %s\n", __LINE__, told, what); exit(1);} told[0] = 0;} while (0)

static void displayTests(void)
{
    AudioObjectID l[4], d;
    if (knows != 1 && knows != 6) {                               /* a service from before: no device, whatever its page says, and never a request */
        monitor(1, 5, "MON"); look();
        assert(!there() && !display && sources <= 1); TOLD("");
        assert((*driver)->StartIO(driver, 20, 1) == kAudioHardwareBadObjectError && asked(20, kAudioObjectPropertyName) == kAudioHardwareBadObjectError);
        return;
    }
    assert(display && !display->suspended && !there()); look(); TOLD(""); assert(!there());
    /* one comes: the device, its answers and nobody else's */
    monitor(1, 0x5abc1234, "RV100 Max"); look(); TOLD("L"); d = there(); assert(d == 20); look(); TOLD("");
    assert(!strcmp(text(d, kAudioObjectPropertyName), "RV100 Max") && !strcmp(text(d, kAudioObjectPropertyModelName), "RV100 Max") && !strcmp(text(d + 1, kAudioObjectPropertyName), "RV100 Max"));
    assert(!strcmp(text(d, kAudioDevicePropertyDeviceUID), "ShengAudioDisplay-5abc1234") && !strcmp(text(d, kAudioDevicePropertyModelUID), "ShengAudioDisplay") && !strcmp(text(2, kAudioObjectPropertyName), "Built-in Audio"));
    assert(byUid("ShengAudioDisplay-5abc1234") == d && byUid("ShengAudioDevice") == 2 && !byUid("ShengAudioDisplay-5abc1235"));
    static const UInt32 scopes[] = {kAudioObjectPropertyScopeOutput, kAudioObjectPropertyScopeGlobal};
    for (unsigned i = 0; i < 2; ++i) {
        assert(list(d, kAudioObjectPropertyOwnedObjects, scopes[i], l) == 2 && l[0] == d + 1 && l[1] == d + 2 && list(d, kAudioDevicePropertyStreams, scopes[i], l) == 1 && l[0] == d + 1);
        assert(list(d, kAudioObjectPropertyControlList, scopes[i], l) == 1 && l[0] == d + 2);
        assert(get(d, kAudioDevicePropertyLatency, scopes[i]) == 14400 && get(d, kAudioDevicePropertySafetyOffset, scopes[i]) == 15360);
    }
    static const UInt32 lists[] = {kAudioObjectPropertyOwnedObjects, kAudioDevicePropertyStreams, kAudioObjectPropertyControlList};
    for (unsigned i = 0; i < 3; ++i) assert(!list(d, lists[i], kAudioObjectPropertyScopeInput, l));
    assert(!get(d, kAudioDevicePropertyLatency, kAudioObjectPropertyScopeInput) && !get(d, kAudioDevicePropertySafetyOffset, kAudioObjectPropertyScopeInput));
    const UInt32 glob = kAudioObjectPropertyScopeGlobal;
    assert(get(d, kAudioObjectPropertyOwner, glob) == 1 && get(d + 1, kAudioObjectPropertyOwner, glob) == d && get(d + 2, kAudioObjectPropertyOwner, glob) == d && get(d, kAudioDevicePropertyRelatedDevices, glob) == d);
    assert(get(d, kAudioDevicePropertyTransportType, glob) == kAudioDeviceTransportTypeDisplayPort && get(d + 1, kAudioStreamPropertyTerminalType, glob) == kAudioStreamTerminalTypeDisplayPort);
    assert(get(d, kAudioObjectPropertyClass, glob) == kAudioDeviceClassID && get(d + 1, kAudioObjectPropertyClass, glob) == kAudioStreamClassID && get(d + 2, kAudioObjectPropertyClass, glob) == kAudioVolumeControlClassID);
    assert(!get(d + 1, kAudioStreamPropertyDirection, glob) && get(d, kAudioDevicePropertyDeviceIsAlive, glob) == 1 && get(d, kAudioDevicePropertyDeviceCanBeDefaultDevice, glob) == 1 && get(d, kAudioDevicePropertyZeroTimeStampPeriod, glob) == SHENG_AUDIO_RING_FRAMES);
    assert(asked(d + 3, kAudioObjectPropertyName) == kAudioHardwareBadObjectError && asked(d + 4, kAudioObjectPropertyName) == kAudioHardwareBadObjectError && asked(16, kAudioObjectPropertyName) == kAudioHardwareBadObjectError);
    Boolean can = 0; const AudioObjectPropertyAddress scalar = {kAudioLevelControlPropertyScalarValue, glob, 0};
    assert(!(*driver)->IsPropertySettable(driver, d + 2, 1, &scalar, &can) && can && !(*driver)->IsPropertySettable(driver, d, 1, &(AudioObjectPropertyAddress){kAudioObjectPropertyName, glob, 0}, &can) && !can);
    /* a volume of its own; the built-in device's is what the service is told */
    const ShengAudioDiag *const diag = (ShengAudioDiag *)(control + SHENG_AUDIO_DIAG_OFFSET); const uint32_t sets = diag->volume_sets, milli = diag->volume_milli;
    const Float32 speaker = number(5, kAudioLevelControlPropertyScalarValue);
    assert(number(d + 2, kAudioLevelControlPropertyScalarValue) == 0.5f && number(d + 2, kAudioLevelControlPropertyDecibelValue) == -9.0f);
    assert(!setNumber(d + 2, kAudioLevelControlPropertyScalarValue, 0.4f) && number(d + 2, kAudioLevelControlPropertyScalarValue) == 0.4f && number(5, kAudioLevelControlPropertyScalarValue) == speaker); TOLD("22 ");
    assert(!setNumber(d + 2, kAudioLevelControlPropertyScalarValue, 1.0f) && number(d + 2, kAudioLevelControlPropertyScalarValue) == 1.0f && number(5, kAudioLevelControlPropertyScalarValue) == speaker && diag->volume_sets == sets && diag->volume_milli == milli); TOLD("22 ");
    /* IO: two users, one start and one stop; the plug it is for; its samples in its ring only, added; nothing to read */
    memset(rings[0], 0, sizeof rings[0]);
    assert(!(*driver)->StartIO(driver, d, 1) && !(*driver)->StartIO(driver, d, 2) && dp->start == 1); EXPECT("D"); assert(get(d, kAudioDevicePropertyDeviceIsRunning, glob) == 1 && !get(2, kAudioDevicePropertyDeviceIsRunning, glob));
    assert((*driver)->StartIO(driver, d + 1, 1) == kAudioHardwareBadObjectError);
    mix(d, 65536 * 7 - 256, 0.5f, -0.25f);
    for (unsigned i = 0; i < SHENG_AUDIO_RING_FRAMES; ++i) {
        const int16_t left = (int16_t)display_ring[i], right = (int16_t)(display_ring[i] >> 16);
        assert(i >= 256 && i < 65536 - 256 ? !left && !right : left == 16383 && right == -8191);
    }
    assert(dp->written == 65536 * 7 + 256 && dp->written_host == now && dp->writes == 1);
    mix(d, 65536 * 7 - 256, 0.25f, 0.5f); assert((int16_t)display_ring[0] == 24574 && (int16_t)(display_ring[0] >> 16) == 8192);
    mix(d, 65536 * 7 - 256, 1.0f, 1.0f); mix(d, 65536 * 7 - 256, 1.0f, 1.0f); assert(display_ring[0] == 0x7fff7fff); mix(d, 65536 * 6, 0, 0); assert(dp->written == 65536 * 7 + 256);
    assert(!setNumber(d + 2, kAudioLevelControlPropertyScalarValue, 0.0f)); mix(d, 1000, 1.0f, 1.0f); assert(!display_ring[1000]); assert(!setNumber(d + 2, kAudioLevelControlPropertyScalarValue, 0.75f)); TOLD("22 22 ");
    for (unsigned i = 0; i < 2 * SHENG_AUDIO_RING_FRAMES; ++i) assert(!rings[0][i]);
    /* shut: not a word of the ring nor of the page, for as long as that is; open again: at once. A service that does not say it (6) gets everything */
    if (knows == 1) {
        static uint32_t was[SHENG_AUDIO_RING_FRAMES]; ShengAudioDisplay before; memcpy(was, display_ring, sizeof was); __atomic_store_n(&dp->ring, ShengAudioRingShut, __ATOMIC_RELEASE); memcpy(&before, page, sizeof before);
        for (unsigned i = 0; i < 300; ++i) {now += 19200; mix(d, 65536 * 9 + i * 512, 0.5f, 0.5f);}
        assert(!memcmp(was, display_ring, sizeof was) && !memcmp(&before, page, sizeof before));
        __atomic_store_n(&dp->ring, ShengAudioRingOpen, __ATOMIC_RELEASE);
    } else assert(!dp->ring);
    {const uint32_t writes = dp->writes; display_ring[2000] = 0; mix(d, 65536 * 9 + 2000, 0.5f, 0.5f); assert(display_ring[2000] && dp->writes == writes + 1 && dp->written == 65536 * 9 + 2512 && dp->written_host == now);}
    Boolean will = 0, place = 0; assert(!(*driver)->WillDoIOOperation(driver, d, 1, kAudioServerPlugInIOOperationReadInput, &will, &place) && !will && !(*driver)->WillDoIOOperation(driver, d, 1, kAudioServerPlugInIOOperationWriteMix, &will, &place) && will);
    pass(500); start(); stop(); EXPECT("Ooi");                    /* and the speaker's comes and goes beside it */
    /* the time stamps begin where its own IO did, on the timeline of both */
    Float64 sample; UInt64 at, seed, seed2;
    assert(!(*driver)->StopIO(driver, d, 2)); EXPECT(""); assert(!(*driver)->StopIO(driver, d, 1)); EXPECT("d"); assert(!get(d, kAudioDevicePropertyDeviceIsRunning, glob)); assert(!(*driver)->StopIO(driver, d, 1)); EXPECT("");
    assert(!(*driver)->GetZeroTimeStamp(driver, d, 1, &sample, &at, &seed)); now += 400 * 777;
    assert(!(*driver)->StartIO(driver, d, 1)); EXPECT("D"); const uint64_t began = now; now += 400ull * 65536 * 2 + 40000;
    assert(!(*driver)->GetZeroTimeStamp(driver, d, 1, &sample, &at, &seed2) && seed2 == seed + 1 && at == began + 400ull * 65536 * 2 && (UInt64)sample * 400 == at);
    /* another monitor in the middle of it: first the old device goes, at the next look the new one comes, with other IDs; what is still asked of the old one is nobody's */
    monitor(2, 0x5abc1234, "RV100 Max"); look(); TOLD("L"); assert(!there() && asked(d, kAudioObjectPropertyName) == kAudioHardwareBadObjectError && !byUid("ShengAudioDisplay-5abc1234"));
    look(); TOLD("L"); const AudioObjectID e = there(); assert(e == 24 && byUid("ShengAudioDisplay-5abc1234") == e && !get(e, kAudioDevicePropertyDeviceIsRunning, glob) && number(e + 2, kAudioLevelControlPropertyScalarValue) == 0.75f);
    assert(setNumber(d + 2, kAudioLevelControlPropertyScalarValue, 0.1f) == kAudioHardwareBadObjectError && number(e + 2, kAudioLevelControlPropertyScalarValue) == 0.75f); TOLD("");
    assert(!(*driver)->StartIO(driver, e, 1) && dp->start == 2); EXPECT("D"); const uint32_t writes = dp->writes; mix(d, 500, 1, 1); assert(dp->writes == writes);
    assert(!(*driver)->StopIO(driver, d, 1) && (*driver)->StartIO(driver, d, 1) == kAudioHardwareBadObjectError); EXPECT(""); assert(!(*driver)->StopIO(driver, e, 1)); EXPECT("d");
    /* refused: not running, and the next try asks again */
    refuse_display = 1; assert((*driver)->StartIO(driver, e, 1) == kAudioHardwareNotRunningError && !get(e, kAudioDevicePropertyDeviceIsRunning, glob)); refuse_display = 0; assert(!(*driver)->StartIO(driver, e, 1)); EXPECT("DD");
    /* gone, half written, a long name, none at all, and the numbers for ever */
    monitor(0, 0, ""); look(); TOLD("L"); assert(!there()); look(); TOLD(""); EXPECT("");
    dp->plug = 3; ++dp->seq; look(); TOLD(""); assert(!there()); ++dp->seq; monitor(3, 7, "SIXTEEN LETTERS!"); look(); TOLD("L"); assert(!strcmp(text(there(), kAudioObjectPropertyName), "SIXTEEN LETTERS!") && byUid("ShengAudioDisplay-00000007") == there());
    AudioObjectID last = there();
    for (UInt32 p = 4; p < 200; ++p) {monitor(p, 7, "MON"); look(); look(); TOLD("LL"); assert(there() != last && there() >= 16 && there() + 3 < 256 && !(there() & 3)); last = there();}
    ShengAudioTrace *tr = (ShengAudioTrace *)(control + SHENG_AUDIO_TRACE_OFFSET);
    for (UInt32 i = 0; i < tr->count; ++i) assert(tr->entry[i][1] >> 24 <= 9);        /* one row for all of them */
    (void)setNumber(there() + 2, kAudioLevelControlPropertyScalarValue, 0.5f); told[0] = 0;
}
static void *lookThread(void *p) {for (unsigned n = 0; !over; ++n) {look(); const AudioObjectID d = displayDevice(); if (d) (void)setNumber(d + 2, kAudioLevelControlPropertyScalarValue, (Float32)(n % 11) / 10); told[0] = 0; usleep(50);} return p;}
static void *plugThread(void *p) {for (UInt32 n = 1000; !over; ++n) {__atomic_store_n(&dp->ring, n % 5 ? ShengAudioRingOpen : ShengAudioRingShut, __ATOMIC_RELEASE); monitor(n % 3 ? n : 0, n, "MON"); usleep(200);} return p;}
static void *playThread(void *p)
{
    for (unsigned n = 0; !over; ++n) {
        const AudioObjectID d = displayDevice();
        if (!d) continue;
        if (!(*driver)->StartIO(driver, d, 1)) {for (unsigned i = 0; i < 20; ++i) mix(d, n * 512, 0.1f, 0.1f); assert(!(*driver)->StopIO(driver, d, 1));}
        (void)asked(d, kAudioObjectPropertyName);
    }
    return p;
}
#endif

int main(int argc, char **argv)
{
    knows = argc == 2 ? atoi(argv[1]) : 1;
    setUp();
    if (argc > 2) return dump(atoi(argv[2]));
#ifndef OLD_PLUGIN
    /* a memory too short for what is read there is none: no device runs, and the next start tries again */
    for (shorter = 0; shorter < 3; ++shorter) {
        assert(driver && connectService() && !gControl && !gConnect && closes == (unsigned)shorter + 1 && unmaps[shorter] == 1);
        memset(maps, 0, sizeof maps); memset(unmaps, 0, sizeof unmaps);
    }
    shorter = -1;
    assert(!(*driver)->Initialize(driver, &host));
    assert(maps[0] == 1 && maps[1] == 1 && maps[2] == 1 && maps[3] == 1 && maps[4] == (knows && knows != 4) && !unmaps[0] && !unmaps[1] && !unmaps[2]);
    assert(knows == 1 || knows == 6 ? !unmaps[3] && !unmaps[4] : unmaps[3] == (knows != 0) && unmaps[4] == (knows == 2 || knows == 5));     /* half of it is given back */
    EXPECT("");

    displayTests();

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
    stop(); EXPECT("oi"); input->handler(0); readInput(); input->handler(0); EXPECT("");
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

    /* four threads at once: the requests stay in pairs; and with them the display's comes, goes and plays */
    pthread_t t[6];
    called = 0; calls[0] = 0;
    if (knows == 1) {pthread_create(&t[3], 0, lookThread, 0); pthread_create(&t[4], 0, plugThread, 0); pthread_create(&t[5], 0, playThread, 0);}
    pthread_create(&t[0], 0, timerThread, 0); pthread_create(&t[1], 0, clockThread, 0); pthread_create(&t[2], 0, readThread, 0);
    for (unsigned i = 0; i < 400; ++i) {start(); usleep(i % 3 ? i * 7 % 3000 : 20000); stop();}
    over = 1;
    for (unsigned i = 0; i < (knows == 1 ? 6 : 3); ++i) pthread_join(t[i], 0);
    int out = 0, in = 0;
    unsigned ins = 0, idle = 0, plays = 0;
    char *to = calls;
    for (const char *p = calls; *p; ++p) if (*p == 'D') ++plays; else if (*p != 'd') *to++ = *p;
    *to = 0;
    assert(knows != 1 || plays > 20);
    for (const char *p = calls; *p; ++p) {
        switch (*p) {
        case 'O': assert(!out && !in); out = 1; break;
        case 'I': assert(out && !in); in = 1; ++ins; break;
        case 'i': assert(in || p[-1] == 'o'); idle += out; in = 0; break;
        case 'o': assert(out && p[1] == 'i'); out = 0; break;
        }
    }
    assert(!out && !in && ins > 50 && idle > 5);
    printf("audio_plugin_host: passed, service %d (threads: %u input starts, %u stops while the output ran on, %u starts of the display's)\n", knows, ins, idle, plays);
#endif
    return 0;
}
