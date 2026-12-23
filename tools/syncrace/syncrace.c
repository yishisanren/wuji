// syncrace SECONDS [flat]: threads dispatch_sync into serial queues that share one bottom queue. Only one of them may be inside at a time.
// macOS 27's libdispatch tells the kernel about a holder that has not reached the bottom queue (EVFILT_WORKLOOP, fflag 0x200). A kernel that
// does not know the flag keeps a wake-up for that thread, and its next wait on the bottom queue comes back before its turn.
// flat: straight into the bottom queue, where nobody holds a queue above it; the control.
typedef void *Q; typedef void (*F)(void *); typedef unsigned long long u64;
extern Q dispatch_queue_create(const char *, void *);
extern Q dispatch_queue_create_with_target(const char *, void *, Q) __asm("_dispatch_queue_create_with_target$V2");
extern void dispatch_sync_f(Q, void *, F);
extern int pthread_create(void **, const void *, void *(*)(void *), void *), pthread_join(void *, void **), pthread_set_qos_class_self_np(unsigned, int);
extern int printf(const char *, ...), usleep(unsigned), atoi(const char *), fflush(void *);
extern __attribute__((noreturn)) void _exit(int);
enum { THREADS = 6, TOPS = 3 };
static Q bottom, top[TOPS];
static _Atomic int inside, stop;
static _Atomic u64 turns, broken;
static u64 own[THREADS];
static void turn(void *ctx) {
    if (__c11_atomic_fetch_add(&inside, 1, __ATOMIC_SEQ_CST)) broken++;
    for (volatile int i = 0; i < 60; i++) { }
    __c11_atomic_fetch_sub(&inside, 1, __ATOMIC_SEQ_CST);
    turns++; ++*(u64 *)ctx;
}
static void *run(void *arg) {
    unsigned n = (unsigned)(unsigned long)arg, seed = n * 2654435761u + 1;
    static const unsigned qos[] = { 0x21, 0x19, 0x15, 0x11 };
    pthread_set_qos_class_self_np(qos[n % 4], 0);
    while (!stop) {
        seed = seed * 1103515245u + 12345u;
        dispatch_sync_f(top[(seed >> 16) % TOPS], &own[n], turn);
        for (volatile unsigned i = 0; i < ((seed >> 8) & 255); i++) { }
    }
    return 0;
}
static __attribute__((noreturn)) void leave(int rc) { fflush(0); _exit(rc); }
int main(int c, char **v) {
    int flat = c > 2, s = c > 1 ? atoi(v[1]) : 5; void *t[THREADS];
    bottom = dispatch_queue_create("syncrace.bottom", 0);
    for (int i = 0; i < TOPS; i++) top[i] = flat ? bottom : dispatch_queue_create_with_target("syncrace.top", 0, bottom);
    for (long i = 0; i < THREADS; i++) if (pthread_create(&t[i], 0, run, (void *)i)) return 2;
    for (int i = 0; i < s * 10; i++) usleep(100000);
    stop = 1;
    if (broken) { printf("syncrace: %llu turns, %llu with two inside: FAIL\n", turns, broken); leave(1); }  // the threads may never come back
    for (int i = 0; i < THREADS; i++) {
        if (pthread_join(t[i], 0)) { printf("syncrace: a thread is lost: FAIL\n"); leave(1); }
        if (!own[i]) { printf("syncrace: a thread never had a turn: FAIL\n"); leave(1); }
    }
    printf("syncrace: %llu turns, %llu with two inside, every thread came back: %s\n", turns, broken, broken ? "FAIL" : "PASS");
    leave(broken != 0);
}
