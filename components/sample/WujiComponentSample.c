// SPDX-License-Identifier: BSD-2-Clause-Patent
// The smallest kernel component: wuji-prelink.py puts it into the boot collection as a kext of its own, and it prints one line.
// The pointers below are there to have something in each of the four segments.
typedef int kern_return_t;
#pragma pack(push, 4)
typedef struct kmod_info {	// osfmk/mach/kmod.h
	struct kmod_info *next;
	int info_version;
	unsigned int id;
	char name[64], version[64];
	int reference_count;
	void *reference_list;
	unsigned long address, size, hdr_size;	// wuji-prelink.py fills these in
	kern_return_t (*start)(struct kmod_info *, void *);
	kern_return_t (*stop)(struct kmod_info *, void *);
} kmod_info_t;
#pragma pack(pop)
extern int printf(const char *format, ...);
extern const int version_major;

static int say(int count) { return printf("wuji-component: start %d on Darwin %d\n", count, version_major); }
static int starts;
static int (*volatile current)(int) = say;
static int (*const volatile fixed)(int) = say;
static kern_return_t start(kmod_info_t *info, void *data) { (void)info; (void)data; current(++starts); return current == fixed ? 0 : 5; }
static kern_return_t stop(kmod_info_t *info, void *data) { (void)info; (void)data; return 0; }
kmod_info_t kmod_info = {0, 1, -1U, "wuji.component.sample", "1.0", -1, 0, 0, 0, 0, start, stop};
