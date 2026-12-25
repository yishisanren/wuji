// SPDX-License-Identifier: BSD-2-Clause-Patent
// What makes objects a kext for scripts/wuji-prelink.py, without an XNU header.
#pragma once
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
// OFFER is what start returns, 0 when the kernel took the table. stop never agrees (KERN_FAILURE): the kernel keeps the table for good.
#define WUJI_KEXT(NAME, VERSION, OFFER) \
	static kern_return_t start(kmod_info_t *info, void *data) {(void)info; (void)data; return OFFER;} \
	static kern_return_t stop(kmod_info_t *info, void *data) {(void)info; (void)data; return 5;} \
	kmod_info_t kmod_info = {0, 1, -1U, NAME, VERSION, -1, 0, 0, 0, 0, start, stop}
