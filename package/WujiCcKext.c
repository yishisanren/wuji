// SPDX-License-Identifier: BSD-2-Clause-Patent
// All that this kernel uses of libcc_kext.a, the runtime library of Apple's compiler, which is not ours to pass on.
#include <stdint.h>

// Only OSKextGrabPgoDataLocked() (libkern/c++/OSKext.cpp) calls these two, for kexts that were built to be profiled: there is no data, and it cannot
// be written. After https://github.com/yzddmr6/onepluspad-2pro-macos tools/build-support/kernel.py (c5dee36, BSD-2-Clause-Patent).
uint64_t __llvm_profile_get_size_for_buffer_internal(void) {return 0;}
int __llvm_profile_write_buffer_internal(void) {return -1;}

// The compiler's division of 128 bits (WujiAudio.cpp, macos-0106): a goes out at the top, the quotient comes in at the bottom.
unsigned __int128 __udivti3(unsigned __int128 a, unsigned __int128 b)
{
	unsigned __int128 rest = 0;
	for (int i = 0; i < 128; i++) {
		int over = rest >> 127;
		rest = rest << 1 | a >> 127;
		a <<= 1;
		if (over || rest >= b) {rest -= b; a |= 1;}
	}
	return a;
}

// The compiler calls this before it takes x9 bytes of stack, more than a page: touch every 4 KiB, so that the guard page below is met. x10 and the
// flags are free, all else is the caller's.
__asm__(".globl ___chkstk_darwin\n.p2align 2\n___chkstk_darwin:\n\tbti c\n\tmov x10, sp\n"
	"1:\tsubs x9, x9, #1, lsl #12\n\tb.ls 2f\n\tsub x10, x10, #1, lsl #12\n\tldrb wzr, [x10]\n\tb 1b\n"
	"2:\tadd x9, x9, #1, lsl #12\n\tsub x10, x10, x9\n\tldrb wzr, [x10]\n\tret\n");
