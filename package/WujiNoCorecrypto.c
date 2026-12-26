// SPDX-License-Identifier: BSD-2-Clause-Patent
// Takes the place of the corecrypto that used to be built from Apple's source: macOS brings its own com.apple.kec.corecrypto in the boot
// collection, and XNU calls corecrypto_kext_start() itself only when that entry is missing.
extern void panic(const char *format, ...) __attribute__((noreturn));
int corecrypto_kext_start(void *info, void *data);

int corecrypto_kext_start(void *info, void *data)
{
	(void)info; (void)data;
	panic("no com.apple.kec.corecrypto in the boot collection");
}

// The seal step and XnuPrelink want one field of 32 bytes to put the HMAC of the kernel's code in; without "used" the link strips it.
__attribute__((used, section("__TEXT,__fips_hmacs"))) const unsigned char wuji_fips_hmac_placeholder[32] = {0};
