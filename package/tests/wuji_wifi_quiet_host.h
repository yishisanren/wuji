/* glibc clashes with the shim only in these names; the shim is written against the Mac headers */
#pragma once
#define loff_t glibc_loff_t
#define dev_t glibc_dev_t
#include <sys/types.h>
#include <stdlib.h>
#undef loff_t
#undef dev_t
#include <errno.h>
#include "/usr/include/asm-generic/errno.h" /* <errno.h> reaches the shim's empty linux/errno.h */
#ifndef ENOTSUPP
#define ENOTSUPP 524
#endif
