// SPDX-License-Identifier: BSD-2-Clause-Patent
// How the kernel calls a driver that is a kext of its own (components/, laid into the boot collection by scripts/wuji-prelink.py). The driver's
// header (WujiBtComponent.h) lists the functions the kernel uses, F(type, name, parameters, arguments, result without the component), and the
// structures both sides touch, S(name). The functions become a table, which the component hands over when it starts, and functions of the same
// names in the kernel that call through it, so no caller changes.
#ifndef WUJI_COMPONENT_H
#define WUJI_COMPONENT_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
#define WUJI_C extern "C"
#else
#define WUJI_C extern
#endif
#define WUJI_ONE(structure) + 1
#define WUJI_SIZE(structure) sizeof(struct structure),
#define WUJI_SLOT(type, name, parameters, arguments, otherwise) type (*name) parameters;
#define WUJI_ENTRY(type, name, parameters, arguments, otherwise) name,
#define WUJI_DECLARE(type, name, parameters, arguments, otherwise) WUJI_C type name parameters;
#define WUJI_CALL(type, name, parameters, arguments, otherwise) \
    type name parameters {__typeof__(table) t = __atomic_load_n(&table, __ATOMIC_ACQUIRE); if (!t) return otherwise; return t->name arguments;}
#define WUJI_TABLE(block, functions, structures) \
    struct wuji_##block##_table {uint64_t interface; uint32_t sizes[0 structures(WUJI_ONE)]; functions(WUJI_SLOT)}; \
    WUJI_C bool wuji_##block##_there(void); \
    WUJI_C int wuji_##block##_register(const struct wuji_##block##_table *offer)
#define WUJI_COMPONENT_SIDE(block, INTERFACE, functions, structures) \
    static const struct wuji_##block##_table table = {INTERFACE, {structures(WUJI_SIZE)}, functions(WUJI_ENTRY)}
// INTERFACE is a hash of the shared headers as each side's include path finds them (the build script makes it); with the sizes it refuses a
// component that was built with something else. wuji_*_register and the component's start, which only calls it, are all there is to handing over:
// if start cannot be had, wuji-prelink.py can put the table's address into the kernel for the same call.
#define WUJI_KERNEL_SIDE(block, INTERFACE, functions, structures) \
    static const struct wuji_##block##_table *table; \
    bool wuji_##block##_there(void) {return __atomic_load_n(&table, __ATOMIC_ACQUIRE) != 0;} \
    int wuji_##block##_register(const struct wuji_##block##_table *offer) { \
        static const uint32_t sizes[] = {structures(WUJI_SIZE)}; \
        const bool fits = offer->interface == INTERFACE && !memcmp(offer->sizes, sizes, sizeof sizes); \
        if (fits) __atomic_store_n(&table, offer, __ATOMIC_RELEASE); \
        else WUJI_LOG("wuji: component " #block " has interface %016llx, not %016llx, or other structures\n", offer->interface + 0ull, INTERFACE); \
        return fits ? 0 : 4;   /* KERN_INVALID_ARGUMENT */ \
    } \
    functions(WUJI_CALL)
#endif
