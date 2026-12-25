// SPDX-License-Identifier: BSD-2-Clause-Patent
// What WujiBt.cpp uses of the Bluetooth core. Its three files (qbt_core.c, qbt_linux.c, btqca.c) are GPL-2.0-only: on macOS they are the
// component wuji.component.bluetooth (WujiComponent.h), on iPadOS part of the kernel.
#ifndef WUJI_BT_COMPONENT_H
#define WUJI_BT_COMPONENT_H
#include "qbt.h"
#include "WujiComponent.h"
#define WUJI_BT_STRUCTURES(S) S(struct qbt_platform) S(struct qbt_variant) S(struct qbt_info) S(struct qbt_stats)
#define WUJI_BT_FUNCTIONS(F) \
    F(struct qbt *, qbt_create, (const struct qbt_platform *ops), (ops), 0) \
    F(size_t, qbt_receive, (struct qbt *q, const uint8_t *p, size_t n), (q, p, n), 0) \
    F(int, qbt_transmit, (struct qbt *q, const uint8_t *p, size_t n), (q, p, n), -ENODEV) \
    F(size_t, qbt_transmit_capacity, (const struct qbt *q), (q), 0) \
    F(void, qbt_step, (struct qbt *q), (q), ) \
    F(uint64_t, qbt_deadline, (const struct qbt *q), (q), UINT64_MAX) \
    F(void, qbt_set_service, (struct qbt *q, bool on), (q, on), ) \
    F(int, qbt_boot_variant, (struct qbt *q, uint32_t baud, const uint8_t address[6], const struct qbt_variant *v), (q, baud, address, v), -ENODEV) \
    F(int, qbt_shutdown, (struct qbt *q), (q), -ENODEV) \
    F(void, qbt_get_info, (const struct qbt *q, struct qbt_info *info), (q, info), (void)memset(info, 0, sizeof *info)) \
    F(void, qbt_get_stats, (const struct qbt *q, struct qbt_stats *stats), (q, stats), (void)memset(stats, 0, sizeof *stats))
WUJI_TABLE(bt, WUJI_BT_FUNCTIONS, WUJI_BT_STRUCTURES);
#endif
