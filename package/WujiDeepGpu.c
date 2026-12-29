/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The GPU, its GMU and its SMMU in the deep sleep. So far only: is it off because this start wants none? */
#include <stdbool.h>
#include "WujiDeep.h"
#include "WujiDeepGpuPort.h"
#include "WujiMemory.h"

#ifndef WUJI_DEEP_HOST_TEST
/* Require the real imports at prelink without calling them. Remove as the component starts using each one. */
#define REQUIRE_GPU(name) static __typeof__(&name) const require_##name __attribute__((used)) = &name
REQUIRE_GPU(wuji_gpu_gate_v2);
REQUIRE_GPU(wuji_gpu_irq_v2);
REQUIRE_GPU(wuji_gpu_lock_v2);
REQUIRE_GPU(ArmSmmu4KInvalidateAllOwnedContext);
#undef REQUIRE_GPU
static uint64_t ticks(void) {uint64_t v; __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(v)); return v;}
#else
uint64_t ticks(void);
#endif

/* Linux gpucc-kaanapali.c gpu_cc_cx_gdsc: 0x3d90000 + 0x9080, and 0x9094, where the driver looks for the same bit (WujiGpu.c GPUCC_CX_GDS_HW).
 * They answer while the GCC gives them their bus clock (0x71004: bit 0 enabled, bit 31 clear). */
static volatile uint32_t *domain;

static bool
gpu_deadline(uint32_t limit_ms, uint64_t *until)
{
	if (!limit_ms) return false;
	const uint64_t now = ticks(), span = (uint64_t)limit_ms * 19200ull;
	*until = UINT64_MAX - now < span ? UINT64_MAX : now + span;
	return true;
}

static bool gpu_expired(uint64_t until) {return ticks() >= until;}

/* ENXIO: this start wants no GPU (and has no conflicting bring-up/fault flags), its bus clock is enabled and running, and both registers say that
 * its domain is off. Everything else is a GPU that may be on: one that was started is not put to rest yet, and an unenabled or off bus clock says
 * nothing about the domain behind it (and must not map or read GPUCC). */
static int
gpu_rest(uint32_t limit_ms, struct wuji_deep_look *look)
{
	const struct wuji_gpu_view_v2 *view = wuji_gpu_view_v2();
	const uint32_t flags = view ? view->flags : 0;
	look->step = 1;
	look->value[0] = flags;
	if (!view || view->state != WUJI_GPU_RUN || !(flags & WUJI_GPU_DISABLED) ||
	    (flags & ~(WUJI_GPU_DISABLED | WUJI_GPU_HELD | WUJI_GPU_LOCKS))) {
		return ENOTSUP;
	}
	uint64_t until = 0;
	if (!gpu_deadline(limit_ms, &until)) return ETIMEDOUT;
	look->step = 2;
	if (gpu_expired(until)) return ETIMEDOUT;
	look->value[1] = wuji_deep_gcc(0x71004);
	if ((look->value[1] & (WUJI_DEEP_BRANCH_OFF | 1u)) != 1u) return ENOTSUP; /* catches unenabled (0), off (bit31), and ~0u */
	look->step = 3;
	if (gpu_expired(until)) return ETIMEDOUT;
	if (!domain && !(domain = wuji_registers(0x3d99080, 0x18))) return ENOTSUP;
	if (gpu_expired(until)) return ETIMEDOUT;
	look->value[2] = domain[0];
	look->value[3] = domain[0x14 / 4];
	if (gpu_expired(until)) return ETIMEDOUT;
	return (look->value[2] | look->value[3]) & WUJI_DEEP_DOMAIN_ON ? ENOTSUP : ENXIO;
}

/* Neither is reached before rest can say 0; record first-cause look without touching hardware. */
static int gpu_off(void) {return ENOTSUP;}
static int
gpu_back(uint32_t limit_ms, struct wuji_deep_look *look)
{
	const struct wuji_gpu_view_v2 *view = wuji_gpu_view_v2();
	if (look) {
		look->step = 10;
		look->value[0] = view ? view->state : 0;
		look->value[1] = view ? view->flags : 0;
		look->value[2] = limit_ms;
		look->value[3] = 0;
	}
	uint64_t until = 0;
	if (!gpu_deadline(limit_ms, &until) || gpu_expired(until)) return ETIMEDOUT;
	return ENOTSUP;
}
const struct wuji_deep_device wuji_deep_gpu = {"gpu", gpu_rest, gpu_off, gpu_back};
