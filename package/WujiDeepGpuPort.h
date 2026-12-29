/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Private to the kernel and wuji.component.sleep. No callbacks or kit pointers cross this boundary. */
#ifndef WUJI_DEEP_GPU_PORT_H
#define WUJI_DEEP_GPU_PORT_H
#include <stddef.h>
#include <stdint.h>
#include "ArmSmmu4KProgram.h"

enum {
	WUJI_GPU_RUN = 0, WUJI_GPU_PARKING = 1, WUJI_GPU_OFF = 2,
	WUJI_GPU_RESTORING = 3, WUJI_GPU_READY = 4, WUJI_GPU_DEAD = 5
};
enum {
	WUJI_GPU_DISABLED = 1u << 0, WUJI_GPU_REQUESTED = 1u << 1, WUJI_GPU_FULL = 1u << 2,
	WUJI_GPU_HELD = 1u << 3, WUJI_GPU_BAD = 1u << 4, WUJI_GPU_ZAP_OK = 1u << 5,
	WUJI_GPU_AOSS_ACCEPTED = 1u << 6, WUJI_GPU_ACD_DONE = 1u << 7,
	WUJI_GPU_CLX_DONE = 1u << 8, WUJI_GPU_LOCKS = 1u << 9
};
enum {
	WUJI_GPU_IRQ_QUERY = 0, WUJI_GPU_IRQ_CLOSE = 1, WUJI_GPU_IRQ_OPEN = 2,
	WUJI_GPU_IRQ_CLOSED = 1u << 31, WUJI_GPU_IRQ_ATTACHED = 1u << 30, WUJI_GPU_IRQ_ON = 1u << 29,
	WUJI_GPU_IRQ_SHIFT = 27, WUJI_GPU_IRQ_STATE = 3u << 27, WUJI_GPU_IRQ_COUNT = (1u << 27) - 1,
	WUJI_GPU_IRQ_ERROR = 0xffffffffu
};
enum {WUJI_GPU_SCM_LOCK = 1, WUJI_GPU_AOSS_LOCK = 2, WUJI_GPU_RELEASE = 0, WUJI_GPU_TRY = 1};

struct wuji_gpu_resume_v2 {
	uint32_t wptr, kicked, hfi_seq, perf, bw;
};
struct wuji_gpu_buffer_v2 {
	uint64_t va, pa, iova, bytes;
	uint32_t perm, reserved;
};
/* Lower region only. Split MAIR into low and high words. No borrowed pointers to kit state. */
struct wuji_gpu_bank_v2 {
	uint64_t tva, root_pa;
	uint32_t tpages, tnext, bank, cb, asid, sid, slot, input_bits, output_bits;
	uint32_t id0, id2, coherent_walk, stall_on_fault, continue_after_fault, ttbr0_switched;
	uint32_t leaf_budget, table_pages, leaf_pages, start_level, upper_region, mair0, mair1;
};
struct wuji_gpu_firmware_v2 {uint64_t va, bytes;};
/* Borrow for one epoch only. Until parked, only epoch, state and flags may be sampled.
 * Undefined flags and reserved fields are zero. A descriptor alone never authorizes MMIO. */
struct wuji_gpu_view_v2 {
	uint64_t epoch;
	uint32_t state, flags, seq, wptr, kicked, hfi_seq, perf, bw;
	uint64_t gpu, gmu, gpucc, smmu, gcc52, aoss, ipcc;
	struct wuji_gpu_bank_v2 gmu_bank, gpu_bank;
	struct wuji_gpu_buffer_v2 gmu_bufs[5]; /* icache, dummy, log, hfi, debug */
	struct wuji_gpu_buffer_v2 gpu_bufs[4]; /* ring, sqe, scratch, ib */
	struct wuji_gpu_buffer_v2 zap_staging, zap_metadata, zap_device;
	struct wuji_gpu_firmware_v2 gmu_fw, sqe_fw, zap_fw;
};

#ifdef __cplusplus
#define WUJI_GPU_ASSERT static_assert
extern "C" {
#else
#define WUJI_GPU_ASSERT _Static_assert
#endif
/* Only a rebuilt READY transition carries a commit. Unsupported: ENOTSUP, no view, IRQ closed. */
int wuji_gpu_gate_v2(uint64_t epoch, uint32_t from, uint32_t to, const struct wuji_gpu_resume_v2 *commit);
const struct wuji_gpu_view_v2 *wuji_gpu_view_v2(void);
uint32_t wuji_gpu_irq_v2(uint32_t action);
int wuji_gpu_lock_v2(uint32_t which, uint32_t take);
#ifdef __cplusplus
}
#endif

#define GPU_SIZE(t, n) WUJI_GPU_ASSERT(sizeof(struct wuji_gpu_##t##_v2) == (n), #t)
#define GPU_AT(t, f, n) WUJI_GPU_ASSERT(offsetof(struct wuji_gpu_##t##_v2, f) == (n), #t "." #f)
GPU_SIZE(resume, 20);
GPU_AT(resume, wptr, 0); GPU_AT(resume, kicked, 4); GPU_AT(resume, hfi_seq, 8); GPU_AT(resume, perf, 12); GPU_AT(resume, bw, 16);
GPU_SIZE(buffer, 40);
GPU_AT(buffer, va, 0); GPU_AT(buffer, pa, 8); GPU_AT(buffer, iova, 16); GPU_AT(buffer, bytes, 24);
GPU_AT(buffer, perm, 32); GPU_AT(buffer, reserved, 36);
GPU_SIZE(bank, 104);
GPU_AT(bank, tva, 0); GPU_AT(bank, root_pa, 8); GPU_AT(bank, tpages, 16); GPU_AT(bank, tnext, 20);
GPU_AT(bank, bank, 24); GPU_AT(bank, cb, 28); GPU_AT(bank, asid, 32); GPU_AT(bank, sid, 36); GPU_AT(bank, slot, 40);
GPU_AT(bank, input_bits, 44); GPU_AT(bank, output_bits, 48); GPU_AT(bank, id0, 52); GPU_AT(bank, id2, 56);
GPU_AT(bank, coherent_walk, 60); GPU_AT(bank, stall_on_fault, 64); GPU_AT(bank, continue_after_fault, 68);
GPU_AT(bank, ttbr0_switched, 72); GPU_AT(bank, leaf_budget, 76); GPU_AT(bank, table_pages, 80); GPU_AT(bank, leaf_pages, 84);
GPU_AT(bank, start_level, 88); GPU_AT(bank, upper_region, 92); GPU_AT(bank, mair0, 96); GPU_AT(bank, mair1, 100);
GPU_SIZE(firmware, 16);
GPU_AT(firmware, va, 0); GPU_AT(firmware, bytes, 8);
GPU_SIZE(view, 832);
GPU_AT(view, epoch, 0); GPU_AT(view, state, 8); GPU_AT(view, flags, 12); GPU_AT(view, seq, 16);
GPU_AT(view, wptr, 20); GPU_AT(view, kicked, 24); GPU_AT(view, hfi_seq, 28); GPU_AT(view, perf, 32); GPU_AT(view, bw, 36);
GPU_AT(view, gpu, 40); GPU_AT(view, gmu, 48); GPU_AT(view, gpucc, 56); GPU_AT(view, smmu, 64);
GPU_AT(view, gcc52, 72); GPU_AT(view, aoss, 80); GPU_AT(view, ipcc, 88);
GPU_AT(view, gmu_bank, 96); GPU_AT(view, gpu_bank, 200); GPU_AT(view, gmu_bufs, 304); GPU_AT(view, gpu_bufs, 504);
GPU_AT(view, zap_staging, 664); GPU_AT(view, zap_metadata, 704); GPU_AT(view, zap_device, 744);
GPU_AT(view, gmu_fw, 784); GPU_AT(view, sqe_fw, 800); GPU_AT(view, zap_fw, 816);
#undef GPU_AT
#undef GPU_SIZE
#undef WUJI_GPU_ASSERT
#endif
