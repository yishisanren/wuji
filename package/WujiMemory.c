/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>     /* xnu-12377 declares kmem_alloc_contig and KMA_* here (as WujiSoccpStart.c) */
#include <arm/caches_internal.h>
#include "WujiMemory.h"
extern ppnum_t pmap_find_phys(pmap_t, addr64_t);
extern void pmap_set_cache_attributes(ppnum_t, unsigned int);
extern void flush_dcache64(addr64_t, unsigned, int);    /* caches_internal.h has it for MACH_KERNEL_PRIVATE only */
extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);

uint64_t
wuji_memory_physical(const void *memory)
{
	const ppnum_t page = pmap_find_phys(kernel_pmap, (addr64_t)memory);
	return page ? ptoa_64(page) | ((uintptr_t)memory & PAGE_MASK) : 0;
}

void *
wuji_memory(size_t bytes, unsigned how)
{
	vm_offset_t at = 0;
	const kma_flags_t flags = KMA_DATA | KMA_ZERO | (how & WUJI_KEPT ? KMA_PERMANENT : 0) | (how & WUJI_NOW ? KMA_NOPAGEWAIT : 0);
	const ppnum_t aligned = how & WUJI_ALIGNED ? (2u << 20 >> PAGE_SHIFT) - 1 : 0;   /* of the first page; the other mask is the address's only */
	const kern_return_t error = how & (WUJI_CONTIGUOUS | WUJI_ALIGNED) ?
	    kmem_alloc_contig(kernel_map, &at, bytes, PAGE_MASK, 0, aligned, flags, VM_KERN_MEMORY_IOKIT) :
	    kmem_alloc(kernel_map, &at, bytes, flags, VM_KERN_MEMORY_IOKIT);
	return error == KERN_SUCCESS ? (void *)at : NULL;
}

void wuji_memory_free(void *memory, size_t bytes) {kmem_free(kernel_map, (vm_offset_t)memory, bytes);}
void wuji_memory_clean(uint64_t physical, size_t bytes) {clean_dcache64(physical, (unsigned)bytes, TRUE);}
void *wuji_registers(uint64_t physical, size_t bytes) {return (void *)ml_io_map_unmappable(physical, bytes, VM_WIMG_IO);}

void
wuji_memory_uncached(uint64_t physical, size_t bytes)
{
	for (size_t at = 0; at < bytes; at += PAGE_SIZE) pmap_set_cache_attributes((ppnum_t)atop_64(physical + at), VM_WIMG_WCOMB);
	flush_dcache64(physical, (unsigned)bytes, TRUE);
}
