/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The driver's receive rings with a small hardware behind them (awdl_mon_ring_host.c, built with WUJI_RIG), for awdl_bridge_host.c. */
#ifndef AWDL_RIG_H
#define AWDL_RIG_H
#include <stdbool.h>
#include <stddef.h>
void rig_reset(void);                   /* 4095 receive buffers with the hardware, nothing waits */
void rig_free(void);
unsigned rig_waiting(void), rig_buffers(void), rig_links(void);       /* entries in the monitor ring; what the hardware has left to receive with */
bool rig_put(unsigned msdus);           /* one more entry for en0, unless it has nothing left */
void rig_put_frame(const void *f, size_t n, bool raw);
void rig_seq(unsigned n);               /* the next MPDU's sequence number; each has the next one */
int rig_give_back(void);                /* another way of receive returns a link descriptor, as REO's errors do: the driver's answer */
void rig_lose(unsigned buffers);
void rig_links_go(unsigned n);          /* so many link descriptors more are taken back by the hardware, ~0u: all */
void rig_memory(unsigned n);            /* so many buffers more can be had, ~0u: all */
void rig_all_there(void);
void rig_en0(void);                     /* the bridge's side: en0 gets a packet */
#endif
