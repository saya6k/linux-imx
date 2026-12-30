/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __DUET_REAGL_H
#define __DUET_REAGL_H

#include <linux/device.h>
#include <linux/mxcfb.h>

/* Slots of the Oasis panel's waveform file (mode version 0x19) */
#define DUET_WF_DU	1
#define DUET_WF_GC16	2
#define DUET_WF_GL16	3
#define DUET_WF_REAGL	4
#define DUET_WF_A2	6
#define DUET_WF_DU4	7

void duet_reagl_run(struct device *dev, void *wb, dma_addr_t wb_phys,
		    struct mxcfb_rect *region, u32 width, u32 height);

#endif
