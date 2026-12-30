// SPDX-License-Identifier: GPL-2.0-only
/*
 * REAGL for the Kindle Oasis (duet).
 *
 * REAGL drives a page like GL16, only the pixels whose level changes, and in
 * addition the white ones around them that would keep a trace of the old page.
 * The panel's waveform has two states for that, one level below and one above
 * white. Which pixel gets which was learned from the inputs and outputs of the
 * stock system's function; none of its code is used here:
 *
 *  - one below, if at least three of its four neighbours change;
 *  - one above, if fewer change and all of those turn white.
 */
#include <linux/dma-mapping.h>
#include <linux/minmax.h>
#include <linux/mxcfb.h>
#include "duet_reagl.h"

/*
 * A pixel of the working buffer has its old level in bits 0-4, its new one in
 * bits 5-9 (0 black to 30 white) and its LUT above.
 */
#define WB_OLD(v)	((v) & 0x1f)
#define WB_NEW(v)	((v) >> 5 & 0x1f)
#define WB_WHITE	30
/* Levels 29 and 31 are the two marks; the waveform treats them as white. */
#define WB_IS_WHITE(l)	((l) >= WB_WHITE - 1)

/* Both pixels of a pair white before and after, and not marked down */
#define WB_PAIR_IDLE(p)	((*(const u32 *)(p) & 0x03de03de) == 0x03de03de)

static void reagl_mark_row(u16 *p, long stride, u32 from, u32 to)
{
	const u16 *up = p - stride, *down = p + stride;
	u32 x = from;

	while (x < to) {
		u32 changing = 0, dark = 0, i;
		u16 v, near[4];

		/* Most of a page: white with nothing changing around it */
		if (!(x & 1) && x + 2 <= to &&
		    WB_PAIR_IDLE(p + x) && WB_PAIR_IDLE(up + x) &&
		    WB_PAIR_IDLE(down + x) &&
		    WB_PAIR_IDLE(p + x - 2) && WB_PAIR_IDLE(p + x + 2)) {
			x += 2;
			continue;
		}

		v = p[x];
		if (WB_NEW(v) != WB_WHITE || !WB_IS_WHITE(WB_OLD(v))) {
			x++;
			continue;
		}
		near[0] = up[x];
		near[1] = down[x];
		near[2] = p[x - 1];
		near[3] = p[x + 1];
		for (i = 0; i < 4; i++) {
			if (WB_IS_WHITE(WB_NEW(near[i]))) {
				changing += !WB_IS_WHITE(WB_OLD(near[i]));
			} else {
				changing++;
				dark++;
			}
		}
		if (changing >= 3)
			p[x] = v - (1 << 5);
		else if (changing && !dark)
			p[x] = v + (1 << 5);
		x++;
	}
}

static void reagl_mark(u16 *wb, u32 left, u32 top, u32 width, u32 height,
		       u32 stride, u32 rows)
{
	u32 right = min(left + width, stride - 2);
	u32 bottom = min(top + height, rows - 1);
	u32 y;

	/* Every pixel looked at needs its neighbours, and a pair on each side. */
	left = max(left, 2u);
	for (y = max(top, 1u); y < bottom; y++)
		reagl_mark_row(wb + y * stride, stride, left, right);
}

/*
 * Goes over an update between working buffer and scan. The buffer holds one u16
 * per pixel, width pixels a row.
 */
void duet_reagl_run(struct device *dev, void *wb, dma_addr_t wb_phys,
		    struct mxcfb_rect *region, u32 width, u32 height)
{
	size_t row = width * sizeof(u16);
	u32 top = region->top ? region->top - 1 : 0;
	size_t from = top * row;
	size_t len = (min(region->top + region->height + 1, height) - top) * row;

	dma_sync_single_for_cpu(dev, wb_phys + from, len, DMA_BIDIRECTIONAL);
	reagl_mark(wb, region->left, region->top, region->width, region->height,
		   width, height);
	dma_sync_single_for_device(dev, wb_phys + from, len, DMA_BIDIRECTIONAL);
}
