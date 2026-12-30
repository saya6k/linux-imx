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

/* Two pixels at once: both white before and after */
#define WB_PAIR_IDLE(w)	(((w) & 0x03de03de) == 0x03de03de)

static __always_inline u16 reagl_state(u16 v, u16 a, u16 b, u16 c, u16 d)
{
	const u16 near[] = { a, b, c, d };
	u32 changing = 0, dark = 0, i;

	if (WB_NEW(v) != WB_WHITE || !WB_IS_WHITE(WB_OLD(v)))
		return v;
	for (i = 0; i < 4; i++) {
		if (!WB_IS_WHITE(WB_NEW(near[i])))
			dark++;
		else if (!WB_IS_WHITE(WB_OLD(near[i])))
			changing++;
	}
	changing += dark;
	if (changing >= 3)
		return v - (1 << 5);
	if (changing && !dark)
		return v + (1 << 5);
	return v;
}

/* from is even and at least 2, to is even */
static void reagl_mark_row(u16 *p, long stride, u32 from, u32 to)
{
	const u16 *up = p - stride, *down = p + stride;
	u32 left = *(const u32 *)(p + from - 2), here = *(const u32 *)(p + from);
	u32 x;

	for (x = from; x < to; x += 2) {
		const u32 next = *(const u32 *)(p + x + 2);
		const u32 u = *(const u32 *)(up + x), d = *(const u32 *)(down + x);

		/*
		 * Nothing to do for most of a page: white with nothing changing
		 * around it, or neither pixel is white to stay.
		 */
		if (!WB_PAIR_IDLE(left & here & next & u & d) &&
		    ((here & 0x03c0) == 0x03c0 || (here & 0x03c00000) == 0x03c00000)) {
			const u16 v = here, w = here >> 16;

			p[x] = reagl_state(v, u, d, left >> 16, w);
			p[x + 1] = reagl_state(w, u >> 16, d >> 16, v, next);
		}
		left = here;
		here = next;
	}
}

static void reagl_mark(u16 *wb, u32 left, u32 top, u32 width, u32 height,
		       u32 stride, u32 rows)
{
	u32 right = min((left + width) & ~1, stride - 2);
	u32 bottom = min(top + height, rows - 1);
	u32 y;

	/* In pairs, and every pixel looked at needs its neighbours. */
	left = max((left + 1) & ~1, 2u);
	if (left >= right)
		return;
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
