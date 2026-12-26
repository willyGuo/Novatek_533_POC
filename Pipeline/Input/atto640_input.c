/* ATTO640 VTEMP_D travels in the parallel interline clocks, not in the active image. */
#include "atto640_input.h"
#include "../../Device/SensorTemp/vtemp_d.h"
#include <stddef.h>

/* One noncached mapping per capture block, retained only until Liveview Stop. */
static struct {
	UINTPTR pa;
	UINT32 bytes;
	void *va;
} maps[32];

static const uint8_t *map_capture(UINTPTR pa, UINT32 bytes)
{
	for (unsigned i = 0; i < sizeof(maps) / sizeof(maps[0]); ++i) {
		if (maps[i].va) {
			if (maps[i].pa == pa) return maps[i].bytes >= bytes ? maps[i].va : NULL;
			continue;
		}
		void *va = hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_NONCACHE, pa, bytes);
		if (!va || va == (void *)-1) return NULL;
		maps[i].pa = pa;
		maps[i].bytes = bytes;
		maps[i].va = va;
		return va;
	}
	return NULL;
}

HD_RESULT atto640_input_frame(HD_VIDEO_FRAME *frame, UINT32 block_bytes)
{
	const unsigned width = frame->dim.w;
	if (width != ATTO640_INPUT_RX_WIDTH && width != ATTO640_INPUT_ACTIVE_WIDTH) return HD_ERR_NG;
	unsigned stride = frame->loff[0];
	if (stride < width * 2U) stride *= 2U; /* some VCAP descriptors count pixels */
	if (!frame->phy_addr[0] || (frame->phy_addr[0] & 1U) || frame->dim.h != VTEMP_D_ROWS ||
	    (frame->ph[0] && frame->ph[0] < VTEMP_D_ROWS) || stride < width * 2U ||
	    (stride & 3U) || stride > ATTO640_INPUT_POOL_WIDTH * 2U) return HD_ERR_NG;

	if (width == ATTO640_INPUT_RX_WIDTH) {
		UINTPTR pa = frame->blk ? hd_common_mem_blk2pa(frame->blk) : 0;
		if (!pa) pa = frame->phy_addr[0];
		const UINT32 plane_bytes = stride * VTEMP_D_ROWS;
		if (frame->phy_addr[0] < pa || plane_bytes > block_bytes ||
		    frame->phy_addr[0] - pa > block_bytes - plane_bytes) return HD_ERR_NG;
		const UINT32 offset = (UINT32)(frame->phy_addr[0] - pa);
		const uint8_t *mapped = map_capture(pa, offset + plane_bytes);
		/* A temperature mapping failure must not interrupt video. */
		if (mapped) {
			/* Ignore the first four settling clocks and pass only the stable tail. */
			const unsigned tail = (ATTO640_INPUT_RX_WIDTH - VTEMP_D_SAMPLES_PER_ROW) * sizeof(uint16_t);
			vtemp_d_add_frame(mapped + offset + tail, stride);
		}
	}

	/* The lease still owns the original descriptor. Forward only the active
	 * columns and retain the actual byte distance to the next row. */
	frame->dim.w = ATTO640_INPUT_ACTIVE_WIDTH;
	frame->pw[0] = ATTO640_INPUT_ACTIVE_WIDTH;
	frame->ph[0] = VTEMP_D_ROWS;
	frame->loff[0] = stride;
	return HD_OK;
}

HD_RESULT atto640_input_stop(void)
{
	vtemp_d_reset();
	HD_RESULT result = HD_OK;
	for (unsigned i = 0; i < sizeof(maps) / sizeof(maps[0]); ++i) {
		if (!maps[i].va) continue;
		if (hd_common_mem_munmap(maps[i].va, maps[i].bytes) == HD_OK)
			maps[i].va = NULL;
		else
			result = HD_ERR_NG; /* retain the mapping for a Stop retry */
	}
	return result;
}
