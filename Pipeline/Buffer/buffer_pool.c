/**
	@brief Thermal camera buffer pool.

	@file buffer_pool.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "buffer_pool.h"
#include "../Processing/test_pattern.h"
#include "../Output/DSI/mipi_format.h"
#include "../../ISP/VPE/vpe_mirror.h"
#include "vendor_videocapture.h"
#include "../../Correction/TDC/tdc_files.h"
#include "vendor_gfx.h"

static HD_COMMON_MEM_POOL_INFO common_pool(UINT32 bytes, UINT32 count)
{
	return (HD_COMMON_MEM_POOL_INFO){
		.type = HD_COMMON_MEM_COMMON_POOL, .ddr_id = DDR_ID0,
		.blk_size = bytes, .blk_cnt = count
	};
}

HD_RESULT mem_init(void)
{
	const UINT32 raw_bytes = VCAP_BLOCK_BYTES;
	const UINT32 yuv_bytes = DBGINFO_BUFSIZE()
		+ VDO_YUV_BUFSIZE(RAW_ACTIVE_W, RAW_ACTIVE_H, HD_VIDEO_PXLFMT_YUV420);

	HD_COMMON_MEM_INIT_CONFIG mem_cfg = { .pool_info = {
		/* Match the parallel capture sample: two capture blocks plus the output queue. */
		common_pool(raw_bytes, 2U + VCAP_OUTPUT_DEPTH + THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT),
		/* Camera, mirror and test pattern sources stay at 640x480. */
		common_pool(yuv_bytes, 6U + VPE_MIRROR_BUFFER_COUNT +
			DISPLAY_TEST_PATTERN_BUFFER_COUNT),
		/* Two TDC coefficient tables, two correction banks and GFX scratch. */
		common_pool(TDC_TABLE_BYTES, 5),
		/* IVE pseudo color: 256-byte Y LUT and tightly packed Y output. */
		common_pool(256, 1),
		common_pool(RAW_ACTIVE_W * RAW_ACTIVE_H, 1),
		/* All LCD0 sources share one 1280x480 pool for writing and scanout. */
		common_pool(MIPI_NV12_BYTES + DBGINFO_BUFSIZE(), MIPI_POOL_BLOCKS)
	} };
	return hd_common_mem_init(&mem_cfg);
}

HD_RESULT mem_exit(void)
{
	return hd_common_mem_uninit();
}
