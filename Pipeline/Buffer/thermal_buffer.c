/**
	@brief Thermal camera thermal buffer.

	@file thermal_buffer.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "raw_buffer.h"
#include "thermal_buffer.h"
#include "../../Correction/FFC/ffc.h"
#include "../../Correction/NUC/nuc.h"
#include "../../Correction/TDC/tdc_files.h"
#include "vendor_gfx.h"

typedef enum {
	THERMAL_ZERO,
	THERMAL_UNITY_GAIN,
	THERMAL_SCALE_PLANE,
	THERMAL_GFX_OUTPUT
} THERMAL_BUFFER_INIT;

typedef struct {
	HD_COMMON_MEM_VB_BLK *blk;
	UINTPTR *pa, *va;
	const char *name;
	THERMAL_BUFFER_INIT init;
} THERMAL_BUFFER;

/* Bind both allocation and cleanup to the same stream-owned handles. */
static void thermal_frame_buffers(VIDEO_LIVEVIEW *stream, THERMAL_BUFFER *buffers)
{
#define THERMAL_FRAME(field, init) \
	{ &stream->thermal_##field##_blk, &stream->thermal_##field##_pa, \
	  &stream->thermal_##field##_va, #field, init }
#define THERMAL_SLOT(field) \
	{ &stream->thermal_##field.blk, &stream->thermal_##field.pa, \
	  &stream->thermal_##field.va, #field, THERMAL_GFX_OUTPUT }
	const THERMAL_BUFFER fixed[] = {
		THERMAL_SLOT(tdc_out),
		THERMAL_FRAME(k_frame, THERMAL_UNITY_GAIN),
		THERMAL_FRAME(b_plus, THERMAL_ZERO),
		THERMAL_FRAME(b_minus, THERMAL_ZERO),
		THERMAL_FRAME(nuc_minus, THERMAL_ZERO),
		THERMAL_FRAME(nuc_plus, THERMAL_ZERO),
		THERMAL_SLOT(nuc_out),
		THERMAL_FRAME(raw_scale, THERMAL_SCALE_PLANE),
		THERMAL_FRAME(ffc_b_minus, THERMAL_ZERO),
		THERMAL_FRAME(ffc_b_plus, THERMAL_ZERO),
		THERMAL_FRAME(nuc_ffc_minus, THERMAL_ZERO),
		THERMAL_SLOT(ffc_out),
		THERMAL_SLOT(lut_source),
		THERMAL_FRAME(agc_histogram_p1_p99_out, THERMAL_ZERO),
	};
#undef THERMAL_SLOT
#undef THERMAL_FRAME
	_Static_assert(sizeof(fixed) / sizeof(fixed[0]) == THERMAL_BUFFER_COUNT,
		"RAW pool must match the thermal buffer list");
	memcpy(buffers, fixed, sizeof(fixed));
	for (UINT32 i = 0; i < RAW_INPUT_SLOT_COUNT; ++i) {
		RAW_INPUT_SLOT *slot = &stream->raw_input_slots[i];
		buffers[THERMAL_BUFFER_COUNT + i] = (THERMAL_BUFFER){
			&slot->blk, &slot->pa, &slot->va, "RAW input", THERMAL_ZERO
		};
	}
}

static HD_RESULT init_thermal_frame_buffer(const THERMAL_BUFFER *buffer, UINT32 blk_size)
{
	/* Publish each successful step so Stop can unwind a partial initialization. */
	HD_COMMON_MEM_VB_BLK blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (!blk || blk == HD_COMMON_MEM_VB_INVALID_BLK) {
		printf("get %s block failed\n", buffer->name);
		return HD_ERR_NG;
	}
	*buffer->blk = blk;
	*buffer->pa = hd_common_mem_blk2pa(blk);
	if (!*buffer->pa) {
		printf("blk2pa %s failed\n", buffer->name);
		return HD_ERR_NG;
	}
	void *va = hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, *buffer->pa, blk_size);
	if (!va || (UINTPTR)va == (UINTPTR)-1) {
		printf("mmap %s failed\n", buffer->name);
		return HD_ERR_NG;
	}
	*buffer->va = (UINTPTR)va;

	if (buffer->init == THERMAL_SCALE_PLANE) {
		_Static_assert(RAW_SCALE_PLANE_BYTES <= VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT),
			"RAW scale allocation must hold the factor plane");
		memset(va, 16, RAW_SCALE_PLANE_BYTES);
		return hd_common_mem_cache_sync(va, RAW_SCALE_PLANE_BYTES, HD_COMMON_MEM_DMA_TO_DEVICE);
	}
	if (buffer->init == THERMAL_UNITY_GAIN) {
		UINT32 *gain = va;
		for (UINT32 i = 0; i < blk_size / sizeof(*gain); ++i)
			gain[i] = (NUC_GAIN_ONE << 16) | NUC_GAIN_ONE;
	} else if (buffer->init == THERMAL_ZERO) {
		memset(va, 0, blk_size);
	}
	/* The GFX output is overwritten in full before its first read. */
	return hd_common_mem_flush_cache(va, blk_size);
}

HD_RESULT init_thermal_frame(VIDEO_LIVEVIEW *p_stream)
{
	const UINT32 blk_size = VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT);
	THERMAL_BUFFER buffers[THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT];

	thermal_frame_buffers(p_stream, buffers);
	for (UINT32 i = 0; i < THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT; ++i) {
		HD_RESULT ret = init_thermal_frame_buffer(&buffers[i], blk_size);
		if (ret != HD_OK) {
			printf("init thermal buffer %u (%s) failed=%d\n", i, buffers[i].name, ret);
			return ret;
		}
	}
	p_stream->agc_weighted_worker = agc_weighted_worker_start(RAW_SIZE_W, RAW_SIZE_H);
	if (!p_stream->agc_weighted_worker) {
		printf("start RAW AGC LUT worker failed\n");
		return HD_ERR_NG;
	}
	p_stream->temporal_nr = temporal_nr_create(RAW_SIZE_W, RAW_SIZE_H);
	if (!p_stream->temporal_nr) {
		printf("allocate Temporal_NR history failed\n");
		return HD_ERR_NG;
	}
	/* Optional acceleration. The same kernels also run on RAW alone. */
	p_stream->nr_worker = nr_worker_start(RAW_SIZE_H);
	p_stream->weighted_tone_revision = 0;
	return HD_OK;
}

static HD_RESULT release_thermal_frame_buffer(UINTPTR *p_va,
	HD_COMMON_MEM_VB_BLK *p_blk, UINT32 blk_size, const char *name)
{
	HD_RESULT ret = HD_OK;

	if (*p_va != 0) {
		ret = hd_common_mem_munmap((void *)*p_va, blk_size);
		if (ret != HD_OK) {
			printf("munmap %s error=%d\n", name, ret);
			return ret;
		}
		*p_va = 0;
	}

	if (*p_blk != 0) {
		HD_RESULT release_ret = hd_common_mem_release_block(*p_blk);
		if (release_ret != HD_OK) {
			printf("release %s block error=%d\n", name, release_ret);
			return release_ret;
		}
		*p_blk = 0;
	}

	return ret;
}

HD_RESULT exit_thermal_frame(VIDEO_LIVEVIEW *p_stream)
{
	const UINT32 blk_size = VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT);
	THERMAL_BUFFER buffers[THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT];

	if (p_stream->raw_input_timestamp || p_stream->raw_input_count) {
		printf("RAWALL input still pending; retain thermal buffers\n");
		return HD_ERR_NG;
	}
	HD_RESULT ret = raw_cpu_unmap(p_stream);
	if (ret != HD_OK) return ret;

	agc_weighted_worker_stop(p_stream->agc_weighted_worker);
	p_stream->agc_weighted_worker = NULL;
	nr_worker_stop(p_stream->nr_worker);
	p_stream->nr_worker = NULL;
	temporal_nr_destroy(p_stream->temporal_nr);
	p_stream->temporal_nr = NULL;
	thermal_frame_buffers(p_stream, buffers);
	for (UINT32 i = 0; i < THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT; ++i) {
		const THERMAL_BUFFER *buffer = &buffers[i];
		ret = release_thermal_frame_buffer(buffer->va, buffer->blk, blk_size, buffer->name);
		if (ret != HD_OK) return ret;
		*buffer->pa = 0;
	}
	return HD_OK;
}
