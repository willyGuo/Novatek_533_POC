/**
	@brief Thermal camera raw buffer.

	@file raw_buffer.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "raw_buffer.h"
#include "../../Correction/BPR/bpr_table.h"
#include "../../Correction/FFC/ffc.h"
#include "../../Correction/NUC/nuc.h"
#include "../../Correction/TDC/tdc_files.h"

/* The RAW worker owns this temporary map. Keep it for retry if unmap fails. */
HD_RESULT raw_cpu_unmap(VIDEO_LIVEVIEW *stream)
{
	if (!stream->raw_read_map_va) return HD_OK;
	HD_RESULT ret = hd_common_mem_munmap((void *)stream->raw_read_map_va,
		stream->raw_read_map_size);
	if (ret == HD_OK) {
		stream->raw_read_map_va = 0;
		stream->raw_read_map_size = 0;
	}
	return ret;
}

static HD_RESULT raw_cpu_read_fixed(const HD_VIDEO_FRAME *frame, RAW_CPU_READ *read,
	UINTPTR pa, UINTPTR va, UINT32 plane_height, int sync_from_device)
{
	const UINT32 row_bytes = RAW_SIZE_W * sizeof(uint16_t);
	if (pa != frame->phy_addr[0] || !va || read->stride != row_bytes || plane_height != RAW_SIZE_H)
		return HD_ERR_NG;
	read->data = (const uint16_t *)va;
	return sync_from_device ? hd_common_mem_cache_sync((void *)va, row_bytes * RAW_SIZE_H,
		HD_COMMON_MEM_DMA_FROM_DEVICE) : HD_OK;
}

HD_RESULT raw_cpu_open(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	RAW_CPU_READ *read, RAW_CPU_ACCESS access)
{
	const int patch = access == RAW_CPU_PATCH;
	const UINT32 row_bytes = RAW_SIZE_W * sizeof(uint16_t);
	if (!stream || !frame || !frame->phy_addr[0] ||
	    frame->dim.w != RAW_SIZE_W || frame->dim.h != RAW_SIZE_H)
		return HD_ERR_NG;

	UINT32 stride = frame->loff[0];
	if (stride < row_bytes) stride *= sizeof(uint16_t);
	UINT32 plane_height = frame->ph[0] ? frame->ph[0] : frame->dim.h;
	if (stride < row_bytes || (stride & 1U) || plane_height < RAW_SIZE_H)
		return HD_ERR_NG;
	*read = (RAW_CPU_READ){ .stride = stride };

	/* Read only the address pair for the matching buffer. AGC output
	 * is still owned by the CPU; correction output was written by DMA. */
	const HD_COMMON_MEM_VB_BLK block = frame->blk;
	if (block) {
		/* A correction slot on loan belongs to the LUT worker. */
		if (access != RAW_CPU_READ_DMA && block == stream->thermal_lut_source.blk) return HD_ERR_NG;
		if (block == stream->thermal_agc_histogram_p1_p99_out_blk) {
			if (access != RAW_CPU_READ_DMA) return HD_ERR_NG;
			return raw_cpu_read_fixed(frame, read, stream->thermal_agc_histogram_p1_p99_out_pa,
				stream->thermal_agc_histogram_p1_p99_out_va, plane_height, 0);
		}
		if (block == stream->thermal_ffc_out.blk) read->correction = &stream->thermal_ffc_out;
		else if (block == stream->thermal_nuc_out.blk) read->correction = &stream->thermal_nuc_out;
		else if (block == stream->thermal_tdc_out.blk) read->correction = &stream->thermal_tdc_out;
		/* BPR already synchronized this fixed plane. No DMA writer runs
		 * between BPR and AGC. VCAP below gets a fresh cached mapping. */
		if (read->correction)
			return raw_cpu_read_fixed(frame, read, read->correction->pa,
				read->correction->va, plane_height, access != RAW_CPU_AFTER_BPR);
	}

	HD_RESULT ret = raw_cpu_unmap(stream);
	if (ret != HD_OK) return ret;
	UINTPTR map_pa = block ? hd_common_mem_blk2pa(block) : 0;
	if (!map_pa) map_pa = frame->phy_addr[0];
	if (frame->phy_addr[0] < map_pa) return HD_ERR_NG;
	UINTPTR offset = frame->phy_addr[0] - map_pa;
	UINT64 plane_size = (UINT64)stride * plane_height;
	if ((frame->phy_addr[0] & 1U) || (offset & 1U) || offset > UINT_MAX || plane_size > UINT_MAX - offset)
		return HD_ERR_NG;
	UINT32 map_size = (UINT32)(plane_size + offset);
	/* Sparse VCAP writes use a noncached map only for this lease. */
	UINTPTR va = (UINTPTR)hd_common_mem_mmap(patch ?
		HD_COMMON_MEM_MEM_TYPE_NONCACHE : HD_COMMON_MEM_MEM_TYPE_CACHE, map_pa, map_size);
	if (!va || va == (UINTPTR)-1) return HD_ERR_NG;
	stream->raw_read_map_va = va;
	stream->raw_read_map_size = map_size;
	ret = patch ? HD_OK : hd_common_mem_cache_sync((void *)va, map_size, HD_COMMON_MEM_DMA_FROM_DEVICE);
	if (ret != HD_OK) {
		raw_cpu_unmap(stream);
		return ret;
	}
	read->temporary = 1;
	read->data = (const uint16_t *)(va + offset);
	return HD_OK;
}

HD_RESULT raw_cpu_read_open(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	RAW_CPU_READ *read)
{
	return raw_cpu_open(stream, frame, read, RAW_CPU_READ_DMA);
}

HD_RESULT raw_cpu_read_close(VIDEO_LIVEVIEW *stream, const RAW_CPU_READ *read)
{
	return read->temporary ? raw_cpu_unmap(stream) : HD_OK;
}

const uint16_t *raw_active_row(const RAW_CPU_READ *read, UINT32 y)
{
	return (const uint16_t *)((const uint8_t *)read->data +
		(size_t)(RAW_ACTIVE_Y + y) * read->stride) + RAW_ACTIVE_X;
}

void copy_active_rows(const RAW_CPU_READ *read, unsigned char *dst)
{
	const size_t row_bytes = RAW_ACTIVE_W * sizeof(uint16_t);
	if (read->stride == row_bytes) {
		memcpy(dst, raw_active_row(read, 0), SNAPSHOT_FRAME_BYTES);
		return;
	}
	for (UINT32 y = 0; y < RAW_ACTIVE_H; ++y)
		memcpy(dst + (size_t)y * row_bytes, raw_active_row(read, y), row_bytes);
}

int copy_active_raw_frame(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	unsigned char *dst, size_t dst_size, int repair_copy)
{
	RAW_CPU_READ read;
	if (!dst || dst_size < SNAPSHOT_FRAME_BYTES || (repair_copy && ((UINTPTR)dst & 1U)) ||
	    raw_cpu_read_open(stream, frame, &read) != HD_OK)
		return -1;
	copy_active_rows(&read, dst);
	if (raw_cpu_read_close(stream, &read) != HD_OK) return -1;
	/* Preserve Original and calibration RAW without feeding repaired values
	 * into the live correction pipeline. Only the packed copy is modified. */
	if (repair_copy) bpr_apply((uint16_t *)dst, RAW_ACTIVE_W);
	return 0;
}

void raw_cpu_output_frame(HD_VIDEO_FRAME *out, const HD_VIDEO_FRAME *in,
	HD_COMMON_MEM_VB_BLK blk, UINTPTR pa)
{
	*out = *in;
	out->phy_addr[0] = pa;
	out->blk = blk;
	out->loff[0] = RAW_SIZE_W * sizeof(uint16_t);
	out->ph[0] = RAW_SIZE_H;
}
