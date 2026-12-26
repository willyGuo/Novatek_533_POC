#ifndef PIPELINE_BUFFER_RAW_BUFFER_H
#define PIPELINE_BUFFER_RAW_BUFFER_H

#include "../liveview_internal.h"

HD_RESULT raw_cpu_unmap(VIDEO_LIVEVIEW *stream);
HD_RESULT raw_cpu_open(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	RAW_CPU_READ *read, RAW_CPU_ACCESS access);
HD_RESULT raw_cpu_read_open(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	RAW_CPU_READ *read);
HD_RESULT raw_cpu_read_close(VIDEO_LIVEVIEW *stream, const RAW_CPU_READ *read);
const uint16_t *raw_active_row(const RAW_CPU_READ *read, UINT32 y);
void copy_active_rows(const RAW_CPU_READ *read, unsigned char *dst);
int copy_active_raw_frame(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	unsigned char *dst, size_t dst_size, int repair_copy);
void raw_cpu_output_frame(HD_VIDEO_FRAME *out, const HD_VIDEO_FRAME *in,
	HD_COMMON_MEM_VB_BLK blk, UINTPTR pa);

#endif
