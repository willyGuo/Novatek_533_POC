#ifndef UVC_OUTPUT_H
#define UVC_OUTPUT_H

#include <pthread.h>
#include <stdint.h>

#include "hdal.h"

#define UVC_TRANSFER_BUFFER_COUNT 2U

typedef struct {
	uintptr_t pa, va;
	UINT32 size;
	UINT64 timestamp;
	UINT32 host_session;
} UVC_TRANSFER_BUFFER;

typedef struct {
	HD_PATH_ID enc_path;
	UINT32 width;
	UINT32 height;
	UINT32 fps;
	pthread_t encoder_thread_id, usb_thread_id;
	int encoder_thread_started, usb_thread_started;
	int exit_requested, host_streaming;
	UINT32 host_session;
	int encoder_started;
	int uvac_opened;
	int cdc_prepared;
	uintptr_t uvac_pa;
	uintptr_t uvac_va;
	UINT32 uvac_size;
	UINT32 frame_size;
	UVC_TRANSFER_BUFFER transfer[UVC_TRANSFER_BUFFER_COUNT];
	unsigned int transfer_head, transfer_count;
	int uvac_frame_pending, bitstream_held;
	HD_VIDEOENC_BS held_bitstream;
	unsigned long long pulled, released, release_errors, wait_errors, queue_drops;
	uintptr_t encoder_va;
	UINT32 encoder_map_size;
	int failed;
	/* Protected by g_uvc_transfer_lock; only one YUV may await JPEG output. */
	int jpeg_pending, jpeg_done;
	UINT64 jpeg_timestamp, jpeg_last_timestamp;
	unsigned long long jpeg_completed, jpeg_unmatched, jpeg_wait_timeouts;
} UVC_OUTPUT;

HD_RESULT uvc_output_open(UVC_OUTPUT *output, UINT32 width, UINT32 height,
	UINT32 fps, UINT32 isp_id);
HD_RESULT uvc_output_start(UVC_OUTPUT *output);
void uvc_output_request_stop(UVC_OUTPUT *output);
HD_RESULT uvc_output_push_frame(UVC_OUTPUT *output, HD_VIDEO_FRAME *frame);
HD_RESULT uvc_output_stop(UVC_OUTPUT *output);
HD_RESULT uvc_output_close(UVC_OUTPUT *output);
HD_RESULT uvc_output_request_mjpeg_snapshot(UVC_OUTPUT *output,
	const char *file_path);

#endif
