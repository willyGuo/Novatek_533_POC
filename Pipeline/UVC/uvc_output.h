#ifndef UVC_OUTPUT_H
#define UVC_OUTPUT_H

#include <pthread.h>
#include <stdint.h>
#include <time.h>

#include "hdal.h"

#define UVC_TRANSFER_BUFFER_COUNT 2U

typedef struct {
	uintptr_t pa, va;
	UINT32 size;
	UINT64 timestamp;
	UINT32 host_session;
} UVC_TRANSFER_BUFFER;

typedef enum {
	UVC_JPEG_IDLE,
	UVC_JPEG_WAITING,
	UVC_JPEG_DONE
} UVC_JPEG_STATE;

/* Cumulative since encoder start, across host reconnects. JPEG totals include
 * matched, released results even if preview was dropped. USB totals cover
 * successful UVAC waits, which do not confirm reception by the host. */
typedef struct {
	UINT64 jpeg_submitted, jpeg_completed;
	UINT64 jpeg_us, jpeg_max_us, jpeg_bytes, jpeg_max_bytes;
	UINT64 queue_full, usb_queued, usb_done;
	UINT64 usb_us, usb_max_us, usb_errors;
} UVC_OUTPUT_STATS;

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
	UINT32 frame_size;
	UVC_TRANSFER_BUFFER transfer[UVC_TRANSFER_BUFFER_COUNT];
	unsigned int transfer_head, transfer_count;
	int uvac_frame_pending, bitstream_held;
	HD_VIDEOENC_BS held_bitstream;
	uintptr_t encoder_va;
	UINT32 encoder_map_size;
	/* Protected by g_uvc_transfer_lock; only one YUV may await JPEG output. */
	UVC_JPEG_STATE jpeg_state;
	UINT64 jpeg_timestamp;
	UINT32 jpeg_host_session;
	struct timespec jpeg_deadline;
	UINT64 jpeg_started_us;
	UVC_OUTPUT_STATS stats;
} UVC_OUTPUT;

HD_RESULT uvc_output_open(UVC_OUTPUT *output, UINT32 width, UINT32 height,
	UINT32 fps, UINT32 isp_id);
HD_RESULT uvc_output_start(UVC_OUTPUT *output);
void uvc_output_request_stop(UVC_OUTPUT *output);
void uvc_output_get_stats(UVC_OUTPUT *output, UVC_OUTPUT_STATS *stats);
/* Snapshot the current host before display processing. A zero session means
 * no preview is requested. Output failure is reported separately. */
HD_RESULT uvc_output_host_session(UVC_OUTPUT *output, UINT32 *session);
/* One producer. A submitted YUV remains owned until wait succeeds or Stop
 * stops the encoder. The blocking entry point submits and waits together. */
HD_RESULT uvc_output_submit_frame(UVC_OUTPUT *output, HD_VIDEO_FRAME *frame, UINT32 host_session);
HD_RESULT uvc_output_wait_frame(UVC_OUTPUT *output);
HD_RESULT uvc_output_push_frame(UVC_OUTPUT *output, HD_VIDEO_FRAME *frame, UINT32 host_session);
HD_RESULT uvc_output_stop(UVC_OUTPUT *output);
HD_RESULT uvc_output_close(UVC_OUTPUT *output);

#endif
