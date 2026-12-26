#ifndef PIPELINE_EXPORT_EXPORT_STATE_H
#define PIPELINE_EXPORT_EXPORT_STATE_H

#include "../liveview_internal.h"
#include "export_status.h"

typedef struct {
	pthread_t thread_id;
	pthread_mutex_t lock;
	pthread_cond_t cond;
	unsigned char *input_buffer;
	unsigned char *corrected_buffer;
	int corrected_q3;
	unsigned char *agc_output_buffer;
	UINT32 snapshot_id;
    uint32_t request_id, capture_id, link_session, stage_mask;
    UINT64 timestamp_us;
	int thread_created;
	int exit_requested;
	int pending;
	int busy;
} SNAPSHOT_WRITER;

/* Protected by g_snapshot_writer.lock. The RAW worker checks active
 * atomically before locking, then reserves input_buffer until PC ACK. */
typedef struct {
	int active, job, type;
	UINT64 started_ms;
	unsigned long long target_frames;
	unsigned long long saved, skipped, sequence;
	char path[160];
    uint32_t request_id, capture_id, link_session;
    UINT64 timestamp_us;
    int event_pending;
    int bpr_capture;
	const char *reason;
} RAW_RECORDING;

extern RAW_RECORDING g_raw_recording;
extern SNAPSHOT_WRITER g_snapshot_writer;

/* Private helpers shared by the RAW export workers. */
void raw_recording_stop_locked(const char *reason);
void raw_recording_finish_bpr_locked(void);
void record_event_json(char *out,size_t size);
const char *raw_recording_transfer_error(int result);
int raw_recording_send(uint32_t request_id);
const char *raw_stage_name(int stage);
int raw_capture_start_check_locked(int stage);
int snapshot_write_job(UINT32 id);

#endif
