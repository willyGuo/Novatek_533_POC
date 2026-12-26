#ifndef PIPELINE_EXPORT_EXPORT_STATUS_H
#define PIPELINE_EXPORT_EXPORT_STATUS_H

enum { RAW_STAGE_COUNT = 3 };

typedef struct {
    int capture_busy;
    int active;
    unsigned long long saved, skipped, target_frames;
    const char *reason; /* Recording stop reasons are string literals. */
} RAW_EXPORT_STATUS;

RAW_EXPORT_STATUS raw_export_status(void);
int raw_recording_is_busy(void);
void raw_recording_print_status(void);

#endif
