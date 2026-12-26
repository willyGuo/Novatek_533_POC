#ifndef VIRTUAL_COM_H
#define VIRTUAL_COM_H
#include <stddef.h>
#include <stdint.h>

int virtual_com_start(void);
void virtual_com_stop(void);
void virtual_com_link_up(void);
void virtual_com_link_down(void);
int virtual_com_receive(void *context, const unsigned char *data, size_t size);
int virtual_com_ready(void);
int virtual_com_upload_busy(void);
uint32_t virtual_com_capture_id(void);
uint32_t virtual_com_session(void);
void virtual_com_event(uint32_t request_id, const char *json);
enum {
    VCOM_RAW_LINK_LOST = -1,
    VCOM_RAW_USB_WRITE_FAILED = -2,
    VCOM_RAW_ACK_TIMEOUT = -3,
    VCOM_RAW_PC_REJECTED = -4,
    VCOM_RAW_INVALID = -5,
    VCOM_RAW_RETRY = -6,
};
/* Background RAW sender only. Wait for the PC to acknowledge the verified payload. */
int virtual_com_raw(uint32_t request_id, uint32_t session_id, uint32_t link_session, const char *kind,
    const char *stage, const char *filename, uint64_t frame_index, uint64_t timestamp_us,
    const unsigned char *data, size_t size, unsigned width, unsigned height, int allow_retry);
#endif
