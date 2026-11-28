#ifndef DRIVER_CDC_H
#define DRIVER_CDC_H

#include <stddef.h>

typedef int (*CDC_RECEIVE_CB)(void *context, const unsigned char *data,
	size_t size);

/* Single USB device. Lifecycle calls must be serialized by its owner.
 * prepare before UVAC_GetNeedMemSize/Open; start after UVAC_Open;
 * stop before UVAC_Close; release after UVAC_Close.
 */
int cdc_prepare(void);
int cdc_start(CDC_RECEIVE_CB receive, void *context);
int cdc_stop(void);
int cdc_release(void);
/* Thread-safe synchronous TX; stop drains any outstanding write before returning. */
int cdc_write(const unsigned char *data, size_t size);

#endif
