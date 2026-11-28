#include "cdc.h"

#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "hdal.h"
#include "UVAC.h"
#include "vendor_common.h"
#include "kwrap/util.h"

/* Keep the DMA buffer sizes used by this SDK's uvc_cam CDC example. */
#define CDC_BUFFER_SIZE (512U * 1024U)
#define CDC_READ_TIMEOUT_MS 100
#define CDC_WRITE_TIMEOUT_MS 1000

typedef struct {
	uintptr_t pa;
	void *va;
} CDC_BUFFER;

static CDC_BUFFER g_read_buffer;
static CDC_BUFFER g_write_buffer;
static pthread_t g_thread;
static pthread_mutex_t g_write_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_stop_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_stop = 1;
static int g_started;
static CDC_RECEIVE_CB g_receive;
static void *g_context;

/* USB CDC line coding has exactly seven bytes on the wire. */
static BOOL cdc_request(CDC_COM_ID id, UINT8 code, UINT8 *data, UINT32 *size)
{
	static const UINT8 coding[7] = {0x00, 0xc2, 0x01, 0x00, 0, 0, 8};
	(void)id;
	if (size == NULL)
		return FALSE;
	switch (code) {
	case 0x21: /* GET_LINE_CODING: 115200, 8N1. */
		if (data == NULL)
			return FALSE;
		memcpy(data, coding, sizeof(coding));
		*size = sizeof(coding);
		return TRUE;
	case 0x20: /* SET_LINE_CODING: USB transport has no physical UART baud. */
		return data != NULL && *size == sizeof(coding);
	case 0x22: /* SET_CONTROL_LINE_STATE (DTR/RTS). */
		return TRUE;
	default:
		return FALSE;
	}
}

static int cdc_should_stop(void)
{
	int stop;
	pthread_mutex_lock(&g_stop_lock);
	stop = g_stop;
	pthread_mutex_unlock(&g_stop_lock);
	return stop;
}

static int cdc_write_locked(const unsigned char *data, size_t size)
{
	INT32 written;
	if (data == NULL || size == 0 || size > CDC_BUFFER_SIZE ||
	    g_write_buffer.va == NULL || cdc_should_stop())
		return -1;
	memcpy(g_write_buffer.va, data, size);
	if (hd_common_mem_flush_cache(g_write_buffer.va, (UINT32)size) != HD_OK)
		return -1;
	written = UVAC_WriteCdcData(CDC_COM_1ST, (void *)g_write_buffer.pa,
		(UINT32)size, CDC_WRITE_TIMEOUT_MS);
	/* Follow uvc_cam: success is the transferred byte count. */
	if (written != (INT32)size) {
		printf("CDC write failed: expected %u, got %d\n",
			(unsigned int)size, (int)written);
		return -1;
	}
	return 0;
}

int cdc_write(const unsigned char *data, size_t size)
{
    int ret;
    pthread_mutex_lock(&g_write_lock);
    ret=cdc_write_locked(data,size);
    pthread_mutex_unlock(&g_write_lock);
    return ret;
}

static void *cdc_worker(void *arg)
{
	(void)arg;
	while (!cdc_should_stop()) {
		INT32 received = UVAC_ReadCdcData(CDC_COM_1ST,
			(void *)g_read_buffer.pa, CDC_BUFFER_SIZE, CDC_READ_TIMEOUT_MS);

		if (cdc_should_stop())
			break;
		if (received <= 0) {
			/* The host may not have opened its COM port yet. */
			vos_util_delay_ms(10);
			continue;
		}
		if ((UINT32)received > CDC_BUFFER_SIZE) {
			printf("CDC invalid receive length %d\n", (int)received);
			break;
		}
		if (vendor_common_mem_cache_sync(g_read_buffer.va, (UINT32)received,
			VENDOR_COMMON_MEM_DMA_FROM_DEVICE) != HD_OK) {
			printf("CDC receive cache sync failed\n");
			break;
		}
		if (g_receive(g_context, g_read_buffer.va, (size_t)received) != 0)
			vos_util_delay_ms(10);
	}
	return NULL;
}

int cdc_prepare(void)
{
	if (g_read_buffer.va != NULL || g_write_buffer.va != NULL)
		return -1;
	if (hd_common_mem_alloc("cdc_read", &g_read_buffer.pa,
		&g_read_buffer.va, CDC_BUFFER_SIZE, DDR_ID0) != HD_OK)
		return -1;
	if (hd_common_mem_alloc("cdc_write", &g_write_buffer.pa,
		&g_write_buffer.va, CDC_BUFFER_SIZE, DDR_ID0) != HD_OK) {
		cdc_release();
		return -1;
	}
	UVAC_SetConfig(UVAC_CONFIG_CDC_PSTN_REQUEST_CB, (ULONG)cdc_request);
	UVAC_SetConfig(UVAC_CONFIG_CDC_ENABLE, TRUE);
	return 0;
}

int cdc_start(CDC_RECEIVE_CB receive, void *context)
{
	int ret;
	if (g_started || receive == NULL || g_read_buffer.va == NULL ||
	    g_write_buffer.va == NULL)
		return -1;
	g_receive = receive;
	g_context = context;
	pthread_mutex_lock(&g_stop_lock);
	g_stop = 0;
	pthread_mutex_unlock(&g_stop_lock);
	ret = pthread_create(&g_thread, NULL, cdc_worker, NULL);
	if (ret != 0) {
		pthread_mutex_lock(&g_stop_lock);
		g_stop = 1;
		pthread_mutex_unlock(&g_stop_lock);
		printf("Create CDC thread failed=%d\n", ret);
		return -1;
	}
	g_started = 1;
	return 0;
}

int cdc_stop(void)
{
	int ret;
	if (!g_started)
		return 0;
	pthread_mutex_lock(&g_stop_lock);
	g_stop = 1;
	pthread_mutex_unlock(&g_stop_lock);
	UVAC_AbortCdcRead(CDC_COM_1ST);
	ret = pthread_join(g_thread, NULL);
	if (ret != 0) {
		printf("Join CDC thread failed=%d\n", ret);
		return -1;
	}
	pthread_mutex_lock(&g_write_lock);
    pthread_mutex_unlock(&g_write_lock); /* Drain any outstanding TX before UVAC close/free. */
	g_started = 0;
	g_receive = NULL;
	g_context = NULL;
	return 0;
}

int cdc_release(void)
{
	int ret = 0;
	if (g_started)
		return -1;
	if (g_write_buffer.va != NULL) {
		if (hd_common_mem_free(g_write_buffer.pa, g_write_buffer.va) != HD_OK)
			ret = -1;
		else
			memset(&g_write_buffer, 0, sizeof(g_write_buffer));
	}
	if (g_read_buffer.va != NULL) {
		if (hd_common_mem_free(g_read_buffer.pa, g_read_buffer.va) != HD_OK)
			ret = -1;
		else
			memset(&g_read_buffer, 0, sizeof(g_read_buffer));
	}
	return ret;
}
