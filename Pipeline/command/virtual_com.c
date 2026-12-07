#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "virtual_com.h"
#include "vcom_protocol.h"
#include "command.h"
#include "application_command.h"
#include "cfg_upload.h"
#include "dfu_update.h"
#include "../../Driver/CDC/cdc.h"
#include "../../Config/app_config.h"
#include "../../Config/hardware_config.h"
#include "../../Correction/BPR/bpr.h"
#include "../../Correction/FFC/ffc_files.h"
#include "../../Correction/NUC/nuc_files.h"
#include "../../Device/SensorTemp/sensor_temp.h"
#include "../liveview.h"
#include "../../app.h"
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <time.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdarg.h>

#define QUEUE_SIZE 8U
#define NUC_IDLE_TIMEOUT_SEC 900
#ifndef VCOM_ACK_TIMEOUT_SEC
#define VCOM_ACK_TIMEOUT_SEC 10
#endif
typedef struct { char line[COMMAND_LINE_MAX+1]; uint32_t link; } REQUEST;
static REQUEST requests[QUEUE_SIZE];
static size_t head, count;
static pthread_t worker;
static pthread_mutex_t state_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t tx_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t raw_lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t request_cond=PTHREAD_COND_INITIALIZER;
static pthread_cond_t ack_cond=PTHREAD_COND_INITIALIZER;
static int started, stopping, linked, negotiated;
static int upload_busy;
static uint32_t link_epoch, stream_epoch, transfer_counter, capture_counter;
static uint32_t ack_transfer, ack_epoch;
static int ack_result, accept_ack, accept_retry;
static COMMAND_STATE receive_state;
/* Owned by the command worker. The calibration must not survive a link change. */
static uint32_t nuc_epoch;
static time_t nuc_activity;
static int dfu_reboot_requested;

static int device_write(void *context,const unsigned char *data,size_t size)
{ (void)context; return cdc_write(data,size); }
static int send_frame(unsigned type,uint32_t id,uint32_t transfer,uint32_t sequence,const void *data,size_t size)
{
    int ret;
    pthread_mutex_lock(&tx_lock);
    ret=vcom_write_frame(device_write,NULL,type,id,transfer,sequence,data,size);
    pthread_mutex_unlock(&tx_lock);
    return ret;
}
static int response(uint32_t id,const char *json)
{ return send_frame(VCOM_RESPONSE,id,0,0,json,strlen(json)); }
static void error_response(uint32_t id,const char *code)
{
    char json[192];
    snprintf(json,sizeof(json),"{\"ok\":false,\"error\":\"%s\"}",code);
    response(id,json);
}
void virtual_com_event(uint32_t id,const char *json)
{
    if (virtual_com_ready()) send_frame(VCOM_EVENT,id,0,0,json,strlen(json));
}
int virtual_com_ready(void)
{
    int ready;
    pthread_mutex_lock(&state_lock);
    ready=started && !stopping && linked && negotiated;
    pthread_mutex_unlock(&state_lock);
    return ready;
}
int virtual_com_upload_busy(void)
{
    int busy;pthread_mutex_lock(&state_lock);busy=upload_busy;pthread_mutex_unlock(&state_lock);return busy;
}
static void set_upload_busy(int busy)
{ pthread_mutex_lock(&state_lock);upload_busy=busy;pthread_mutex_unlock(&state_lock); }
static int raw_session_result(uint32_t epoch)
{
    pthread_mutex_lock(&state_lock);
    int result = VCOM_RAW_LINK_LOST;
    if (started && !stopping && linked && negotiated && epoch == stream_epoch)
        result = ack_result < 0 ? ack_result : 0;
    pthread_mutex_unlock(&state_lock);
    return result;
}
uint32_t virtual_com_capture_id(void)
{
    uint32_t id;
    pthread_mutex_lock(&state_lock);
    id=++capture_counter; if (!id) id=++capture_counter;
    pthread_mutex_unlock(&state_lock);
    return id;
}
uint32_t virtual_com_session(void)
{
    uint32_t epoch;
    pthread_mutex_lock(&state_lock); epoch=stream_epoch; pthread_mutex_unlock(&state_lock);
    return epoch;
}
void virtual_com_link_up(void)
{
    pthread_mutex_lock(&state_lock);
    linked=1; negotiated=0; ++link_epoch; ++stream_epoch;
    command_reset(&receive_state); /* CDC worker is not started yet. */
    pthread_mutex_unlock(&state_lock);
}
void virtual_com_link_down(void)
{
    pthread_mutex_lock(&state_lock);
    linked=negotiated=0; ++stream_epoch;
    ack_result=VCOM_RAW_LINK_LOST; pthread_cond_broadcast(&ack_cond);
    pthread_cond_broadcast(&request_cond);
    pthread_mutex_unlock(&state_lock);
    liveview_remote_bpr_cancel();
}

int virtual_com_raw(uint32_t id,uint32_t session,uint32_t expected_epoch,const char *kind,const char *stage,
    const char *filename,uint64_t index,uint64_t timestamp,const unsigned char *data,
    size_t size,unsigned width,unsigned height,int allow_retry)
{
    char json[640];
    uint32_t epoch,transfer,sequence=0,crc=0;
    int ret, wait_ret=0;
    struct timespec deadline;
    if (!data || !width || !height || size!=(size_t)width*height*2U) return VCOM_RAW_INVALID;
    /* One bounded RAW job at a time, independent of command replies. */
    pthread_mutex_lock(&raw_lock);
    pthread_mutex_lock(&state_lock);
    epoch=expected_epoch;
    transfer=++transfer_counter; if (!transfer) transfer=++transfer_counter;
    ack_transfer=transfer; ack_epoch=epoch; ack_result=0; accept_ack=0;
    accept_retry=allow_retry;
    pthread_mutex_unlock(&state_lock);
    ret = raw_session_result(epoch);
    if (ret) goto done;
    snprintf(json,sizeof(json),
        "{\"kind\":\"%s\",\"stage\":\"%s\",\"filename\":\"%s\",\"session_id\":%u,\"link_session\":%u,"
        "\"frame_index\":%llu,\"timestamp_us\":%llu,\"width\":%u,\"height\":%u,"
        "\"bytes\":%llu,\"format\":\"u16le\",\"container_bits\":16,\"sensor_bits\":12}",
        kind,stage,filename,session,epoch,(unsigned long long)index,(unsigned long long)timestamp,
        width,height,(unsigned long long)size);
    if (send_frame(VCOM_RAW_BEGIN,id,transfer,sequence++,json,strlen(json))) goto write_failed;
    for (size_t offset=0;offset<size;) {
        size_t chunk=size-offset;
        if (chunk>VCOM_RAW_CHUNK) chunk=VCOM_RAW_CHUNK;
        ret = raw_session_result(epoch);
        if (ret) goto done;
        if (send_frame(VCOM_RAW_DATA,id,transfer,sequence++,data+offset,chunk)) goto write_failed;
        crc=vcom_crc32(crc,data+offset,chunk); offset+=chunk;
    }
    snprintf(json,sizeof(json),"{\"bytes\":%llu,\"crc32\":%u}",(unsigned long long)size,crc);
    ret = raw_session_result(epoch);
    if (ret) goto done;
    pthread_mutex_lock(&state_lock); accept_ack=1; pthread_mutex_unlock(&state_lock);
    if (send_frame(VCOM_RAW_END,id,transfer,sequence++,json,strlen(json))) goto write_failed;
    if (clock_gettime(CLOCK_REALTIME,&deadline)) { ret=VCOM_RAW_ACK_TIMEOUT; goto done; }
    deadline.tv_sec+=VCOM_ACK_TIMEOUT_SEC;
    pthread_mutex_lock(&state_lock);
    while (!ack_result && !stopping && linked && epoch==stream_epoch && !wait_ret)
        wait_ret=pthread_cond_timedwait(&ack_cond,&state_lock,&deadline);
    if (stopping || !linked || epoch!=stream_epoch) ret=VCOM_RAW_LINK_LOST;
    else if (ack_result<0) ret=ack_result;
    else ret=ack_result==1 ? 0 : VCOM_RAW_ACK_TIMEOUT;
    pthread_mutex_unlock(&state_lock);
    goto done;
write_failed:
    ret=VCOM_RAW_USB_WRITE_FAILED;
done:
    if (ret) printf("Virtual COM RAW failed: capture=%u transfer=%u packet=%u result=%d\n",
        session,transfer,sequence ? sequence-1 : 0,ret);
    pthread_mutex_lock(&state_lock);
    ack_transfer=0; accept_ack=0; accept_retry=0;
    pthread_mutex_unlock(&state_lock);
    pthread_mutex_unlock(&raw_lock);
    return ret;
}

static int number(const char *text,uint32_t *value)
{
    char *end; unsigned long long n;
    if (!text || !*text || *text=='-') return -1;
    errno=0; n=strtoull(text,&end,10);
    if (errno || *end || n>UINT_MAX) return -1;
    *value=(uint32_t)n; return 0;
}
static int stage_number(const char *name)
{
    if (!name || !strcmp(name,"all")) return -1;
    if (!strcmp(name,"original")) return 0;
    if (!strcmp(name,"corrected")) return 1;
    if (!strcmp(name,"agc")) return 2;
    if (!strcmp(name,"dns")) return 3;
    return -2;
}
static const char *raw_start_error(int result)
{
    switch (result) {
    case LIVEVIEW_RAW_START_AGC_DISABLED: return "RAW_AGC_DISABLED";
    case LIVEVIEW_RAW_START_DENOISE_DISABLED: return "RAW_DENOISE_DISABLED";
    case LIVEVIEW_RAW_START_BUSY: return "RAW_CAPTURE_BUSY";
    case LIVEVIEW_RAW_START_SHUTTER_CLOSED: return "BPR_SHUTTER_CLOSED";
    case LIVEVIEW_RAW_START_DPC_BYPASS_FAILED: return "BPR_DPC_BYPASS_FAILED";
    case LIVEVIEW_RAW_START_UNAVAILABLE: return "RAW_LIVEVIEW_UNAVAILABLE";
    default: return "BAD_RAW_REQUEST";
    }
}
static void cancel_nuc(void);

static void touch_nuc(void)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    nuc_activity = now.tv_sec;
}

static void execute_file(uint32_t id,char *arguments)
{
    char *save=NULL,*action=strtok_r(arguments," \t",&save);
    const char *error=NULL;
    char json[2U * FILE_DOWNLOAD_CHUNK + 256U];
    if (!action) { error_response(id,"BAD_FILE_REQUEST");return; }
    if (!strcmp(action,"BEGIN") || !strcmp(action,"GET")) {
        int download = !strcmp(action, "GET");
        char *kind = strtok_r(NULL," \t",&save);
        uint32_t size=0,crc=0,token;
        if (!kind || (!download && (number(strtok_r(NULL," \t",&save),&size) ||
                                    number(strtok_r(NULL," \t",&save),&crc))) ||
            strtok_r(NULL," \t",&save)) { error_response(id,"BAD_FILE_REQUEST");return; }
        liveview_control_lock();
        int nuc_pair = !download && !strcmp(kind, "nuc_kb");
        if (nuc_epoch && !nuc_pair)
            error = "NUC_BUSY";
        else if (nuc_epoch && nuc_calibration_phase() != NUC_WAIT_PAIR)
            error = "NUC_WRONG_PHASE";
        else if (cfg_upload_active() || (!nuc_epoch && liveview_remote_capture_busy()))
            error=download ? "DOWNLOAD_OR_CAPTURE_BUSY" : "UPLOAD_OR_CAPTURE_BUSY";
        else {
            pthread_mutex_lock(&state_lock);
            token=++transfer_counter;if (!token) token=++transfer_counter;
            upload_busy=1;pthread_mutex_unlock(&state_lock);
            if (download)
                error = file_download_begin(kind, virtual_com_session(), token);
            else
                error = cfg_upload_begin(kind, size, crc, virtual_com_session(), token);
            if (error) set_upload_busy(0);
        }
        liveview_control_unlock();
        if (error) { error_response(id,error);return; }
        const CFG_UPLOAD_INFO *info=cfg_upload_info();
        if (download) {
            snprintf(json,sizeof(json),"{\"ok\":true,\"download_id\":%u,\"chunk\":%u,\"path\":\"%s\",\"bytes\":%u}",
                info->id,FILE_DOWNLOAD_CHUNK,info->target,info->size);
        } else {
            snprintf(json,sizeof(json),"{\"ok\":true,\"upload_id\":%u,\"chunk\":%u,\"path\":\"%s\"}",
                info->id,CFG_UPLOAD_CHUNK,info->target);
        }
    } else if (!strcmp(action,"DATA")) {
        char *text_id=strtok_r(NULL," \t",&save),*text_sequence=strtok_r(NULL," \t",&save),*hex=strtok_r(NULL," \t",&save);
        uint32_t token,sequence;
        if (number(text_id,&token) || number(text_sequence,&sequence) || !hex || strtok_r(NULL," \t",&save)) { error_response(id,"BAD_FILE_REQUEST");return; }
        error=cfg_upload_data(token,sequence,hex,virtual_com_session());
        set_upload_busy(cfg_upload_active());
        if (error) { error_response(id,error);return; }
        const CFG_UPLOAD_INFO *info=cfg_upload_info();
        snprintf(json,sizeof(json),"{\"ok\":true,\"upload_id\":%u,\"received\":%u,\"next_sequence\":%u}",info->id,info->received,info->sequence);
    } else if (!strcmp(action,"READ")) {
        uint32_t token,sequence;
        char hex[2U * FILE_DOWNLOAD_CHUNK + 1U];
        if (number(strtok_r(NULL," \t",&save),&token) ||
            number(strtok_r(NULL," \t",&save),&sequence) ||
            strtok_r(NULL," \t",&save)) { error_response(id,"BAD_FILE_REQUEST");return; }
        error=file_download_read(token,sequence,virtual_com_session(),hex);
        set_upload_busy(cfg_upload_active());
        if (error) { error_response(id,error);return; }
        const CFG_UPLOAD_INFO *info=cfg_upload_info();
        snprintf(json,sizeof(json),"{\"ok\":true,\"download_id\":%u,\"sequence\":%u,\"received\":%u,\"hex\":\"%s\"}",
            info->id,sequence,info->received,hex);
    } else if (!strcmp(action,"END") || !strcmp(action,"DONE")) {
        int download = !strcmp(action,"DONE");
        uint32_t token;char *text_id=strtok_r(NULL," \t",&save);
        if (number(text_id,&token) || strtok_r(NULL," \t",&save)) { error_response(id,"BAD_FILE_REQUEST");return; }
        CFG_UPLOAD_INFO info=*cfg_upload_info();
        int dpc = info.kind && !strcmp(info.kind, "dpc");
        int nuc_kb = info.kind && !strcmp(info.kind, "nuc_kb");
        int shading = info.kind && !strcmp(info.kind, "ffc_shading");
        int activate_nuc = nuc_kb && nuc_epoch;
        const char *apply = "restart";
        liveview_control_lock();
        error = download ? file_download_end(token, virtual_com_session()) :
            cfg_upload_end(token, virtual_com_session(), activate_nuc);
        if (!download && !error && (activate_nuc || shading)) {
            apply = activate_nuc || ffc_shading_is_ready() ? "loaded" :
                liveview_is_running() ? "reload_failed" : "next_liveview";
        } else if (!download && !error && (dpc || nuc_kb)) {
            int reload = liveview_reload_uploaded_table(dpc);
            apply = reload == 0 ? "loaded" : reload > 0 ? "next_liveview" : "reload_failed";
        }
        set_upload_busy(cfg_upload_active());
        liveview_control_unlock();
        if (!download && activate_nuc && !cfg_upload_active()) {
            /* A bad payload was discarded before install. Keep the collected samples for a new upload. */
            if (error && strcmp(error, "UPLOAD_LENGTH_OR_CRC"))
                cancel_nuc();
            else if (!error)
                nuc_epoch = 0;
        }
        if (error) { error_response(id,error);return; }
        if (download) {
            snprintf(json,sizeof(json),"{\"ok\":true,\"completed\":\"file_download\",\"download_id\":%u,\"bytes\":%u,\"crc32\":%u}",
                info.id,info.received,info.crc);
            response(id,json);
            return;
        }
        const char *completed = dpc ? "dpc_upload" : nuc_kb ? "nuc_kb_upload" :
            shading ? "ffc_shading_upload" : "cfg_upload";
        snprintf(json,sizeof(json),"{\"ok\":true,\"completed\":\"%s\",\"upload_id\":%u,\"path\":\"%s\",\"bytes\":%u,\"crc32\":%u,\"apply\":\"%s\"}",
            completed,info.id,info.target,info.received,info.crc,apply);
    } else if (!strcmp(action,"ABORT")) {
        uint32_t token;char *text_id=strtok_r(NULL," \t",&save);
        if (number(text_id,&token) || strtok_r(NULL," \t",&save)) { error_response(id,"BAD_FILE_REQUEST");return; }
        if (cfg_upload_active() && token!=cfg_upload_info()->id) { error_response(id,"UPLOAD_SESSION_MISMATCH");return; }
        const char *completed = cfg_upload_info()->downloading ? "download_abort" : "upload_abort";
        cfg_upload_abort();set_upload_busy(0);
        snprintf(json,sizeof(json),"{\"ok\":true,\"completed\":\"%s\"}",completed);
    } else { error_response(id,"BAD_FILE_REQUEST");return; }
    response(id,json);
}
static void cancel_nuc(void)
{
    if (nuc_epoch) {
        cfg_upload_abort();
        set_upload_busy(0);
        liveview_remote_nuc(LIVEVIEW_NUC_CANCEL, NULL);
        nuc_epoch = 0;
    }
}

static void expire_nuc(void)
{
    if (!nuc_epoch)
        return;
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    uint32_t epoch = virtual_com_session();
    if (nuc_epoch != epoch || !virtual_com_ready()) {
        cancel_nuc();
    } else if (now.tv_sec - nuc_activity >= NUC_IDLE_TIMEOUT_SEC) {
        char event[160];
        cancel_nuc();
        snprintf(event, sizeof(event),
                 "{\"event\":\"nuc_cancelled\",\"link_session\":%u,\"reason\":\"NUC_IDLE_TIMEOUT\"}",
                 epoch);
        virtual_com_event(0, event);
    }
}

static const char *send_nuc_raw(uint32_t id, LIVEVIEW_NUC_ACTION action)
{
    unsigned char *raw = malloc(NUC_TABLE_BYTES);
    if (!raw)
        return "NUC_MEMORY_FAILED";
    int high = action == LIVEVIEW_NUC_HIGH;
    const char *error = liveview_remote_nuc(action, raw);
    if (!error) {
        uint32_t capture_id = virtual_com_capture_id();
        const char *stage = high ? "nuc_high" : "nuc_low";
        const char *filename = high ? "nuc_high_raw16_640x480.raw" : "nuc_low_raw16_640x480.raw";
        int result = virtual_com_raw(id, capture_id, nuc_epoch, "nuc", stage, filename,
            0, 0, raw, NUC_TABLE_BYTES, 640, 480, 1);
        if (result == VCOM_RAW_RETRY)
            result = virtual_com_raw(id, capture_id, nuc_epoch, "nuc", stage, filename,
                0, 0, raw, NUC_TABLE_BYTES, 640, 480, 0);
        if (result)
            error = "NUC_RAW_TRANSFER_FAILED";
    }
    free(raw);
    if (!error) {
        liveview_control_lock();
        int sent = nuc_calibration_frame_sent(high);
        liveview_control_unlock();
        if (sent != 0)
            error = "NUC_LIVEVIEW_REQUIRED";
    }
    return error;
}

static void execute_nuc(uint32_t id, char *arguments)
{
    char *save = NULL;
    const char *verb = strtok_r(arguments, " \t", &save);
    const char *point = strtok_r(NULL, " \t", &save);
    LIVEVIEW_NUC_ACTION action;

    if (verb && !point && !strcmp(verb, "START"))
        action = LIVEVIEW_NUC_START;
    else if (verb && !point && !strcmp(verb, "CANCEL"))
        action = LIVEVIEW_NUC_CANCEL;
    else if (verb && point && !strcmp(verb, "CAPTURE") &&
             (!strcmp(point, "LOW") || !strcmp(point, "HIGH")) && !strtok_r(NULL, " \t", &save))
        action = !strcmp(point, "LOW") ? LIVEVIEW_NUC_LOW : LIVEVIEW_NUC_HIGH;
    else if (verb && point && !strcmp(verb, "FINISH") &&
             (!strcmp(point, "LOW") || !strcmp(point, "HIGH")) && !strtok_r(NULL, " \t", &save))
        action = !strcmp(point, "LOW") ? LIVEVIEW_NUC_FINISH_LOW : LIVEVIEW_NUC_FINISH_HIGH;
    else {
        error_response(id, "BAD_NUC_REQUEST");
        return;
    }
    if (action == LIVEVIEW_NUC_START && nuc_epoch) {
        error_response(id, "NUC_BUSY");
        return;
    }
    if (action != LIVEVIEW_NUC_CANCEL && cfg_upload_active()) {
        error_response(id, "NUC_BUSY");
        return;
    }
    if (action != LIVEVIEW_NUC_START && action != LIVEVIEW_NUC_CANCEL && !nuc_epoch) {
        error_response(id, "NUC_WRONG_PHASE");
        return;
    }

    const char *error = NULL;
    if (action == LIVEVIEW_NUC_CANCEL)
        cancel_nuc();
    else if (action == LIVEVIEW_NUC_LOW || action == LIVEVIEW_NUC_HIGH)
        error = send_nuc_raw(id, action);
    else
        error = liveview_remote_nuc(action, NULL);
    if (error) {
        if (strcmp(error, "NUC_WRONG_PHASE"))
            cancel_nuc();
        error_response(id, error);
        return;
    }
    if (action == LIVEVIEW_NUC_START)
        nuc_epoch = virtual_com_session();
    if (nuc_epoch)
        touch_nuc();
    char json[640];
    if (liveview_remote_status(json, sizeof(json)))
        error_response(id, "STATUS_FAILED");
    else
        response(id, json);
}

static void execute_firmware_dfu(uint32_t id)
{
    liveview_control_lock();
    if (dfu_reboot_requested || liveview_remote_capture_busy()) {
        error_response(id,"FW_UPDATE_BUSY");
    } else if (!dfu_update_available()) {
        error_response(id,"FW_DFU_UNAVAILABLE");
    } else if (!response(id,"{\"ok\":true,\"accepted\":\"firmware_dfu\",\"reconnect_required\":true}")) {
        dfu_reboot_requested = 1;
        if (dfu_update_request_reboot()) {
            char event[160];
            dfu_reboot_requested = 0;
            snprintf(event,sizeof(event),
                     "{\"event\":\"firmware_dfu_failed\",\"link_session\":%u,\"reason\":\"FW_DFU_REBOOT_FAILED\"}",
                     virtual_com_session());
            virtual_com_event(id,event);
        }
    }
    liveview_control_unlock();
}

static void execute_ffc_raw(uint32_t id)
{
    const char *const stages[] = {"ffc_original", "ffc_input"};
    uint32_t epoch = virtual_com_session();
    LIVEVIEW_FFC_RAW_CAPTURE capture = {0};
    int calibration_ok = liveview_remote_ffc_raw(&capture) == 0;
    if (epoch != virtual_com_session()) goto done;
    if (!capture.frames || !capture.shutter_reopened || capture.count != LIVEVIEW_FFC_RAW_COUNT) {
        error_response(id,"FFC_RAW_CAPTURE_FAILED_OR_BUSY");
        goto done;
    }

    uint32_t session = virtual_com_capture_id();
    if (response(id,"{\"ok\":true,\"accepted\":\"ffc_raw\"}")) goto done;
    unsigned saved = 0;
    for (; saved < 2U * capture.count; ++saved) {
        unsigned sample = saved / 2U;
        const char *stage = stages[saved % 2U];
        char filename[96];
        snprintf(filename,sizeof(filename),"snapshot_%04u_%s_%02u_raw16_%ux%u.raw",
            session,stage,sample+1U,capture.width,capture.height);
        if (virtual_com_raw(id,session,epoch,"snapshot",stage,filename,sample+1U,
                capture.timestamp_us[sample],capture.frames+saved*capture.frame_bytes,
                capture.frame_bytes,capture.width,capture.height,0))
            break;
    }
    if (epoch == virtual_com_session()) {
        char event[256];
        snprintf(event,sizeof(event),
            "{\"event\":\"snapshot_complete\",\"ok\":%s,\"session_id\":%u,\"link_session\":%u,"
            "\"ffc_calibration_ok\":%s,\"saved\":%u,\"target\":%u}",
            saved == 2U * capture.count ? "true" : "false",session,epoch,
            calibration_ok ? "true" : "false",saved,2U*capture.count);
        virtual_com_event(id,event);
    }
done:
    liveview_release_ffc_raw(&capture);
}

static void execute_legacy(char *line)
{
    char *save=NULL,*tag=strtok_r(line," \t",&save),*verb=strtok_r(NULL," \t",&save);
    uint32_t id=0;
    char json[VCOM_PAYLOAD_MAX];
    if (!tag || tag[0]!='@' || number(tag+1,&id) || !id || !verb) { error_response(id,"BAD_REQUEST"); return; }
    if (dfu_reboot_requested) { error_response(id,"FW_UPDATE_BUSY");return; }
    if (!strcmp(verb,"HELLO")) {
        uint32_t epoch;
        cancel_nuc();
        liveview_remote_bpr_cancel();
        cfg_upload_abort();set_upload_busy(0);
        pthread_mutex_lock(&state_lock);
        negotiated=1; epoch=++stream_epoch; ack_result=VCOM_RAW_LINK_LOST; pthread_cond_broadcast(&ack_cond);
        pthread_mutex_unlock(&state_lock);
        snprintf(json,sizeof(json),"{\"ok\":true,\"protocol\":1,\"device\":\"NT533\",\"firmware\":\"%s\","
            "\"link_session\":%u,\"width\":640,\"height\":480,\"container_bits\":16,\"sensor_bits\":12,"
            "\"raw_chunk\":%u,\"raw_ack\":true,\"record_crc_retry\":true,\"snapshot_crc_retry\":true,"
            "\"firmware_dfu\":%s,\"nuc_raw_calibration\":true,\"ffc_raw_capture\":true,"
            "\"bpr_capture\":true,\"table_upload\":true,\"command_api\":2,"
            "\"bpr_crc_retry\":true,\"nuc_crc_retry\":true,\"calibration_file_retry\":true,"
            "\"sensor_temperature\":true,\"lens_temperature\":true,"
            "\"cfg_upload\":true,\"file_download\":true,\"cfg_chunk\":%u,\"cfg_max_bytes\":%u,"
            "\"cfg_targets\":{\"app_cfg\":\"%s\",\"isp_cfg\":\"%s\"},"
            "\"table_targets\":{\"dpc\":\"%s\",\"nuc_kb\":\"%s\",\"ffc_shading\":\"%s\"}}",
            app_get_version(),epoch,VCOM_RAW_CHUNK,dfu_update_available()?"true":"false",
            CFG_UPLOAD_CHUNK,CFG_UPLOAD_MAX,
            app_config_path(),THERMAL_ISP_CONFIG_PATH,BPR_DPC_PATH,NUC_DIR,FFC_SHADING_PATH);
        response(id,json); return;
    }
    if (!virtual_com_ready()) { error_response(id,"HELLO_REQUIRED"); return; }
    if (nuc_epoch && strcmp(verb, "NUC") && strcmp(verb, "FILE") && strcmp(verb, "STATUS") &&
        strcmp(verb, "GET") && strcmp(verb, "LIST") && strcmp(verb, "HELP")) {
        error_response(id, "NUC_BUSY");
        return;
    }
    if (cfg_upload_active() && strcmp(verb,"NUC") && strcmp(verb,"FILE") && strcmp(verb,"LIST") && strcmp(verb,"GET") && strcmp(verb,"STATUS") && strcmp(verb,"HELP")) {
        error_response(id,cfg_upload_info()->downloading ? "FILE_DOWNLOAD_BUSY" : "CFG_UPLOAD_BUSY");return;
    }
    if (!strcmp(verb,"NUC")) {
        execute_nuc(id, save);
    } else if (!strcmp(verb,"FILE")) {
        execute_file(id,save);
        if (nuc_epoch)
            touch_nuc();
    } else if (!strcmp(verb,"LIST")) {
        if (app_config_export_json(json,sizeof(json))) error_response(id,"SCHEMA_FAILED");
        else response(id,json);
    } else if (!strcmp(verb,"GET")) {
        char value[48],*key=strtok_r(NULL," \t",&save);
        if (!key || strtok_r(NULL," \t",&save) || app_config_get_text(key,value,sizeof(value))) error_response(id,"UNKNOWN_SETTING");
        else { snprintf(json,sizeof(json),"{\"ok\":true,\"key\":\"%s\",\"value\":\"%s\"}",key,value); response(id,json); }
    } else if (!strcmp(verb,"SET")) {
        char value[48],*key=strtok_r(NULL," \t",&save),*text=strtok_r(NULL," \t",&save);
        if (!key || !text || strtok_r(NULL," \t",&save) || app_config_set_remote(key,text)) error_response(id,"SETTING_REJECTED");
        else {
            const char *apply="restart";
            for (size_t i=0;i<app_config_setting_count();++i)
                if (!strcmp(key,app_config_setting(i)->key)) apply=app_config_setting(i)->apply;
            app_config_get_text(key,value,sizeof(value));
            snprintf(json,sizeof(json),"{\"ok\":true,\"key\":\"%s\",\"value\":\"%s\",\"apply\":\"%s\"}",key,value,apply);
            response(id,json);
        }
    } else if (!strcmp(verb,"STATUS")) {
        if (liveview_remote_status(json,sizeof(json))) error_response(id,"STATUS_FAILED");
        else response(id,json);
    } else if (!strcmp(verb,"SNAPSHOT")) {
        char *name=strtok_r(NULL," \t",&save); int stage=stage_number(name);
        int result = stage == -2 || strtok_r(NULL," \t",&save)
            ? LIVEVIEW_RAW_START_INVALID : liveview_remote_snapshot(stage,id);
        if (result == LIVEVIEW_RAW_START_OK) response(id,"{\"ok\":true,\"accepted\":\"snapshot\"}");
        else error_response(id,raw_start_error(result));
    } else if (!strcmp(verb,"RECORD")) {
        char *action=strtok_r(NULL," \t",&save);
        if (action && !strcmp(action,"STOP") && !strtok_r(NULL," \t",&save)) {
            liveview_remote_record_stop(); response(id,"{\"ok\":true,\"accepted\":\"record_stop\"}");
        } else if (action && !strcmp(action,"START")) {
            char *name=strtok_r(NULL," \t",&save),*text=strtok_r(NULL," \t",&save);
            char *mode=strtok_r(NULL," \t",&save);
            uint32_t frames; int stage=stage_number(name);
            int result = LIVEVIEW_RAW_START_INVALID;
            if (stage >= 0 && !number(text,&frames) && !strtok_r(NULL," \t",&save)) {
                if (!mode) result = liveview_remote_record_start(stage,frames,id);
                else if (stage == 0 && !strcmp(mode,"BPR")) result = liveview_remote_bpr_record_start(frames,id);
            }
            if (result == LIVEVIEW_RAW_START_OK) response(id,"{\"ok\":true,\"accepted\":\"recording\"}");
            else error_response(id,result == LIVEVIEW_RAW_START_INVALID ? "BAD_RECORD_REQUEST" : raw_start_error(result));
        } else error_response(id,"BAD_RECORD_REQUEST");
    } else if (!strcmp(verb,"FFC")) {
        char *action=strtok_r(NULL," \t",&save);
        char *mode=strtok_r(NULL," \t",&save);
        if (action && !strcmp(action,"RUN") && mode && !strcmp(mode,"RAW") &&
            !strtok_r(NULL," \t",&save)) execute_ffc_raw(id);
        else if (!action || mode || (strcmp(action,"RUN") && strcmp(action,"SHADING"))) error_response(id,"BAD_FFC_REQUEST");
        else if (liveview_remote_ffc(!strcmp(action,"SHADING"))) error_response(id,"FFC_FAILED_OR_BUSY");
        else response(id,"{\"ok\":true,\"completed\":\"ffc\"}");
    } else if (!strcmp(verb,"SHUTTER")) {
        char *action=strtok_r(NULL," \t",&save);
        if (!action || (strcmp(action,"OPEN") && strcmp(action,"CLOSE")) || strtok_r(NULL," \t",&save) ||
            liveview_remote_shutter(!strcmp(action,"OPEN"))) error_response(id,"SHUTTER_FAILED_OR_BUSY");
        else response(id,"{\"ok\":true,\"completed\":\"shutter\"}");
    } else if (!strcmp(verb,"GAMMA")) {
        char *text=strtok_r(NULL," \t",&save);
        uint32_t enabled;
        if (number(text,&enabled) || enabled>1 || strtok_r(NULL," \t",&save) || liveview_remote_gamma((int)enabled))
            error_response(id,"GAMMA_FAILED_OR_UNAVAILABLE");
        else response(id,"{\"ok\":true,\"apply\":\"runtime_only\"}");
    } else if (!strcmp(verb,"FIRMWARE")) {
        char *action=strtok_r(NULL," \t",&save);
        if (!action || strcmp(action,"ENTER_DFU") || strtok_r(NULL," \t",&save))
            error_response(id,"BAD_FIRMWARE_REQUEST");
        else
            execute_firmware_dfu(id);
    } else if (!strcmp(verb,"LIVEVIEW")) {
        char *action=strtok_r(NULL," \t",&save);
        if (!action || strcmp(action,"RESTART") || strtok_r(NULL," \t",&save) || liveview_remote_capture_busy()) error_response(id,"RESTART_BUSY_OR_UNSUPPORTED");
        else {
            /* A separate worker owns Restart; never join the CDC RX thread from itself. */
            if (!response(id,"{\"ok\":true,\"accepted\":\"restart\",\"reconnect_required\":true}")) liveview_restart();
        }
    } else error_response(id,"UNKNOWN_COMMAND");
}
/* Append bounded JSON made only from registered names and existing scalar values. */
static int app_append(char *out,size_t capacity,size_t *used,const char *format,...)
{
    va_list args;
    va_start(args,format);
    int n=vsnprintf(out+*used,capacity-*used,format,args);
    va_end(args);
    if (n<0 || (size_t)n>=capacity-*used) return -1;
    *used+=(size_t)n;
    return 0;
}
static int app_json_value(const char *json,const char *key,char *out,size_t capacity)
{
    char pattern[64];
    snprintf(pattern,sizeof(pattern),"\"%s\":",key);
    const char *begin=strstr(json,pattern);
    if (!begin) return -1;
    begin+=strlen(pattern);
    const char *end=begin;
    if (*end=='"') {
        ++end;
        while (*end && *end!='"') { if (*end=='\\' && end[1]) ++end; ++end; }
        if (*end!='"') return -1;
        ++end;
    } else while (*end && *end!=',' && *end!='}') ++end;
    size_t size=(size_t)(end-begin);
    if (!size || size>=capacity) return -1;
    memcpy(out,begin,size);out[size]=0;return 0;
}
static const APP_CONFIG_SETTING *app_cfg_descriptor(const char *key)
{
    for (size_t i=0;i<app_config_setting_count();++i) {
        const APP_CONFIG_SETTING *d=app_config_setting(i);
        if (!strcmp(d->key,key)) return d;
    }
    return NULL;
}
static int app_runtime_value(const char *module,char *value,size_t capacity)
{
    char snapshot[1024],scalar[32];
    if (liveview_remote_status(snapshot,sizeof(snapshot)) ||
        app_json_value(snapshot,module,scalar,sizeof(scalar))) return -1;
    if (!strcmp(module,"gamma")) {
        if (strcmp(scalar,"true") && strcmp(scalar,"false")) return -1;
        return snprintf(value,capacity,"%s",!strcmp(scalar,"true") ? "1" : "0")<0 ? -1 : 0;
    }
    if (strcmp(scalar,"\"open\"") && strcmp(scalar,"\"closed\"") && strcmp(scalar,"\"unknown\"")) return -1;
    size_t size=strlen(scalar)-2U;
    if (size>=capacity) return -1;
    memcpy(value,scalar+1,size);value[size]=0;return 0;
}
static int app_setting_json(char *out,size_t capacity,size_t *used,const VCOM_APP_SETTING *s,int *first)
{
    const APP_CONFIG_SETTING *d=app_cfg_descriptor(s->key);
    char value[48];
    if (!d || app_config_get_text(s->key,value,sizeof(value))) return -1;
    if (app_append(out,capacity,used,
        "%s{\"key\":\"%s\",\"module\":\"%s\",\"parameter\":\"%s\",\"group\":\"%s\","
        "\"value\":\"%s\",\"min\":%.1f,\"max\":%.1f,\"step\":%.1f,\"apply\":\"%s\",\"persistent\":true}",
        *first ? "" : ",",s->key,s->module,s->parameter,d->group,value,
        d->minimum,d->maximum,d->step,d->apply)) return -1;
    *first=0;return 0;
}
static int app_runtime_json(char *out,size_t capacity,size_t *used,const char *module,int *first)
{
    char value[32];
    if (app_runtime_value(module,value,sizeof(value))) return -1;
    if (app_append(out,capacity,used,
        "%s{\"key\":\"%s\",\"module\":\"%s\",\"parameter\":\"%s\",\"group\":\"%s\","
        "\"value\":\"%s\",\"min\":0,\"max\":1,\"step\":1,\"apply\":\"runtime_only\",\"persistent\":false}",
        *first ? "" : ",",module,module,!strcmp(module,"gamma") ? "enable" : "state",
        !strcmp(module,"gamma") ? "Display" : "Shutter",value)) return -1;
    *first=0;return 0;
}
static int app_list_settings(const char *module,char *out,size_t capacity)
{
    size_t used=0;int first=1,all=!strcmp(module,"system");
    if (app_append(out,capacity,&used,"{\"ok\":true,\"settings\":[")) return -1;
    for (size_t i=0;i<vcom_app_setting_count;++i) {
        const VCOM_APP_SETTING *s=&vcom_app_settings[i];
        if ((all || !strcmp(module,s->module)) && app_setting_json(out,capacity,&used,s,&first)) return -1;
    }
    if ((all || !strcmp(module,"gamma")) && app_runtime_json(out,capacity,&used,"gamma",&first)) return -1;
    if ((all || !strcmp(module,"shutter")) && app_runtime_json(out,capacity,&used,"shutter",&first)) return -1;
    return app_append(out,capacity,&used,"]}");
}
static const char *const app_read_commands[] = {
    "GET system status", "GET liveview status", "GET nuc status", "GET ffc status", "GET raw status",
    "GET gamma enable", "SET gamma enable <value>", "GET shutter state", "SET shutter state <value>",
    "GET sensor temperature", "GET lens temperature",
    "GET sensor gsk", "SET sensor gsk <0x0000-0x03FF>"
};
static const char *const app_file_commands[] = {
    "FILE BEGIN <type> <size> <crc32>", "FILE DATA <upload_id> <sequence> <hex>", "FILE END <upload_id>",
    "FILE GET <type>", "FILE READ <download_id> <sequence>", "FILE DONE <download_id>", "FILE ABORT <transfer_id>"
};
static int app_list_item(char *out,size_t capacity,size_t *used,int *first,const char *text)
{
    if (app_append(out,capacity,used,"%s\"%s\"",*first ? "" : ",",text)) return -1;
    *first=0;return 0;
}
static int app_list_commands(const char *module,char *out,size_t capacity)
{
    size_t used=0;int first=1,all=!strcmp(module,"system");char text[256];
    if (app_append(out,capacity,&used,"{\"ok\":true,\"commands\":[")) return -1;
    for (size_t i=0;i<vcom_app_setting_count;++i) {
        const VCOM_APP_SETTING *s=&vcom_app_settings[i];
        if (!all && strcmp(module,s->module)) continue;
        snprintf(text,sizeof(text),"GET %s %s",s->module,s->parameter);
        if (app_list_item(out,capacity,&used,&first,text)) return -1;
        snprintf(text,sizeof(text),"SET %s %s <value>",s->module,s->parameter);
        if (app_list_item(out,capacity,&used,&first,text)) return -1;
    }
    for (size_t i=0;i<sizeof(app_read_commands)/sizeof(app_read_commands[0]);++i) {
        const char *text=app_read_commands[i],*m=strchr(text,' ')+1;
        if ((all || (!strncmp(m,module,strlen(module)) && m[strlen(module)]==' ')) &&
            app_list_item(out,capacity,&used,&first,text)) return -1;
    }
    for (size_t i=0;i<vcom_app_operation_count;++i) {
        const VCOM_APP_EXEC *op=&vcom_app_operations[i];
        if (!all && strcmp(module,op->module)) continue;
        const char *arguments="";
        if (!strcmp(op->operation,"SNAPSHOT")) arguments=" [stage]";
        else if (!strcmp(op->operation,"RECORD")) arguments=" <stage> <count> [BPR]";
        else if (!strcmp(op->operation,"CAPTURE") || !strcmp(op->operation,"FINISH")) arguments=" <LOW|HIGH>";
        snprintf(text,sizeof(text),"EXEC %s %s%s",op->module,op->operation,arguments);
        if (app_list_item(out,capacity,&used,&first,text)) return -1;
    }
    if (all || !strcmp(module,"file"))
        for (size_t i=0;i<sizeof(app_file_commands)/sizeof(app_file_commands[0]);++i)
            if (app_list_item(out,capacity,&used,&first,app_file_commands[i])) return -1;
    snprintf(text,sizeof(text),"LIST %s settings",module);
    if (app_list_item(out,capacity,&used,&first,text)) return -1;
    snprintf(text,sizeof(text),"LIST %s commands",module);
    if (app_list_item(out,capacity,&used,&first,text)) return -1;
    if (all && (app_list_item(out,capacity,&used,&first,"LIST system modules") ||
        app_list_item(out,capacity,&used,&first,"HELLO") ||
        app_list_item(out,capacity,&used,&first,"@0 ACK <transfer_id> OK|ERROR|RETRY"))) return -1;
    return app_append(out,capacity,&used,"]}");
}
static int app_status_json(const char *module,char *out,size_t capacity)
{
    char snapshot[1024],value[256];size_t used=0;
    if (liveview_remote_status(snapshot,sizeof(snapshot))) return -1;
    if (!strcmp(module,"system")) {
        int n=snprintf(out,capacity,"{\"firmware\":\"%s\",%s",app_get_version(),snapshot+1);
        return n<0 || (size_t)n>=capacity ? -1 : 0;
    }
    const char *const liveview[]={"liveview","fps","output_mode","liveview_mirror","pseudo_color_mode",NULL};
    const char *const nuc[]={"nuc_active","nuc_table_loaded","nuc_phase",NULL};
    const char *const ffc[]={"ffc","ffc_ready","shutter_calibrating",NULL};
    const char *const raw[]={"capture_busy","recording","saved","skipped","target","reason",NULL};
    const char *const *keys=!strcmp(module,"liveview") ? liveview : !strcmp(module,"nuc") ? nuc : !strcmp(module,"ffc") ? ffc : raw;
    if (app_append(out,capacity,&used,"{\"ok\":true,\"module\":\"%s\"",module)) return -1;
    for (;*keys;++keys)
        if (!app_json_value(snapshot,*keys,value,sizeof(value)) && app_append(out,capacity,&used,",\"%s\":%s",*keys,value)) return -1;
    return app_append(out,capacity,&used,"}");
}
static void execute(char *line)
{
    char parsed[COMMAND_LINE_MAX+1U],*save=NULL;
    memcpy(parsed,line,strlen(line)+1U);
    char *tag=strtok_r(parsed," \t",&save);uint32_t id;
    if (!tag || tag[0]!='@' || number(tag+1,&id) || !id || !save || !*save) { error_response(0,"BAD_REQUEST");return; }
    VCOM_APP_COMMAND cmd;
    vcom_app_parse(save,&cmd);
    if (cmd.kind==VCOM_APP_LEGACY) { execute_legacy(line);return; }
    if (dfu_reboot_requested) { error_response(id,"FW_UPDATE_BUSY");return; }
    if (!virtual_com_ready()) { error_response(id,"HELLO_REQUIRED");return; }
    if (cmd.kind==VCOM_APP_INVALID) { error_response(id,cmd.error);return; }
    if (cmd.kind==VCOM_APP_EXECUTE) {
        char legacy[COMMAND_LINE_MAX+1U];
        int n=snprintf(legacy,sizeof(legacy),"@%u %s",id,cmd.legacy);
        if (n<0 || (size_t)n>=sizeof(legacy)) { error_response(id,"BAD_REQUEST");return; }
        execute_legacy(legacy);return;
    }
    int readonly=cmd.kind==VCOM_APP_CFG_GET || cmd.kind==VCOM_APP_STATUS || cmd.kind==VCOM_APP_GAMMA_GET ||
        cmd.kind==VCOM_APP_SHUTTER_GET || cmd.kind==VCOM_APP_GSK_GET ||
        cmd.kind==VCOM_APP_LIST_MODULES || cmd.kind==VCOM_APP_LIST_COMMANDS || cmd.kind==VCOM_APP_LIST_SETTINGS;
    if (!readonly && nuc_epoch) { error_response(id,"NUC_BUSY");return; }
    if (!readonly && cfg_upload_active()) { error_response(id,cfg_upload_info()->downloading ? "FILE_DOWNLOAD_BUSY" : "CFG_UPLOAD_BUSY");return; }
    char json[VCOM_PAYLOAD_MAX],value[48];
    switch (cmd.kind) {
    case VCOM_APP_CFG_GET:
    case VCOM_APP_CFG_SET: {
        const APP_CONFIG_SETTING *d=app_cfg_descriptor(cmd.setting->key);
        if (!d || (cmd.kind==VCOM_APP_CFG_SET && app_config_set_remote(d->key,cmd.value))) { error_response(id,"SETTING_REJECTED");return; }
        if (app_config_get_text(d->key,value,sizeof(value))) { error_response(id,"UNKNOWN_SETTING");return; }
        snprintf(json,sizeof(json),"{\"ok\":true,\"key\":\"%s\",\"module\":\"%s\",\"parameter\":\"%s\",\"value\":\"%s\",\"apply\":\"%s\",\"persistent\":true}",
            d->key,cmd.module,cmd.parameter,value,d->apply);break;
    }
    case VCOM_APP_GAMMA_SET:
        if ((strcmp(cmd.value,"0") && strcmp(cmd.value,"1")) || liveview_remote_gamma(!strcmp(cmd.value,"1"))) { error_response(id,"GAMMA_FAILED_OR_UNAVAILABLE");return; }
        snprintf(value,sizeof(value),"%s",cmd.value);
        goto runtime_reply;
    case VCOM_APP_SHUTTER_SET:
        if ((strcmp(cmd.value,"OPEN") && strcmp(cmd.value,"CLOSE")) || liveview_remote_shutter(!strcmp(cmd.value,"OPEN"))) { error_response(id,"SHUTTER_FAILED_OR_BUSY");return; }
        snprintf(value,sizeof(value),"%s",!strcmp(cmd.value,"OPEN") ? "open" : "closed");
        goto runtime_reply;
    case VCOM_APP_GAMMA_GET:
    case VCOM_APP_SHUTTER_GET:
        if (app_runtime_value(cmd.module,value,sizeof(value))) { error_response(id,"STATUS_FAILED");return; }
runtime_reply:
        snprintf(json,sizeof(json),"{\"ok\":true,\"key\":\"%s\",\"module\":\"%s\",\"parameter\":\"%s\",\"value\":\"%s\",\"apply\":\"runtime_only\",\"persistent\":false}",cmd.module,cmd.module,cmd.parameter,value);break;
    case VCOM_APP_GSK_GET:
    case VCOM_APP_GSK_SET: {
        uint16_t gsk;
        if (cmd.kind == VCOM_APP_GSK_SET) {
            if ((strncmp(cmd.value, "0x", 2) && strncmp(cmd.value, "0X", 2)) ||
                parse_gsk_hex(cmd.value, &gsk)) {
                error_response(id, "INVALID_GSK_VALUE");
                return;
            }
            if (liveview_write_gsk(gsk)) {
                error_response(id, "SENSOR_GSK_WRITE_FAILED");
                return;
            }
        } else if (liveview_read_gsk(&gsk)) {
            error_response(id, "SENSOR_GSK_READ_FAILED");
            return;
        }
        snprintf(json, sizeof(json), "{\"ok\":true,\"module\":\"sensor\",\"parameter\":\"gsk\","
                 "\"value\":\"0x%04X\",\"apply\":\"runtime_only\",\"persistent\":false}", (unsigned)gsk);
        break;
    }
    case VCOM_APP_SENSOR_TEMPERATURE:
    case VCOM_APP_LENS_TEMPERATURE: {
        float temperature=0.0f;
        int sensor=cmd.kind==VCOM_APP_SENSOR_TEMPERATURE;
        if ((sensor ? sensor_temp_read(&temperature) : lens_temp_read(&temperature)) || !isfinite(temperature)) {
            error_response(id,sensor ? "SENSOR_TEMPERATURE_READ_FAILED" : "LENS_TEMPERATURE_READ_FAILED");return;
        }
        snprintf(json,sizeof(json),"{\"ok\":true,\"module\":\"%s\",\"parameter\":\"temperature\",\"value\":%.4f,\"unit\":\"C\"}",cmd.module,temperature);break;
    }
    case VCOM_APP_STATUS:
        if (app_status_json(cmd.module,json,sizeof(json))) { error_response(id,"STATUS_FAILED");return; }break;
    case VCOM_APP_LIST_SETTINGS:
        if (app_list_settings(cmd.module,json,sizeof(json))) { error_response(id,"SCHEMA_FAILED");return; }break;
    case VCOM_APP_LIST_COMMANDS:
        if (app_list_commands(cmd.module,json,sizeof(json))) { error_response(id,"SCHEMA_FAILED");return; }break;
    case VCOM_APP_LIST_MODULES: {
        size_t used=0;int first=1;
        if (app_append(json,sizeof(json),&used,"{\"ok\":true,\"modules\":[")) return;
        for (size_t i=0;i<vcom_app_module_count;++i)
            if (app_list_item(json,sizeof(json),&used,&first,vcom_app_modules[i])) { error_response(id,"SCHEMA_FAILED");return; }
        if (app_append(json,sizeof(json),&used,"]}")) { error_response(id,"SCHEMA_FAILED");return; }break;
    }
    default: error_response(id,"UNKNOWN_COMMAND");return;
    }
    response(id,json);
}
static void expire_upload(void)
{
    CFG_UPLOAD_INFO info=*cfg_upload_info();
    if (cfg_upload_expire(virtual_com_session())) {
        char json[192];set_upload_busy(0);
        cancel_nuc();
        snprintf(json,sizeof(json),"{\"event\":\"%s\",\"%s\":%u,\"link_session\":%u,\"reason\":\"link_changed_or_idle\"}",
            info.downloading ? "download_cancelled" : "upload_cancelled",
            info.downloading ? "download_id" : "upload_id",info.id,info.epoch);
        virtual_com_event(0,json);
    }
}
static void *command_worker(void *unused)
{
    (void)unused;
    for (;;) {
        REQUEST request;
        pthread_mutex_lock(&state_lock);
        while (!count && !stopping) {
            if (cfg_upload_active() || nuc_epoch) {
                struct timespec tick;clock_gettime(CLOCK_REALTIME,&tick);++tick.tv_sec;
                pthread_cond_timedwait(&request_cond,&state_lock,&tick);break;
            }
            pthread_cond_wait(&request_cond,&state_lock);
        }
        if (stopping) { pthread_mutex_unlock(&state_lock);cancel_nuc();cfg_upload_abort();set_upload_busy(0);break; }
        if (!count) {
            pthread_mutex_unlock(&state_lock);
            expire_upload();
            expire_nuc();
            continue;
        }
        request=requests[head]; head=(head+1U)%QUEUE_SIZE; --count;
        int valid=linked && request.link==link_epoch;
        pthread_mutex_unlock(&state_lock);
        expire_upload();
        expire_nuc();
        if (valid) execute(request.line);
    }
    return NULL;
}
static int receive_line(void *unused,const char *line,size_t size)
{
    (void)unused;
    if (!size) return 0;
    if (line[0]!='@') {
        char echo[COMMAND_LINE_MAX+32];
        int n=snprintf(echo,sizeof(echo),"[CDC Echo] %.*s\r\n",(int)size,line);
        pthread_mutex_lock(&tx_lock); int ret=cdc_write((unsigned char *)echo,(size_t)n); pthread_mutex_unlock(&tx_lock);
        return ret;
    }
    /* ACK must bypass the command queue so a long control action cannot block RAW flow control. */
    unsigned transfer; char result[8],extra;
    if (sscanf(line,"@0 ACK %u %7s %c",&transfer,result,&extra)==2) {
        pthread_mutex_lock(&state_lock);
        if (transfer && transfer==ack_transfer && ack_epoch==stream_epoch && !ack_result) {
            if (accept_ack && !strcmp(result,"OK")) ack_result=1;
            else if (!strcmp(result,"ERROR")) ack_result=VCOM_RAW_PC_REJECTED;
            else if (!strcmp(result,"RETRY"))
                ack_result=accept_retry ? VCOM_RAW_RETRY : VCOM_RAW_PC_REJECTED;
            if (ack_result) pthread_cond_broadcast(&ack_cond);
        }
        pthread_mutex_unlock(&state_lock); return 0;
    }
    pthread_mutex_lock(&state_lock);
    if (!started || stopping || count==QUEUE_SIZE) {
        pthread_mutex_unlock(&state_lock); error_response(0,"COMMAND_QUEUE_FULL"); return 0;
    }
    size_t tail=(head+count)%QUEUE_SIZE;
    memcpy(requests[tail].line,line,size); requests[tail].line[size]=0;
    requests[tail].link=link_epoch; ++count;
    pthread_cond_signal(&request_cond); pthread_mutex_unlock(&state_lock);
    return 0;
}
int virtual_com_receive(void *context,const unsigned char *data,size_t size)
{ (void)context; return command_receive_lines(&receive_state,data,size,receive_line,NULL); }
int virtual_com_start(void)
{
    int ret;
    pthread_mutex_lock(&state_lock);
    if (started) { pthread_mutex_unlock(&state_lock); return 0; }
    stopping=0; count=head=0; started=1; dfu_reboot_requested=0;
    ret=pthread_create(&worker,NULL,command_worker,NULL);
    if (ret) started=0;
    pthread_mutex_unlock(&state_lock); return ret ? -1 : 0;
}
void virtual_com_stop(void)
{
    pthread_mutex_lock(&state_lock);
    if (!started) { pthread_mutex_unlock(&state_lock); return; }
    stopping=1; negotiated=0; ack_result=VCOM_RAW_LINK_LOST;
    pthread_cond_broadcast(&ack_cond); pthread_cond_broadcast(&request_cond);
    pthread_mutex_unlock(&state_lock);
    pthread_join(worker,NULL);
    pthread_mutex_lock(&state_lock); started=0; count=0; pthread_mutex_unlock(&state_lock);
}
