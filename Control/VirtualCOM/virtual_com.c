#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "virtual_com.h"
#include "vcom_protocol.h"
#include "command.h"
#include "../API/application_command.h"
#include "cfg_upload.h"
#include "../FirmwareUpdate/dfu_update.h"
#include "../../Driver/CDC/cdc.h"
#include "../../Config/app_config.h"
#include "../../Config/hardware_config.h"
#include "../../Correction/BPR/bpr.h"
#include "../../Correction/FFC/ffc_files.h"
#include "../../Correction/NUC/nuc_files.h"
#include "../../Correction/TDC/tdc_files.h"
#include "../../Correction/TDC/tdc_diagnostic.h"
#include "../../Device/SensorTemp/sensor_temp.h"
#include "../../Device/SensorTemp/vtemp_d.h"
#include "../../Pipeline/liveview.h"
#include "../../app.h"
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <inttypes.h>
#include <time.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include "command_json.h"
#include "../../Enhancement/Gamma/gamma_control.h"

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
        "\"bytes\":%llu,\"format\":\"u16le\",\"container_bits\":16,\"sensor_bits\":12,\"counts_per_dn\":%u}",
        kind,stage,filename,session,epoch,(unsigned long long)index,(unsigned long long)timestamp,
        width,height,(unsigned long long)size,strstr(filename, "_x8_") ? 8U : 1U);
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
    return -2;
}
static const char *raw_start_error(int result)
{
    switch (result) {
    case LIVEVIEW_RAW_START_AGC_DISABLED: return "RAW_AGC_DISABLED";
    case LIVEVIEW_RAW_START_BUSY: return "RAW_CAPTURE_BUSY";
    case LIVEVIEW_RAW_START_SHUTTER_CLOSED: return "BPR_SHUTTER_CLOSED";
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
        int joint = !download && !strcmp(kind, "nuc_kb_bpr");
        int nuc_pair = !download && !strcmp(kind, "nuc_kb_x8");
        if (joint && !nuc_epoch)
            error = "NUC_WRONG_PHASE";
        else if (nuc_epoch && !nuc_pair && !joint)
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
        int joint = info.kind && !strcmp(info.kind, "nuc_kb_bpr");
        int nuc_kb = info.kind && !strcmp(info.kind, "nuc_kb_x8");
        int shading = info.kind && !strcmp(info.kind, "ffc_shading");
        int tdc = info.kind && (!strcmp(info.kind, "tdc_sensor") || !strcmp(info.kind, "tdc_lens"));
        int activate_nuc = (nuc_kb || joint) && nuc_epoch;
        const char *apply = "restart";
        liveview_control_lock();
        error = download ? file_download_end(token, virtual_com_session()) :
            cfg_upload_end(token, virtual_com_session(), activate_nuc);
        if (!download && !error && info.kind && !strcmp(info.kind, "isp_cfg"))
            gamma_config_uploaded();
        if (!download && !error && (activate_nuc || shading)) {
            apply = activate_nuc || ffc_shading_is_ready() ? "loaded" :
                liveview_is_running() ? "reload_failed" : "next_liveview";
        } else if (!download && !error && (dpc || nuc_kb)) {
            int reload = liveview_reload_uploaded_table(dpc);
            apply = reload == 0 ? "loaded" : reload > 0 ? "next_liveview" : "reload_failed";
        } else if (!download && !error && tdc) {
            apply = liveview_tdc_can_load_tables() ? "loaded" : "next_liveview";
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
        const char *completed = joint ? "nuc_kb_bpr_upload" :
            dpc ? "dpc_upload" : nuc_kb ? "nuc_kb_upload" :
            shading ? "ffc_shading_upload" : tdc ? "tdc_table_upload" : "cfg_upload";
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

static void execute_tdc_capture(uint32_t id, const char *component)
{
    float sensor, lens;
    float *sensor_reading = !component || !strcmp(component, "SENSOR") ? &sensor : NULL;
    float *lens_reading = !component || !strcmp(component, "LENS") ? &lens : NULL;
    if (!sensor_reading && !lens_reading) {
        error_response(id, "BAD_TDC_REQUEST");
        return;
    }
    unsigned char *raw = malloc(TDC_RAW_BYTES);
    if (!raw) { error_response(id, "TDC_MEMORY_FAILED");return; }

    uint32_t epoch = virtual_com_session();
    const char *error = liveview_remote_tdc_capture(raw, sensor_reading, lens_reading);
    if (!error) {
        uint32_t capture_id = virtual_com_capture_id();
        int result = virtual_com_raw(id, capture_id, epoch, "tdc", "original",
            "tdc_original_raw16_640x480.raw", 0, 0, raw, TDC_RAW_BYTES, TDC_RAW_WIDTH, TDC_RAW_HEIGHT, 1);
        if (result == VCOM_RAW_RETRY)
            result = virtual_com_raw(id, capture_id, epoch, "tdc", "original",
                "tdc_original_raw16_640x480.raw", 0, 0, raw, TDC_RAW_BYTES, TDC_RAW_WIDTH, TDC_RAW_HEIGHT, 0);
        if (result) error = "TDC_RAW_TRANSFER_FAILED";
    }
    free(raw);
    if (error) { error_response(id, error);return; }

    char json[160], sensor_json[32] = "null", lens_json[32] = "null";
    if (sensor_reading)
        snprintf(sensor_json, sizeof(sensor_json), "%.9g", sensor);
    if (lens_reading)
        snprintf(lens_json, sizeof(lens_json), "%.9g", lens);
    snprintf(json, sizeof(json), "{\"ok\":true,\"sensor_c\":%s,\"lens_c\":%s}", sensor_json, lens_json);
    response(id, json);
}

static void execute_nuc(uint32_t id, LIVEVIEW_NUC_ACTION action)
{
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
    char json[1024];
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
            session,(saved % 2U && capture.input_q3) ? "ffc_input_x8" : stage,
            sample+1U,capture.width,capture.height);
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

static void execute_hello(uint32_t id)
{
    char json[VCOM_PAYLOAD_MAX];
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
        "\"firmware_dfu\":%s,\"nuc_raw_calibration\":true,\"nuc_unpatched_raw\":true,"
        "\"nuc_bpr_calibration\":true,\"ffc_raw_capture\":true,"
        "\"bpr_capture\":true,\"tdc_raw_calibration\":true,\"tdc_capture_component\":true,\"table_upload\":true,"
        "\"bpr_crc_retry\":true,\"nuc_crc_retry\":true,\"calibration_file_retry\":true,"
        "\"sensor_temperature\":true,\"lens_temperature\":true,\"sensor_vtemp\":true,\"raw_points\":true,"
        "\"cfg_upload\":true,\"file_download\":true,\"cfg_chunk\":%u,\"cfg_max_bytes\":%u,"
        "\"cfg_targets\":{\"app_cfg\":\"%s\",\"isp_cfg\":\"%s\"},"
        "\"table_targets\":{\"dpc\":\"%s\",\"nuc_kb_x8\":\"%s\",\"ffc_shading\":\"%s\","
        "\"tdc_sensor\":\"%s\",\"tdc_lens\":\"%s\"}}",
        app_get_version(),epoch,VCOM_RAW_CHUNK,dfu_update_available()?"true":"false",
        CFG_UPLOAD_CHUNK,CFG_UPLOAD_MAX,
        app_config_path(),THERMAL_ISP_CONFIG_PATH,BPR_DPC_PATH,NUC_DIR,FFC_SHADING_PATH,
        TDC_FILE_DCC,TDC_FILE_LC);
    response(id,json);
}

static void execute_operation(uint32_t id, const VCOM_APP_COMMAND *cmd)
{
    VCOM_APP_OPERATION action = cmd->operation->action;
    int nuc = action >= VCOM_OP_NUC_START && action <= VCOM_OP_NUC_CANCEL;
    if (!nuc && nuc_epoch) { error_response(id,"NUC_BUSY");return; }
    if (!nuc && cfg_upload_active()) {
        error_response(id,cfg_upload_info()->downloading ? "FILE_DOWNLOAD_BUSY" : "CFG_UPLOAD_BUSY");return;
    }
    switch (action) {
    case VCOM_OP_TDC_CAPTURE:
        execute_tdc_capture(id, cmd->arguments[0]);
        break;
    case VCOM_OP_TDC_RELOAD:
        if (liveview_reload_tdc_tables()) error_response(id,"TDC_RELOAD_FAILED");
        else response(id,"{\"ok\":true,\"apply\":\"loaded\"}");
        break;
    case VCOM_OP_NUC_START:
        execute_nuc(id,LIVEVIEW_NUC_START);break;
    case VCOM_OP_NUC_CANCEL:
        execute_nuc(id,LIVEVIEW_NUC_CANCEL);break;
    case VCOM_OP_NUC_CAPTURE:
    case VCOM_OP_NUC_FINISH: {
        const char *point=cmd->arguments[0];
        int high=!strcmp(point,"HIGH");
        if (!high && strcmp(point,"LOW")) { error_response(id,"BAD_NUC_REQUEST");return; }
        execute_nuc(id,action == VCOM_OP_NUC_CAPTURE
            ? (high ? LIVEVIEW_NUC_HIGH : LIVEVIEW_NUC_LOW)
            : (high ? LIVEVIEW_NUC_FINISH_HIGH : LIVEVIEW_NUC_FINISH_LOW));
        break;
    }
    case VCOM_OP_RAW_SNAPSHOT: {
        int stage=stage_number(cmd->arguments[0]);
        int result=stage == -2 ? LIVEVIEW_RAW_START_INVALID : liveview_remote_snapshot(stage,id);
        if (result == LIVEVIEW_RAW_START_OK) response(id,"{\"ok\":true,\"accepted\":\"snapshot\"}");
        else error_response(id,raw_start_error(result));
        break;
    }
    case VCOM_OP_RAW_RECORD: {
        uint32_t frames;
        int stage=stage_number(cmd->arguments[0]),result=LIVEVIEW_RAW_START_INVALID;
        if (stage >= 0 && !number(cmd->arguments[1],&frames)) {
            if (!cmd->arguments[2]) result=liveview_remote_record_start(stage,frames,id);
            else if (stage == 0 && !strcmp(cmd->arguments[2],"BPR")) result=liveview_remote_bpr_record_start(frames,id);
        }
        if (result == LIVEVIEW_RAW_START_OK) response(id,"{\"ok\":true,\"accepted\":\"recording\"}");
        else error_response(id,result == LIVEVIEW_RAW_START_INVALID ? "BAD_RECORD_REQUEST" : raw_start_error(result));
        break;
    }
    case VCOM_OP_RAW_STOP:
        liveview_remote_record_stop();
        response(id,"{\"ok\":true,\"accepted\":\"record_stop\"}");break;
    case VCOM_OP_FFC_RUN_RAW:
        execute_ffc_raw(id);break;
    case VCOM_OP_FFC_RUN:
    case VCOM_OP_FFC_SHADING:
        if (liveview_remote_ffc(action == VCOM_OP_FFC_SHADING)) error_response(id,"FFC_FAILED_OR_BUSY");
        else response(id,"{\"ok\":true,\"completed\":\"ffc\"}");
        break;
    case VCOM_OP_LIVEVIEW_RESTART:
        if (liveview_remote_capture_busy()) error_response(id,"RESTART_BUSY_OR_UNSUPPORTED");
        /* A separate worker owns Restart; never join the CDC RX thread from itself. */
        else if (!response(id,"{\"ok\":true,\"accepted\":\"restart\",\"reconnect_required\":true}")) liveview_restart();
        break;
    case VCOM_OP_LIVEVIEW_TEST_PATTERN: {
        uint32_t pattern;
        if (number(cmd->arguments[0], &pattern)) {
            error_response(id,"INVALID_TEST_PATTERN");
            break;
        }
        const char *error = liveview_remote_test_pattern(pattern);
        if (error) {
            error_response(id,error);
            break;
        }
        char json[128];
        snprintf(json,sizeof(json),"{\"ok\":true,\"test_pattern\":%" PRIu32 ",\"persistent\":false}",pattern);
        response(id,json);
        break;
    }
    case VCOM_OP_FIRMWARE_DFU:
        execute_firmware_dfu(id);break;
    }
}
/* Append bounded JSON made only from registered names and existing scalar values. */

static void execute(char *line)
{
    char *save=NULL;
    char *tag=strtok_r(line," \t",&save);uint32_t id;
    if (!tag || tag[0]!='@' || number(tag+1,&id) || !id || !save || !*save) { error_response(0,"BAD_REQUEST");return; }
    VCOM_APP_COMMAND cmd;
    vcom_app_parse(save,&cmd);
    if (dfu_reboot_requested) { error_response(id,"FW_UPDATE_BUSY");return; }
    if (cmd.kind==VCOM_APP_HELLO) { execute_hello(id);return; }
    if (!virtual_com_ready()) { error_response(id,"HELLO_REQUIRED");return; }
    if (cmd.kind==VCOM_APP_INVALID) { error_response(id,cmd.error);return; }
    if (cmd.kind==VCOM_APP_FILE) {
        execute_file(id,cmd.arguments[0]);
        if (nuc_epoch) touch_nuc();
        return;
    }
    if (cmd.kind==VCOM_APP_EXECUTE) { execute_operation(id,&cmd);return; }
    int readonly=cmd.kind==VCOM_APP_CFG_GET || cmd.kind==VCOM_APP_STATUS ||
        cmd.kind==VCOM_APP_TONE_CURVE || cmd.kind==VCOM_APP_TDC_DIAGNOSTIC || cmd.kind==VCOM_APP_GAMMA_GET ||
        cmd.kind==VCOM_APP_GAMMA_VALUE || cmd.kind==VCOM_APP_SHUTTER_GET || cmd.kind==VCOM_APP_CPLD_GET ||
        cmd.kind==VCOM_APP_SENSOR_GET ||
        cmd.kind==VCOM_APP_LIST_MODULES || cmd.kind==VCOM_APP_LIST_COMMANDS || cmd.kind==VCOM_APP_LIST_SETTINGS;
    if (!readonly && nuc_epoch) { error_response(id,"NUC_BUSY");return; }
    if (!readonly && cfg_upload_active()) { error_response(id,cfg_upload_info()->downloading ? "FILE_DOWNLOAD_BUSY" : "CFG_UPLOAD_BUSY");return; }
    char json[VCOM_PAYLOAD_MAX],value[48];
    switch (cmd.kind) {
    case VCOM_APP_CFG_GET:
    case VCOM_APP_CFG_SET: {
        const APP_CONFIG_SETTING *d=app_cfg_descriptor(cmd.setting->key);
        OUTPUT_ERROR error = {0};
        if (!d || (cmd.kind==VCOM_APP_CFG_SET && app_config_set_remote(d->key,cmd.value,&error))) {
            if (!error.code) { error_response(id,"SETTING_REJECTED");return; }
            snprintf(json,sizeof(json),"{\"ok\":false,\"error\":\"%s\",\"result\":%d,\"width\":%u,\"height\":%u}",
                     error.code, error.result, error.width, error.height);
            response(id,json);
            return;
        }
        if (app_config_get_text(d->key,value,sizeof(value))) { error_response(id,"UNKNOWN_SETTING");return; }
        snprintf(json,sizeof(json),"{\"ok\":true,\"key\":\"%s\",\"module\":\"%s\",\"parameter\":\"%s\",\"value\":\"%s\",\"apply\":\"%s\",\"persistent\":true}",
            d->key,cmd.module,cmd.parameter,value,d->apply);break;
    }
    case VCOM_APP_GAMMA_VALUE:
    case VCOM_APP_GAMMA_PREVIEW:
    case VCOM_APP_GAMMA_WRITE: {
        const char *error = app_gamma_json(&cmd, json, sizeof(json));
        if (error) { error_response(id, error); return; }
        break;
    }
    case VCOM_APP_GAMMA_SET:
        if ((strcmp(cmd.value,"0") && strcmp(cmd.value,"1")) || liveview_remote_gamma(!strcmp(cmd.value,"1"))) { error_response(id,"GAMMA_FAILED_OR_UNAVAILABLE");return; }
        snprintf(value,sizeof(value),"%s",cmd.value);
        goto runtime_reply;
    case VCOM_APP_CPLD_GET:
    case VCOM_APP_CPLD_SET: {
        const char *error = app_cpld_json(cmd.value,json,sizeof(json));
        if (error) { error_response(id,error);return; }
        break;
    }
    case VCOM_APP_SHUTTER_SET:
        if ((strcmp(cmd.value,"OPEN") && strcmp(cmd.value,"CLOSE")) || liveview_remote_shutter(!strcmp(cmd.value,"OPEN"))) { error_response(id,"SHUTTER_FAILED_OR_BUSY");return; }
        snprintf(value,sizeof(value),"%s",!strcmp(cmd.value,"OPEN") ? "open" : "closed");
        goto runtime_reply;
    case VCOM_APP_GAMMA_GET:
    case VCOM_APP_SHUTTER_GET:
        if (app_runtime_value(cmd.module,value,sizeof(value))) { error_response(id,"STATUS_FAILED");return; }
runtime_reply:
        snprintf(json,sizeof(json),"{\"ok\":true,\"key\":\"%s\",\"module\":\"%s\",\"parameter\":\"%s\",\"value\":\"%s\",\"apply\":\"runtime_only\",\"persistent\":false}",cmd.module,cmd.module,cmd.parameter,value);break;
    case VCOM_APP_SENSOR_GET:
    case VCOM_APP_SENSOR_SET: {
        uint16_t current;
        int writing = cmd.kind == VCOM_APP_SENSOR_SET;
        const char *label = atto_sensor_specs[cmd.sensor].label;
        const char *error = NULL;
        if (writing) {
            if ((strncmp(cmd.value, "0x", 2) && strncmp(cmd.value, "0X", 2)) ||
                parse_sensor_hex(cmd.value, cmd.sensor, LIVEVIEW_CAPTURE_FPS, &current))
                error = "INVALID_VALUE";
            else
                error = app_config_set_sensor(cmd.sensor, current, 1);
        } else if (liveview_read_sensor(cmd.sensor, &current)) {
            error = "READ_FAILED";
        }
        if (error) {
            char code[64];
            if (!strcmp(error, "INVALID_VALUE"))
                snprintf(code, sizeof(code), "INVALID_%s_VALUE", label);
            else
                snprintf(code, sizeof(code), "SENSOR_%s_%s", label, error);
            error_response(id, code);
            return;
        }
        snprintf(json, sizeof(json), "{\"ok\":true,\"module\":\"sensor\",\"parameter\":\"%s\","
                 "\"value\":\"0x%04X\",\"apply\":\"%s\",\"persistent\":%s}", cmd.parameter, (unsigned)current,
                 writing ? "immediate" : "runtime_only", writing ? "true" : "false");
        break;
    }
    case VCOM_APP_SENSOR_VTEMP: {
        VTEMP_D_READING reading;
        if (vtemp_d_read(&reading) != 0) {
            error_response(id,"VTEMP_UNAVAILABLE");return;
        }
        snprintf(json,sizeof(json),"{\"ok\":true,\"module\":\"sensor\",\"parameter\":\"vtemp\","
                 "\"value\":%.4f,\"unit\":\"C\",\"frames\":%u,\"age_ms\":%u}",
                 (double)reading.celsius,reading.frames,reading.age_ms);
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
    case VCOM_APP_RAW_POINTS: {
        LIVEVIEW_RAW_POINTS p;
        uint32_t epoch = virtual_com_session();
        const char *error = liveview_read_raw_points(&p);
        if (epoch != virtual_com_session()) return;
        if (error) { error_response(id, error);return; }
        snprintf(json, sizeof(json), "{\"ok\":true,\"counts_per_dn\":%u,"
            "\"min\":{\"x\":%u,\"y\":%u,\"value\":%u},"
            "\"max\":{\"x\":%u,\"y\":%u,\"value\":%u},"
            "\"center\":{\"x\":%u,\"y\":%u,\"value\":%u}}",
            p.counts_per_dn, p.minimum.x, p.minimum.y, p.minimum.value,
            p.maximum.x, p.maximum.y, p.maximum.value, p.center.x, p.center.y, p.center.value);
        break;
    }
    case VCOM_APP_STATUS:
        if (app_status_json(cmd.module,json,sizeof(json))) { error_response(id,"STATUS_FAILED");return; }break;
    case VCOM_APP_TDC_DIAGNOSTIC: {
        const char *error = app_tdc_diagnostic_json(json, sizeof(json));
        if (error) { error_response(id, error);return; }
        break;
    }
    case VCOM_APP_TONE_CURVE: {
        const char *error = app_tone_curve_json(json, sizeof(json));
        if (error) { error_response(id, error);return; }
        break;
    }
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
