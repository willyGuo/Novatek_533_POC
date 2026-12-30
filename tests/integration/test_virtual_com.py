"""Actual C service/framing with CDC/config/runtime adapters, no board required."""
import os
import json
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import zlib

ROOT = Path(__file__).resolve().parents[2]
HARNESS = r'''
#define _GNU_SOURCE
#include <assert.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "Control/VirtualCOM/virtual_com.h"
#include "Control/VirtualCOM/vcom_protocol.h"
#include "Control/VirtualCOM/cfg_upload.h"
#include "Control/FirmwareUpdate/dfu_update.h"
#include "Pipeline/liveview.h"
#include "Device/SensorTemp/sensor_temp.h"
#include "Device/SensorTemp/vtemp_d.h"
#include "Device/CPLD/cpld.h"
#include "Driver/GPIO/gpio_control.h"
static int mock_reset, mock_gpio_fault;
int gpio_open_output(unsigned line,int initial) {
    assert(line==163);
    mock_reset=initial;
    return 73;
}
int gpio_set_value(int fd,int value) {
    assert(fd==73);
    if (mock_gpio_fault) return -1;
    mock_reset=value;
    return 0;
}
void gpio_close(int fd) { assert(fd==73 && !mock_reset); }
static int vtemp_failure;
int vtemp_d_read(VTEMP_D_READING *out) {
    if (vtemp_failure) return -1;
    *out = (VTEMP_D_READING){.celsius=49.218f, .frames=30, .age_ms=12};
    return 0;
}

#include "Config/app_config.h"
#include "Config/config_file.h"
#include "Correction/BPR/bpr.h"
#include "Correction/FFC/ffc_files.h"
#include "Correction/NUC/nuc_files.h"
#include "Correction/TDC/tdc_files.h"
static pthread_mutex_t lock=PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cond=PTHREAD_COND_INITIALIZER;
static unsigned char wire[8*1024*1024], header[32], raw[NUC_TABLE_BYTES];
static size_t used;
static unsigned frame_type,frame_request,frame_transfer,frame_size,frame_seq;
static int expecting_payload,mode,ends,chunks,begins,actions,stopped,stage;
static unsigned count;
static int raw_start_result;
static uint32_t last_response, dfu_failed_event, ffc_raw_event;
static int ffc_reopen, ffc_calibration_ok;
static unsigned echo_count;
static int dfu_available, dfu_result, dfu_requests, capture_busy;
static int reload_result, dpc_reloads, nuc_reloads, nuc_saves;
static int nuc_phase, nuc_frame_sent, nuc_applies;
static char reply[32769];
static char app_target[512];
static uint32_t u32(const unsigned char *p) { return p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24; }
static void rx(const char *s) { assert(!virtual_com_receive(NULL,(const unsigned char *)s,strlen(s))); }
int cdc_write(const unsigned char *data,size_t size)
{
    static const char echo[] = "[CDC Echo] hello\r\n";
    if (size == sizeof(echo) - 1 && !memcmp(data, echo, size)) {
        ++echo_count;
        return 0;
    }
    int ack=0,down=0,failed=0;
    unsigned transfer=0;
    pthread_mutex_lock(&lock);
    assert(used+size<sizeof(wire)); memcpy(wire+used,data,size); used+=size;
    if (!expecting_payload) {
        assert(size >= VCOM_HEADER_SIZE && !memcmp(data,"NVC1",4));
        memcpy(header,data,VCOM_HEADER_SIZE);
        assert(u32(header+28)==vcom_crc32(0,header,28));
        frame_type=header[5]; frame_request=u32(header+8); frame_transfer=u32(header+12);
        frame_seq=u32(header+16); frame_size=u32(header+20);
        if (frame_type == VCOM_RAW_DATA && frame_size && frame_size <= VCOM_RAW_CHUNK &&
            (VCOM_HEADER_SIZE + frame_size) % 64U != 0) {
            assert(size == VCOM_HEADER_SIZE + frame_size && size % 64U != 0);
        } else {
            assert(size == VCOM_HEADER_SIZE);
        }
        data += VCOM_HEADER_SIZE;
        size -= VCOM_HEADER_SIZE;
        expecting_payload=frame_size != 0;
    }
    if (expecting_payload && size) {
        assert(size==frame_size && u32(header+24)==vcom_crc32(0,data,size));
        expecting_payload=0;
        if (frame_type==VCOM_RESPONSE) {
            memcpy(reply,data,size);reply[size]=0;last_response=frame_request;
        } else if (frame_type==VCOM_EVENT) {
            char event[512];
            assert(size < sizeof(event));
            memcpy(event, data, size); event[size] = 0;
            if (strstr(event,"firmware_dfu_failed"))
                dfu_failed_event = frame_request;
            if (strstr(event,"\"ffc_calibration_ok\":false")) {
                assert(strstr(event,"\"ok\":true") && strstr(event,"\"saved\":8"));
                ffc_raw_event = frame_request;
            }
        } else if (frame_type==VCOM_RAW_BEGIN) {
            assert(!frame_seq); ++begins; chunks=0;
            if (mode==2) ack=-1; else if (mode==4) ack=1;
        } else if (frame_type==VCOM_RAW_DATA) {
            assert(frame_seq==(unsigned)++chunks);
            assert(!memcmp(data,raw+(chunks-1)*VCOM_RAW_CHUNK,size));
            if (mode==3) down=1;
            if (mode==5 && chunks==25) failed=1;
            if (mode==6 && chunks==2) ack=-2;
        } else if (frame_type==VCOM_RAW_END) {
            assert(frame_seq==(unsigned)chunks+1); ++ends;
            if (mode==0) ack=1;
        }
        transfer=frame_transfer;
    }
    pthread_cond_broadcast(&cond); pthread_mutex_unlock(&lock);
    if (ack) {
        const char *status = ack>0 ? "OK" : ack==-2 ? "RETRY" : "ERROR";
        char line[64];snprintf(line,sizeof(line),"@0 ACK %u %s\r\n",transfer,status);rx(line);
    }
    if (down) virtual_com_link_down();
    return failed ? -1 : 0;
}
struct write_sizes {
    size_t calls;
    size_t size[2];
};
static int collect_write_sizes(void *context, const unsigned char *data, size_t size)
{
    struct write_sizes *writes = context;
    assert(data && writes->calls < 2);
    writes->size[writes->calls++] = size;
    return 0;
}
static void raw_packet_alignment_test(void)
{
    const unsigned char payload[32] = {0};
    const unsigned char trace_begin[240] = {0};
    struct write_sizes writes = {0};
    assert(!vcom_write_frame(collect_write_sizes,&writes,VCOM_RAW_DATA,1,1,1,payload,30));
    assert(writes.calls == 1 && writes.size[0] == 62);
    writes.calls = 0;
    assert(!vcom_write_frame(collect_write_sizes,&writes,VCOM_RAW_BEGIN,0,1,0,trace_begin,sizeof(trace_begin)));
    assert(writes.calls == 2 && writes.size[0] == VCOM_HEADER_SIZE && writes.size[1] == sizeof(trace_begin));
    writes.calls = 0;
    assert(!vcom_write_frame(collect_write_sizes,&writes,VCOM_RAW_END,0,1,4,payload,sizeof(payload)));
    assert(writes.calls == 2 && writes.size[0] == VCOM_HEADER_SIZE && writes.size[1] == sizeof(payload));
    writes.calls = 0;
    assert(!vcom_write_frame(collect_write_sizes,&writes,VCOM_RAW_DATA,1,1,1,payload,sizeof(payload)));
    assert(writes.calls == 2 && writes.size[0] == VCOM_HEADER_SIZE && writes.size[1] == sizeof(payload));
}
const char *app_get_version(void) { return "host-test"; }
const char *app_config_path(void) { return app_target; }
static int app_install_error;
int app_config_install_file(const char *path)
{ return app_install_error ? app_install_error : config_file_commit(path,app_target); }
void liveview_control_lock(void) {}
void liveview_control_unlock(void) {}
static const APP_CONFIG_SETTING setting={"agc_weighted_clip_limit","Test","frame",0,1,1};
size_t app_config_setting_count(void) { return 1; }
const APP_CONFIG_SETTING *app_config_setting(size_t i) { assert(!i); return &setting; }
int app_config_get_text(const char *key,char *p,size_t n) { if(strcmp(key,"agc_weighted_clip_limit"))return -1;snprintf(p,n,"1.2");return 0; }
int app_config_set_remote(const char *key,const char *value,OUTPUT_ERROR *error) { (void)error;return strcmp(key,"agc_weighted_clip_limit")||strcmp(value,"1"); }
int liveview_is_running(void) { return 1; }
static int points_busy;
const char *liveview_read_raw_points(LIVEVIEW_RAW_POINTS *out)
{
    if (points_busy) return "CALIBRATION_BUSY";
    *out = (LIVEVIEW_RAW_POINTS){{17,0,0}, {30,40,65535}, {320,240,19283}, 8};
    return NULL;
}
int liveview_tdc_can_load_tables(void) { return 0; }
int liveview_reload_tdc_tables(void) { return 0; }
int liveview_tdc_status(char *out, size_t capacity)
{ snprintf(out, capacity, "{\"ok\":true,\"tdc_active\":false}");return 0; }
static int tone_read_state;
const char *liveview_read_tone_curve(LIVEVIEW_TONE_CURVE *out)
{
    if (tone_read_state == 1) return "TONE_CURVE_LIVEVIEW_REQUIRED";
    if (tone_read_state == 2) return "TONE_CURVE_READ_FAILED";
    memset(out, 0, sizeof(*out));
    out->pipeline_id = 2;
    out->revision = UINT64_C(4294967301);
    out->agc = "weighted_mapping";
    out->enabled = tone_read_state != 3;
    out->normalization_offset_dn = 2380;
    out->normalization_gain = 32;
    out->manual = tone_read_state != 4;
    out->mode = out->manual;
    for (unsigned i = 0; i < 65; ++i) out->left[i] = i * 32U;
    for (unsigned i = 0; i < 17; ++i) out->right[i] = i == 16 ? 4095 : 2048U + i * 128U;
    for (unsigned i = 0; i < 9; ++i) out->input_yv_blend[i] = i * 7U;
    return NULL;
}
const char *liveview_install_tdc_table(const char *path, int sensor)
{ return config_file_commit(path, sensor ? TDC_FILE_DCC : TDC_FILE_LC) ? "TDC_SAVE_FAILED" : NULL; }
const char *liveview_remote_tdc_capture(void *destination, float *sensor, float *lens)
{
    memcpy(destination, raw, sizeof(raw));
    if (sensor) *sensor = 31.125f;
    if (lens) *lens = -5.0625f;
    return NULL;
}

int ffc_shading_is_ready(void) { return 1; }
const char *ffc_install_shading_file(const char *path)
{ return config_file_commit(path, FFC_SHADING_PATH) ? "FFC_SHADING_SAVE_FAILED" : NULL; }
static unsigned joint_installs;
const char *nuc_install_calibration_bundle(const char *path)
{
    FILE *file = fopen(path, "rb");
    assert(nuc_phase == NUC_WAIT_PAIR && file && fgetc(file) == 128);
    assert(!fseek(file, 2U * NUC_TABLE_BYTES, SEEK_SET) && fgetc(file) == 0xff);
    assert(!fseek(file, 0, SEEK_END) && ftell(file) == 2U * NUC_TABLE_BYTES + BPR_DPC_TABLE_BYTES);
    fclose(file);
    nuc_phase = NUC_IDLE;
    ++joint_installs;
    return NULL;
}
const char *nuc_install_table_pair(const char *path, int activate)
{
    FILE *file = fopen(path, "rb");
    assert(file && fgetc(file) == 128);
    fclose(file);
    if (activate) {
        assert(nuc_phase == NUC_WAIT_PAIR);
        nuc_phase = NUC_IDLE;
        ++nuc_applies;
    } else {
        ++nuc_saves;
    }
    return NULL;
}
int liveview_reload_uploaded_table(int is_bpr)
{
    assert(virtual_com_upload_busy());
    if (is_bpr) {
        FILE *file = fopen(BPR_DPC_PATH, "rb");
        assert(file && fgetc(file) == 4);
        fclose(file);
        ++dpc_reloads;
    } else {
        assert(nuc_saves == nuc_reloads + 1);
        ++nuc_reloads;
    }
    return reload_result;
}
int nuc_calibration_phase(void) { return nuc_phase; }
int nuc_calibration_frame_sent(int high) {
    assert(nuc_phase == (high ? NUC_WAIT_HIGH : NUC_WAIT_LOW));
    nuc_frame_sent = 1;
    return 0;
}
int liveview_remote_status(char *p,size_t n) {
    snprintf(p,n,"{\"ok\":true,\"liveview\":true,\"gamma\":false,\"shutter\":\"open\",\"nuc_phase\":%d}",nuc_phase);
    return 0;
}
const char *liveview_remote_test_pattern(unsigned pattern) {
    (void)pattern;
    return "LIVEVIEW_REQUIRED";
}
const char *liveview_remote_nuc(LIVEVIEW_NUC_ACTION action, void *destination) {
    if (action == LIVEVIEW_NUC_START) {
        nuc_phase = NUC_WAIT_LOW;
    } else if (action == LIVEVIEW_NUC_CANCEL) {
        nuc_phase = NUC_IDLE;
        nuc_frame_sent = 0;
    } else if ((action == LIVEVIEW_NUC_LOW && nuc_phase == NUC_WAIT_LOW) ||
               (action == LIVEVIEW_NUC_HIGH && nuc_phase == NUC_WAIT_HIGH)) {
        assert(destination);
        memcpy(destination, raw, sizeof(raw));
    } else if (nuc_frame_sent && ((action == LIVEVIEW_NUC_FINISH_LOW && nuc_phase == NUC_WAIT_LOW) ||
               (action == LIVEVIEW_NUC_FINISH_HIGH && nuc_phase == NUC_WAIT_HIGH))) {
        ++nuc_phase;
        nuc_frame_sent = 0;
    } else {
        return "NUC_WRONG_PHASE";
    }
    return NULL;
}
int liveview_remote_snapshot(int s,uint32_t id) { assert(id);stage=s;++actions;return raw_start_result; }
int liveview_remote_frame_diagnostic(uint32_t id) { assert(id);stage=4;++actions;return raw_start_result; }
int liveview_remote_frame_diagnostic_mode(uint32_t id,int uncached) { assert(id);stage=uncached?5:4;++actions;return raw_start_result; }
int liveview_remote_record_start(int s,unsigned n,uint32_t id) {assert(id);stage=s;count=n;++actions;return raw_start_result;}
int liveview_remote_bpr_record_start(unsigned n,uint32_t id) {assert(id);stage=10;count=n;++actions;return raw_start_result;}
void liveview_remote_bpr_cancel(void) {}
void liveview_remote_record_stop(void) { ++stopped; }
int liveview_remote_capture_busy(void) {return capture_busy || nuc_phase;}
int dfu_update_available(void) {return dfu_available;}
int dfu_update_request_reboot(void)
{
    assert(strstr(reply,"\"accepted\":\"firmware_dfu\""));
    ++dfu_requests;
    return dfu_result;
}
int liveview_remote_ffc(int shading) {stage=shading;++actions;return 0;}
int liveview_remote_ffc_blackbody(void) {stage=2;++actions;return capture_busy ? -1 : 0;}
int liveview_remote_ffc_raw(LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
    capture->count=LIVEVIEW_FFC_RAW_COUNT;
    capture->width=640;
    capture->height=480;
    capture->frame_bytes=sizeof(raw);
    capture->shutter_reopened=ffc_reopen;
    capture->frames=malloc(2U*capture->count*sizeof(raw));
    assert(capture->frames);
    for (unsigned i=0; i<capture->count; ++i) {
        capture->timestamp_us[i]=1000+i;
        memcpy(capture->frames+2*i*sizeof(raw),raw,sizeof(raw));
        memcpy(capture->frames+(2*i+1)*sizeof(raw),raw,sizeof(raw));
    }
    return ffc_calibration_ok ? 0 : -1;
}
void liveview_release_ffc_raw(LIVEVIEW_FFC_RAW_CAPTURE *capture)
{ free(capture->frames); }
int liveview_remote_shutter(int open) {stage=open;++actions;return 0;}
int liveview_remote_gamma(int enabled) {stage=enabled;++actions;return 0;}
static uint16_t sensor_values[ATTO_SENSOR_COUNT] = {0x0200, 0xAE, 0x273, 5};
static int sensor_read_error, sensor_write_error, sensor_writes, sensor_save_error;
static unsigned active_fps = 30;
unsigned liveview_get_fps(void) { return active_fps; }
int liveview_read_sensor(ATTO_SENSOR_FIELD field, uint16_t *value)
{
    if (sensor_read_error) return -1;
    *value = sensor_values[field];
    return 0;
}
const char *app_config_set_sensor(ATTO_SENSOR_FIELD field, uint16_t value, int persist)
{
    assert(persist);
    if (sensor_save_error) return "CFG_SAVE_FAILED";
    ++sensor_writes;
    if (sensor_write_error) return "WRITE_FAILED";
    sensor_values[field] = value;
    return NULL;
}
int liveview_restart(void) {assert(strstr(reply,"reconnect_required"));++actions;return 0;}
static void wait_reply(uint32_t id,const char *match)
{
    struct timespec until;clock_gettime(CLOCK_REALTIME,&until);until.tv_sec+=3;
    pthread_mutex_lock(&lock);
    while(last_response!=id) assert(!pthread_cond_timedwait(&cond,&lock,&until));
    if (!strstr(reply,match)) fprintf(stderr,"request=%u expected=%s response=%s\n",id,match,reply);
    assert(strstr(reply,match));pthread_mutex_unlock(&lock);
}
static void upload_table(const char *kind, const unsigned char *table, size_t size,
                         const char *path, const char *completed, const char *apply)
{
    char command[1024];
    snprintf(command,sizeof(command),"@1000 FILE BEGIN %s %zu %u\r\n",
        kind,size,vcom_crc32(0,table,size));
    rx(command);wait_reply(1000,path);
    unsigned token;
    assert(sscanf(strstr(reply,"\"upload_id\":"),"\"upload_id\":%u",&token)==1);
    assert(virtual_com_upload_busy());
    for (unsigned sequence=0, offset=0; offset<size; ++sequence) {
        unsigned bytes = size - offset < CFG_UPLOAD_CHUNK ? size - offset : CFG_UPLOAD_CHUNK;
        unsigned request=1001+sequence;
        int n=snprintf(command,sizeof(command),"@%u FILE DATA %u %u ",request,token,sequence);
        for (unsigned i=0; i<bytes; ++i)
            snprintf(command+n+2*i,3,"%02x",table[offset+i]);
        strcpy(command+n+2*bytes,"\r\n");
        rx(command);wait_reply(request,"next_sequence");
        offset += bytes;
    }
    snprintf(command,sizeof(command),"@1100 FILE END %u\r\n",token);
    rx(command);wait_reply(1100,completed);
    if (apply) {
        snprintf(command,sizeof(command),"\"apply\":\"%s\"",apply);
        assert(strstr(reply,command));
    } else {
        assert(strstr(reply,"\"ok\":false"));
    }
    assert(!virtual_com_upload_busy());
}
static void upload_dpc(void)
{
    static const unsigned char table[BPR_DPC_TABLE_BYTES]={4,0x80,7,0,0xff,0xff};
    static unsigned char saved[BPR_DPC_TABLE_BYTES];
    upload_table("dpc",table,sizeof(table),BPR_DPC_PATH,"dpc_upload","loaded");
    assert(dpc_reloads == 1);
    reload_result = -1;
    upload_table("dpc",table,sizeof(table),BPR_DPC_PATH,"dpc_upload","reload_failed");
    assert(dpc_reloads == 2);
    reload_result = 0;
    FILE *file=fopen(BPR_DPC_PATH,"rb");
    assert(file && fread(saved,1,sizeof(saved),file)==sizeof(saved));
    assert(!memcmp(saved,table,sizeof(table)));fclose(file);
}
static int send_raw(uint32_t epoch)
{return virtual_com_raw(100,1,epoch,"snapshot","corrected","snapshot_0001_corrected_x8_raw16_640x480.raw",1,123456,raw,sizeof(raw),640,480,0);}
static void *raw_thread(void *unused) {(void)unused;assert(send_raw(virtual_com_session())<0);return NULL;}
int main(int argc,char **argv)
{
    assert(argc==2);snprintf(app_target,sizeof(app_target),"%s.cfg",argv[1]);
    for(size_t i=0;i<sizeof(raw);++i)raw[i]=(unsigned char)(i*37U);
    assert(vcom_crc32(0,"123456789",9)==0xcbf43926U);
    raw_packet_alignment_test();
    assert(!virtual_com_start());virtual_com_link_up();assert(!virtual_com_ready());
    rx("hello\r");
    assert(echo_count == 0);
    rx("\n");
    assert(echo_count == 1);
    rx("@1 GET system status\r\n");wait_reply(1,"HELLO_REQUIRED");
    rx("@2 HEL");rx("LO\r");rx("\n");wait_reply(2,"\"protocol\":1");assert(virtual_com_ready());
    assert(strstr(reply,"\"table_targets\":{\"dpc\":"));
    assert(strstr(reply,"\"nuc_kb_x8\":"));
    assert(strstr(reply,"\"file_download\":true"));
    assert(strstr(reply,"\"record_crc_retry\":true"));
    assert(strstr(reply,"\"snapshot_crc_retry\":true"));
    assert(strstr(reply,"\"bpr_capture\":true"));
    assert(strstr(reply,"\"raw_points\":true"));
    assert(!strstr(reply,"command_api"));
    assert(strstr(reply,"\"firmware_dfu\":false"));
    rx("@850 GET raw points\r\n");wait_reply(850,"\"counts_per_dn\":8");
    assert(!strcmp(reply,"{\"ok\":true,\"counts_per_dn\":8,\"min\":{\"x\":17,\"y\":0,\"value\":0},"
                         "\"max\":{\"x\":30,\"y\":40,\"value\":65535},\"center\":{\"x\":320,\"y\":240,\"value\":19283}}"));
    points_busy=1;
    rx("@851 GET raw points\r\n");wait_reply(851,"CALIBRATION_BUSY");assert(!strstr(reply,"\"min\""));
    points_busy=0;
    rx("@87 EXEC firmware ENTER DFU\r\n");wait_reply(87,"FW_DFU_UNAVAILABLE");
    assert(!dfu_requests);
    dfu_available=1;
    rx("@88 HELLO\r\n");wait_reply(88,"\"firmware_dfu\":true");
    rx("@89 EXEC firmware ENTER DFU extra\r\n");wait_reply(89,"BAD_REQUEST");
    capture_busy=1;
    rx("@90 EXEC firmware ENTER DFU\r\n");wait_reply(90,"FW_UPDATE_BUSY");
    capture_busy=0;
    dfu_result=-1;
    rx("@91 EXEC firmware ENTER DFU\r\n");wait_reply(91,"firmware_dfu");
    struct timespec dfu_deadline;clock_gettime(CLOCK_REALTIME,&dfu_deadline);dfu_deadline.tv_sec+=3;
    pthread_mutex_lock(&lock);
    while(dfu_failed_event!=91)assert(!pthread_cond_timedwait(&cond,&lock,&dfu_deadline));
    assert(dfu_requests==1);pthread_mutex_unlock(&lock);
    uint32_t epoch=virtual_com_session();
    int before_bad_commands=actions;
    rx("@80 SET gamma enable 1\n\r\n@81 EXEC ffc RUN\rbad\r\n@82 GET system status\r\n");
    wait_reply(82,"\"liveview\":true");assert(actions==before_bad_commands);
    rx("@3 GET weighted_mapping clip_limit\r\n");wait_reply(3,"1.2");
    rx("@4 SET weighted_mapping clip_limit 1\r\n");wait_reply(4,"\"apply\":\"frame\"");
    rx("@5 SET weighted_mapping clip_limit 9\r\n");wait_reply(5,"SETTING_REJECTED");
    rx("@6 EXEC raw SNAPSHOT all\r\n");wait_reply(6,"snapshot");assert(stage==-1);
    rx("@7 EXEC raw RECORD agc 3\r\n");wait_reply(7,"recording");assert(stage==2 && count==3);
    rx("@8 EXEC raw RECORD all 3\r\n");wait_reply(8,"BAD_RECORD_REQUEST");
    rx("@83 EXEC raw RECORD corrected 12 BPR\r\n");wait_reply(83,"BAD_RECORD_REQUEST");
    rx("@84 EXEC raw RECORD original 12 BPR extra\r\n");wait_reply(84,"BAD_REQUEST");
    rx("@85 EXEC raw RECORD original 12 BPR\r\n");wait_reply(85,"recording");assert(stage==10 && count==12);
    raw_start_result=LIVEVIEW_RAW_START_SHUTTER_CLOSED;
    rx("@86 EXEC raw RECORD original 12 BPR\r\n");wait_reply(86,"BPR_SHUTTER_CLOSED");
    raw_start_result=LIVEVIEW_RAW_START_OK;
    rx("@9 EXEC ffc SHADING\r\n");wait_reply(9,"completed");assert(stage==1);
    rx("@10 SET shutter state CLOSE\r\n");wait_reply(10,"runtime_only");assert(stage==0);
    rx("@11 SET gamma enable 1\r\n");wait_reply(11,"runtime_only");assert(stage==1);
    raw_start_result=LIVEVIEW_RAW_START_AGC_DISABLED;
    rx("@13 EXEC raw SNAPSHOT agc\r\n");wait_reply(13,"RAW_AGC_DISABLED");
    rx("@14 EXEC raw RECORD agc 30\r\n");wait_reply(14,"RAW_AGC_DISABLED");
    raw_start_result=LIVEVIEW_RAW_START_OK;
    before_bad_commands=actions;
    rx("@15 EXEC raw RECORD dns 30\r\n");wait_reply(15,"BAD_RECORD_REQUEST");
    rx("@16 EXEC raw SNAPSHOT dns\r\n");wait_reply(16,"BAD_RAW_REQUEST");
    assert(actions==before_bad_commands);
    rx("@40 EXEC nuc START extra\r\n");wait_reply(40,"BAD_REQUEST");
    rx("@39 EXEC nuc START 65\r\n");wait_reply(39,"BAD_REQUEST");
    rx("@41 EXEC nuc START\r\n");wait_reply(41,"\"nuc_phase\":1");
    rx("@42 EXEC nuc CAPTURE HIGH\r\n");wait_reply(42,"NUC_WRONG_PHASE");
    rx("@43 EXEC raw SNAPSHOT all\r\n");wait_reply(43,"NUC_BUSY");
    rx("@44 GET system status\r\n");wait_reply(44,"\"nuc_phase\":1");
    rx("@57 FILE BEGIN nuc_kb_x8 1228800 0\r\n");wait_reply(57,"NUC_WRONG_PHASE");
    rx("@58 FILE GET app_cfg\r\n");wait_reply(58,"NUC_BUSY");
    rx("@59 EXEC nuc FINISH LOW\r\n");wait_reply(59,"NUC_WRONG_PHASE");
    rx("@45 EXEC nuc CAPTURE LOW\r\n");wait_reply(45,"\"nuc_phase\":1");
    rx("@60 EXEC nuc CAPTURE LOW\r\n");wait_reply(60,"\"nuc_phase\":1");
    rx("@61 EXEC nuc FINISH LOW\r\n");wait_reply(61,"\"nuc_phase\":2");
    rx("@46 EXEC nuc CAPTURE HIGH\r\n");wait_reply(46,"\"nuc_phase\":2");
    rx("@62 EXEC nuc FINISH HIGH\r\n");wait_reply(62,"\"nuc_phase\":3");
    static const unsigned char pair[2U * NUC_TABLE_BYTES]={128};
    upload_table("nuc_kb_x8",pair,sizeof(pair),NUC_DIR,"nuc_kb_upload","loaded");
    assert(nuc_applies == 1 && nuc_reloads == 0);
    rx("@701 FILE BEGIN nuc_kb_bpr 1245184 0\r\n");wait_reply(701,"NUC_WRONG_PHASE");
    rx("@702 EXEC nuc START\r\n");wait_reply(702,"\"nuc_phase\":1");
    rx("@703 FILE BEGIN nuc_kb_bpr 1245184 0\r\n");wait_reply(703,"NUC_WRONG_PHASE");
    rx("@704 EXEC nuc CAPTURE LOW\r\n");wait_reply(704,"\"nuc_phase\":1");
    rx("@705 EXEC nuc FINISH LOW\r\n");wait_reply(705,"\"nuc_phase\":2");
    rx("@706 EXEC nuc CAPTURE HIGH\r\n");wait_reply(706,"\"nuc_phase\":2");
    rx("@707 EXEC nuc FINISH HIGH\r\n");wait_reply(707,"\"nuc_phase\":3");
    static const unsigned char bundle[2U * NUC_TABLE_BYTES + BPR_DPC_TABLE_BYTES] = {
        128, [2U * NUC_TABLE_BYTES] = 0xff, [2U * NUC_TABLE_BYTES + 1] = 0xff
    };
    upload_table("nuc_kb_bpr",bundle,sizeof(bundle),NUC_DIR,"nuc_kb_bpr_upload","loaded");
    assert(joint_installs == 1 && nuc_phase == NUC_IDLE && nuc_applies == 1 && nuc_reloads == 0);
    rx("@47 EXEC nuc START\r\n");wait_reply(47,"\"nuc_phase\":1");
    mode=2;
    rx("@63 EXEC nuc CAPTURE LOW\r\n");wait_reply(63,"NUC_RAW_TRANSFER_FAILED");
    mode=0;
    rx("@48 GET system status\r\n");wait_reply(48,"\"nuc_phase\":0");
    assert(!virtual_com_upload_busy());
    rx("@65 FILE GET nuc_raw\r\n");wait_reply(65,"UNSUPPORTED_FILE_TYPE");
    const char *profile="fps=60\n";char command[1024];
    FILE *old=fopen(app_target,"wb");assert(old);fputs("previous profile",old);fclose(old);
    snprintf(command,sizeof(command),"@20 FILE BEGIN app_cfg %u %u\r\n",(unsigned)strlen(profile),vcom_crc32(0,profile,strlen(profile)));
    rx(command);wait_reply(20,"upload_id");assert(virtual_com_upload_busy());
    unsigned token;assert(sscanf(strstr(reply,"\"upload_id\":"),"\"upload_id\":%u",&token)==1);
    rx("@21 SET weighted_mapping clip_limit 1\r\n");wait_reply(21,"CFG_UPLOAD_BUSY");
    rx("@22 EXEC raw SNAPSHOT all\r\n");wait_reply(22,"CFG_UPLOAD_BUSY");
    snprintf(command,sizeof(command),"@23 FILE DATA %u 0 6670733d36300a\r\n",token);
    rx(command);wait_reply(23,"\"received\":7");
    snprintf(command,sizeof(command),"@24 FILE END %u\r\n",token);
    rx(command);wait_reply(24,"cfg_upload");assert(!virtual_com_upload_busy());
    assert(strstr(reply,"\"apply\":\"restart\"") && !dpc_reloads && !nuc_reloads);
    const unsigned char bad_fps[] = "fps=25\n";
    app_install_error = APP_CONFIG_INVALID_FPS;
    upload_table("app_cfg",bad_fps,sizeof(bad_fps)-1,app_target,"CFG_INVALID_FPS",NULL);
    const unsigned char bad_cint[] = "sensor_cint=0x6\n";
    app_install_error = APP_CONFIG_INVALID_SENSOR;
    upload_table("app_cfg",bad_cint,sizeof(bad_cint)-1,app_target,"CFG_INVALID_SENSOR",NULL);
    const unsigned char bad_nuc[] = "nuc_correction=2\n";
    app_install_error = APP_CONFIG_INVALID_SETTING;
    upload_table("app_cfg",bad_nuc,sizeof(bad_nuc)-1,app_target,"CFG_INVALID_SETTING",NULL);
    app_install_error = -1;
    upload_table("app_cfg",(const unsigned char *)profile,strlen(profile),app_target,"CFG_SAVE_FAILED",NULL);
    app_install_error = 0;
    old=fopen(app_target,"rb");assert(old);char contents[64]={0};assert(fread(contents,1,sizeof(contents)-1,old)==7);fclose(old);assert(!strcmp(contents,profile));
    snprintf(command,sizeof(command),"@25 FILE BEGIN app_cfg 7 0\r\n");rx(command);wait_reply(25,"upload_id");
    assert(sscanf(strstr(reply,"\"upload_id\":"),"\"upload_id\":%u",&token)==1);
    snprintf(command,sizeof(command),"@26 FILE ABORT %u\r\n",token);rx(command);wait_reply(26,"upload_abort");assert(!virtual_com_upload_busy());
    upload_dpc();
    upload_table("nuc_kb_x8",pair,sizeof(pair),NUC_DIR,"nuc_kb_upload","loaded");
    assert(nuc_reloads == 1);
    static const unsigned char shading[FFC_SHADING_FILE_BYTES]={'F','F','C','S'};
    upload_table("ffc_shading",shading,sizeof(shading),FFC_SHADING_PATH,"ffc_shading_upload","loaded");
    rx("@1101 FILE BEGIN nuc_kb_x8 614400 0\r\n");wait_reply(1101,"UPLOAD_SIZE_REJECTED");
    rx("@1102 FILE BEGIN nuc_kb_x8 1228800 0\r\n");wait_reply(1102,NUC_DIR);
    assert(sscanf(strstr(reply,"\"upload_id\":"),"\"upload_id\":%u",&token)==1);
    snprintf(command,sizeof(command),"@1103 FILE ABORT %u\r\n",token);rx(command);wait_reply(1103,"upload_abort");
    rx("@1104 FILE GET app_cfg\r\n");wait_reply(1104,"\"bytes\":7");
    assert(sscanf(strstr(reply,"\"download_id\":"),"\"download_id\":%u",&token)==1);
    snprintf(command,sizeof(command),"@1105 FILE READ %u 0\r\n",token);
    rx(command);wait_reply(1105,"\"hex\":\"6670733d36300a\"");
    snprintf(command,sizeof(command),"@1106 FILE DONE %u\r\n",token);
    rx(command);wait_reply(1106,"\"completed\":\"file_download\"");
    assert(!virtual_com_upload_busy());
    mode=0;assert(ends==5);assert(!send_raw(epoch));assert(ends==6 && chunks==38);
    /* Save the real C packets for independent Python struct/zlib validation. */
    assert(argc==2);FILE *out=fopen(argv[1],"wb");assert(out);assert(fwrite(wire,1,used,out)==used);fclose(out);
    mode=2;int before=ends;assert(send_raw(epoch)==VCOM_RAW_PC_REJECTED);assert(ends==before && !chunks);
    mode=6;
    assert(send_raw(epoch)==VCOM_RAW_PC_REJECTED && chunks==2 && ends==before);
    assert(virtual_com_raw(100,1,epoch,"recording","original","recording.raw",1,123456,
                           raw,sizeof(raw),640,480,1)==VCOM_RAW_RETRY);
    assert(chunks==2 && ends==before);
    unsigned rejected_transfer=frame_transfer;
    mode=0;
    assert(!virtual_com_raw(100,1,epoch,"recording","original","recording.raw",1,123456,
                            raw,sizeof(raw),640,480,0));
    assert(frame_transfer!=rejected_transfer && chunks==38 && ends==before+1);
    mode=1;assert(send_raw(epoch)==VCOM_RAW_ACK_TIMEOUT);
    mode=4;assert(send_raw(epoch)==VCOM_RAW_ACK_TIMEOUT); /* premature success ACK ignored */
    before=ends;mode=5;assert(send_raw(epoch)==VCOM_RAW_USB_WRITE_FAILED && chunks==25 && ends==before);
    mode=3;assert(send_raw(epoch)==VCOM_RAW_LINK_LOST && !virtual_com_ready());
    virtual_com_link_up();rx("@12 HELLO\r\n");wait_reply(12,"protocol");
    rx("@49 EXEC nuc START\r\n");wait_reply(49,"\"nuc_phase\":1");
    virtual_com_link_down();
    virtual_com_link_up();rx("@50 HELLO\r\n");wait_reply(50,"nuc_raw_calibration");
    assert(strstr(reply,"\"ffc_shading\":"));
    rx("@51 GET system status\r\n");wait_reply(51,"\"nuc_phase\":0");
    assert(send_raw(epoch)<0); /* capture belongs to the previous connection */
    mode=1;before=ends;pthread_t t;assert(!pthread_create(&t,NULL,raw_thread,NULL));
    struct timespec until;clock_gettime(CLOCK_REALTIME,&until);until.tv_sec+=3;
    pthread_mutex_lock(&lock);while(ends==before)assert(!pthread_cond_timedwait(&cond,&lock,&until));pthread_mutex_unlock(&lock);
    virtual_com_stop();pthread_join(t,NULL);assert(!virtual_com_ready());
    assert(!virtual_com_start());virtual_com_link_up();
    rx("@92 HELLO\r\n");wait_reply(92,"firmware_dfu");
    assert(strstr(reply,"\"nuc_unpatched_raw\":true"));
    assert(strstr(reply,"\"nuc_bpr_calibration\":true"));
    assert(strstr(reply,"\"ffc_raw_capture\":true"));
    rx("@95 EXEC ffc RUN RAW extra\r\n");wait_reply(95,"BAD_REQUEST");
    before=ends;
    rx("@96 EXEC ffc RUN RAW\r\n");wait_reply(96,"FFC_RAW_CAPTURE_FAILED_OR_BUSY");
    assert(ends==before);
    pthread_mutex_lock(&lock); used=0; pthread_mutex_unlock(&lock);
    mode=0; ffc_reopen=1;
    rx("@97 EXEC ffc RUN RAW\r\n");wait_reply(97,"\"accepted\":\"ffc_raw\"");
    clock_gettime(CLOCK_REALTIME,&until);until.tv_sec+=5;
    pthread_mutex_lock(&lock);
    while(ffc_raw_event!=97) assert(!pthread_cond_timedwait(&cond,&lock,&until));
    assert(ends==before+8);
    pthread_mutex_unlock(&lock);
    dfu_result=0;
    rx("@93 EXEC firmware ENTER DFU\r\n");wait_reply(93,"firmware_dfu");
    rx("@94 EXEC firmware ENTER DFU\r\n");wait_reply(94,"FW_UPDATE_BUSY");
    assert(dfu_requests==2);
    virtual_com_stop();
    puts("PASS: DFU availability, ACK before reboot, failure event, and duplicate guard");
    puts("PASS: command routing, handshake, CRC/chunk sequence and RAW ACK after PC save");
    puts("PASS: early NACK, premature/missing ACK, disconnect, stale capture and stop cancellation");
}
'''


from test_tdc_generation import gfx_diagnostic_source

TDC_DIAGNOSTIC_SOURCE = gfx_diagnostic_source() + r'''
static int mock_tdc_ready = 1;
const char *liveview_run_tdc_diagnostic(TDC_DIAGNOSTIC *out)
{ return mock_tdc_ready ? tdc_run_diagnostic(out) : "TDC_DIAGNOSTIC_LIVEVIEW_REQUIRED"; }
'''


def main():
    compiler = shutil.which(os.environ.get("CC", "gcc"))
    assert compiler
    env = dict(os.environ)
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="vcom_") as name:
        tmp = Path(name)
        unit, exe, wire = tmp / "service.c", tmp / "service.exe", tmp / "wire.bin"
        unit.write_text(HARNESS + TDC_DIAGNOSTIC_SOURCE + "\nint sensor_temp_read(float *out) {*out=25.0f;return 0;}\nint lens_temp_read(float *out) {*out=26.0f;return 0;}\n", encoding="utf-8")
        subprocess.run([compiler, "-std=gnu11", "-DVCOM_ACK_TIMEOUT_SEC=1",
                        f'-DBPR_DPC_PATH="{tmp.as_posix()}/dpc_table.bin"',
                        f'-DFFC_SHADING_DIR="{tmp.as_posix()}"',
                        f'-DNUC_DIR="{tmp.as_posix()}/nuc"',
                        "-O2", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT), str(unit),
                        "-I", str(ROOT / "tests/mocks"), f'-DTHERMAL_ISP_CONFIG_PATH="{tmp.as_posix()}/isp.cfg"',
                        str(ROOT / "Enhancement/Gamma/gamma.c"), str(ROOT / "Enhancement/Gamma/gamma_profile.c"),
                        str(ROOT / "tests/mocks/isp_gamma.c"),
                        str(ROOT / "Device/CPLD/cpld.c"),
                        str(ROOT / "Control/VirtualCOM/virtual_com.c"),
                        str(ROOT / "Control/VirtualCOM/command_json.c"), str(ROOT / "Control/API/application_command.c"), str(ROOT / "Control/VirtualCOM/command.c"), str(ROOT / "Control/VirtualCOM/vcom_protocol.c"),
                        str(ROOT / "Control/VirtualCOM/cfg_upload.c"), str(ROOT / "Config/config_file.c"),
                        "-pthread", "-lm", "-o", str(exe)], env=env, check=True)
        subprocess.run([str(exe), wire.as_posix()], env=env, check=True, timeout=15)
        stream = wire.read_bytes()
        payload = bytearray()
        expected = bytes((i * 37) & 255 for i in range(640 * 480 * 2))
        completed_raw = []
        while stream:
            magic, version, kind, flags, request, transfer, sequence, size, crc, header_crc = struct.unpack_from("<4sBBH6I", stream)
            assert magic == b"NVC1" and version == 1 and flags == 0
            assert zlib.crc32(stream[:28]) == header_crc
            data = stream[32:32 + size]
            assert len(data) == size and zlib.crc32(data) == crc
            if kind == 3:
                begin = json.loads(data)
                assert begin["counts_per_dn"] == (8 if begin["stage"] == "corrected" else 1)
                payload.clear()
            elif kind == 4:
                payload.extend(data)
            elif kind == 5:
                end = json.loads(data)
                assert end["bytes"] == len(payload) and end["crc32"] == zlib.crc32(payload)
                assert payload == expected
                completed_raw.append((begin["kind"], begin["stage"]))
            stream = stream[32 + size:]
        assert completed_raw == [("nuc", "nuc_low"), ("nuc", "nuc_low"), ("nuc", "nuc_high"),
                             ("nuc", "nuc_low"), ("nuc", "nuc_high"),
                                 ("snapshot", "corrected")]
        print("PASS: independent Python little-endian/header/payload CRC and 614400-byte round trip")


if __name__ == "__main__":
    main()
