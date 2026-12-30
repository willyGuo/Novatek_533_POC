#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "cfg_upload.h"
#include "vcom_protocol.h"
#include "../../Config/app_config.h"
#include "../../Config/hardware_config.h"
#include "../../Config/config_file.h"
#include "../../Correction/BPR/bpr_table.h"
#include "../../Correction/FFC/ffc_files.h"
#include "../../Correction/NUC/nuc_files.h"
#include "../../Correction/TDC/tdc_files.h"
#include "../../Pipeline/liveview.h"
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

static struct {
    CFG_UPLOAD_INFO info;
    FILE *file;
    FILE *second;
    uint32_t first_size;
    char temporary[512];
    uint32_t expected_crc;
    uint64_t activity_ms;
} upload;
static uint64_t now_ms(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC,&t)) return 0;
    return (uint64_t)t.tv_sec*1000U+(uint64_t)t.tv_nsec/1000000U;
}
int cfg_upload_active(void) { return upload.file != NULL; }
const CFG_UPLOAD_INFO *cfg_upload_info(void) { return &upload.info; }
void cfg_upload_abort(void)
{
    if (upload.file) fclose(upload.file);
    if (upload.second) fclose(upload.second);
    if (*upload.temporary) remove(upload.temporary);
    memset(&upload,0,sizeof(upload));
}
int cfg_upload_expire(uint32_t epoch)
{
    if (cfg_upload_active() && (epoch!=upload.info.epoch ||
        now_ms()-upload.activity_ms>(uint64_t)CFG_UPLOAD_TIMEOUT_SEC*1000U)) {
        cfg_upload_abort();return 1;
    }
    return 0;
}
static int select_target(const char *kind, const char **type, const char **target,
                         uint32_t *exact_size)
{
    if (!kind) return -1;
    *exact_size = 0;
    if (!strcmp(kind, "app_cfg")) {
        *type = "app_cfg";
        *target = app_config_path();
    } else if (!strcmp(kind, "isp_cfg")) {
        *type = "isp_cfg";
        *target = THERMAL_ISP_CONFIG_PATH;
    } else if (!strcmp(kind, "dpc")) {
        *exact_size = BPR_DPC_TABLE_BYTES;
        *type = "dpc";
        *target = BPR_DPC_PATH;
    } else if (!strcmp(kind, "nuc_kb_x8")) {
        *exact_size = 2U * NUC_TABLE_BYTES;
        *type = "nuc_kb_x8";
        *target = NUC_DIR;
    } else if (!strcmp(kind, "ffc_shading")) {
        *exact_size = FFC_SHADING_FILE_BYTES;
        *type = "ffc_shading";
        *target = FFC_SHADING_PATH;
    } else if (!strcmp(kind, "tdc_sensor") || !strcmp(kind, "tdc_lens")) {
        int sensor = !strcmp(kind, "tdc_sensor");
        *type = sensor ? "tdc_sensor" : "tdc_lens";
        *target = sensor ? TDC_FILE_DCC : TDC_FILE_LC;
        *exact_size = TDC_TABLE_BYTES;
    } else return -1;
    return 0;
}

const char *cfg_upload_begin(const char *kind,uint32_t size,uint32_t crc,uint32_t epoch,uint32_t id)
{
    if (cfg_upload_active()) return "UPLOAD_BUSY";
    const char *target, *type;
    uint32_t exact_size;
    /* Joint calibration is upload-only and is scoped to NUC_WAIT_PAIR. */
    int joint = kind && !strcmp(kind, "nuc_kb_bpr");
    if (joint) {
        if (nuc_calibration_phase() != NUC_WAIT_PAIR) return "NUC_WRONG_PHASE";
        type = "nuc_kb_bpr";
        target = NUC_DIR;
        exact_size = 2U * NUC_TABLE_BYTES + BPR_DPC_TABLE_BYTES;
    } else if (select_target(kind, &type, &target, &exact_size)) {
        return "UNSUPPORTED_FILE_TYPE";
    }
    if (!size || size > CFG_UPLOAD_MAX || (exact_size && size != exact_size) || !id || !epoch)
        return "UPLOAD_SIZE_REJECTED";
    const char *stage_target = joint || !strcmp(type, "nuc_kb_x8") ? NUC_DIR "/K_q7.bin" : target;
    memset(&upload,0,sizeof(upload));
    upload.file=config_file_stage(stage_target,upload.temporary,sizeof(upload.temporary));
    if (!upload.file) {
        upload.temporary[0]=0;
        return "UPLOAD_OPEN_FAILED";
    }
    upload.info.id=id;upload.info.size=size;upload.info.epoch=epoch;
    upload.info.kind=type;
    upload.info.target=target;
    upload.expected_crc=crc;upload.activity_ms=now_ms();return NULL;
}
static int nibble(unsigned char ch)
{
    if (ch>='0' && ch<='9') return ch-'0';
    if (ch>='a' && ch<='f') return ch-'a'+10;
    if (ch>='A' && ch<='F') return ch-'A'+10;
    return -1;
}
const char *cfg_upload_data(uint32_t id,uint32_t sequence,const char *hex,uint32_t epoch)
{
    unsigned char bytes[CFG_UPLOAD_CHUNK];
    if (!cfg_upload_active() || upload.info.downloading || id!=upload.info.id || epoch!=upload.info.epoch)
        return "UPLOAD_SESSION_MISMATCH";
    size_t chars=hex?strlen(hex):0,size=chars/2U;
    if (!chars || chars%2 || size>sizeof(bytes) || sequence!=upload.info.sequence ||
        size>upload.info.size-upload.info.received) {
        cfg_upload_abort();return "UPLOAD_SEQUENCE_OR_SIZE";
    }
    for (size_t i=0;i<size;++i) {
        int high=nibble((unsigned char)hex[i*2]),low=nibble((unsigned char)hex[i*2+1]);
        if (high<0 || low<0) { cfg_upload_abort();return "UPLOAD_BAD_HEX"; }
        bytes[i]=(unsigned char)((high<<4)|low);
    }
    if (fwrite(bytes,1,size,upload.file)!=size) { cfg_upload_abort();return "UPLOAD_WRITE_FAILED"; }
    upload.info.crc=vcom_crc32(upload.info.crc,bytes,size);
    upload.info.received+=(uint32_t)size;++upload.info.sequence;upload.activity_ms=now_ms();return NULL;
}
static int valid_dpc_file(const char *path)
{
    FILE *file = fopen(path, "rb");
    if (!file)
        return 0;
    unsigned char table[BPR_DPC_TABLE_BYTES];
    size_t size = fread(table, 1, sizeof(table), file);
    int complete = size == sizeof(table) && fgetc(file) == EOF && !ferror(file);
    return fclose(file) == 0 && complete && bpr_dpc_table_valid(table, size);
}

const char *cfg_upload_end(uint32_t id,uint32_t epoch,int activate_nuc)
{
    if (!cfg_upload_active() || upload.info.downloading || id!=upload.info.id || epoch!=upload.info.epoch)
        return "UPLOAD_SESSION_MISMATCH";
    if (upload.info.received!=upload.info.size || upload.info.crc!=upload.expected_crc) {
        cfg_upload_abort();return "UPLOAD_LENGTH_OR_CRC";
    }
    if (config_file_sync(upload.file)) { cfg_upload_abort();return "UPLOAD_SYNC_FAILED"; }
    int closed=fclose(upload.file);upload.file=NULL;
    if (closed) { cfg_upload_abort();return "UPLOAD_CLOSE_FAILED"; }
    if (!strcmp(upload.info.kind, "nuc_kb_bpr")) {
        const char *error = activate_nuc ? nuc_install_calibration_bundle(upload.temporary) : "NUC_WRONG_PHASE";
        cfg_upload_abort();
        return error;
    }
    if (!strcmp(upload.info.kind, "nuc_kb_x8")) {
        const char *error = nuc_install_table_pair(upload.temporary, activate_nuc);
        cfg_upload_abort();
        return error;
    }
    if (!strcmp(upload.info.kind, "ffc_shading")) {
        const char *error = ffc_install_shading_file(upload.temporary);
        cfg_upload_abort();
        return error;
    }
    int sensor = !strcmp(upload.info.kind, "tdc_sensor");
    if (sensor || !strcmp(upload.info.kind, "tdc_lens")) {
        const char *error = liveview_install_tdc_table(upload.temporary, sensor);
        cfg_upload_abort();
        return error;
    }
    int dpc = !strcmp(upload.info.kind, "dpc");
    if (dpc && !valid_dpc_file(upload.temporary)) {
        cfg_upload_abort();
        return "DPC_FORMAT_REJECTED";
    }
    const char *error = NULL;
    if (!strcmp(upload.info.kind, "app_cfg")) {
        int ret = app_config_install_file(upload.temporary);
        if (ret == APP_CONFIG_INVALID_FPS) error = "CFG_INVALID_FPS";
        else if (ret == APP_CONFIG_INVALID_SENSOR) error = "CFG_INVALID_SENSOR";
        else if (ret == APP_CONFIG_INVALID_SETTING) error = "CFG_INVALID_SETTING";
        else if (ret) error = "CFG_SAVE_FAILED";
    } else if (config_file_commit(upload.temporary, upload.info.target)) {
        error = dpc ? "DPC_SAVE_FAILED" : "CFG_SAVE_FAILED";
    }
    /* The caller has copied metadata for reload and the final response. */
    cfg_upload_abort();
    return error;
}

static uint32_t readable_size(FILE *file)
{
    struct stat st;
    if (fstat(fileno(file), &st) || !S_ISREG(st.st_mode) ||
        st.st_size <= 0 || (uint64_t)st.st_size > CFG_UPLOAD_MAX)
        return 0;
    return (uint32_t)st.st_size;
}

const char *file_download_begin(const char *kind, uint32_t epoch, uint32_t id)
{
    if (cfg_upload_active() || !id || !epoch)
        return "DOWNLOAD_BUSY";
    const char *target, *type;
    uint32_t exact_size;
    if (select_target(kind, &type, &target, &exact_size))
        return "UNSUPPORTED_FILE_TYPE";
    int pair = !strcmp(type, "nuc_kb_x8");
    const char *first = pair ? NUC_DIR "/K_q7.bin" : target;
    upload.file = fopen(first, "rb");
    if (pair)
        upload.second = fopen(NUC_DIR "/B_x8.bin", "rb");
    if (!upload.file || (pair && !upload.second)) {
        cfg_upload_abort();
        return "DOWNLOAD_FILE_MISSING_OR_UNREADABLE";
    }
    uint32_t first_size = readable_size(upload.file);
    uint32_t second_size = pair ? readable_size(upload.second) : 0;
    if (!first_size || (pair && (first_size != NUC_TABLE_BYTES || second_size != NUC_TABLE_BYTES)) ||
        (exact_size && first_size + second_size != exact_size)) {
        cfg_upload_abort();
        return "DOWNLOAD_SIZE_REJECTED";
    }
    upload.info = (CFG_UPLOAD_INFO){.id=id, .epoch=epoch, .size=first_size + second_size,
                                  .kind=type, .target=target, .downloading=1};
    upload.first_size = first_size;
    upload.activity_ms = now_ms();
    return NULL;
}

const char *file_download_read(uint32_t id, uint32_t sequence, uint32_t epoch,
                               char hex[2U * FILE_DOWNLOAD_CHUNK + 1U])
{
    if (!cfg_upload_active() || !upload.info.downloading || id!=upload.info.id || epoch!=upload.info.epoch)
        return "DOWNLOAD_SESSION_MISMATCH";
    if (sequence != upload.info.sequence || upload.info.received >= upload.info.size) {
        cfg_upload_abort();
        return "DOWNLOAD_SEQUENCE_OR_SIZE";
    }

    unsigned char bytes[FILE_DOWNLOAD_CHUNK];
    FILE *file = upload.file;
    uint32_t available = upload.info.size - upload.info.received;
    if (upload.second && upload.info.received < upload.first_size)
        available = upload.first_size - upload.info.received;
    else if (upload.second)
        file = upload.second;
    size_t count = available < sizeof(bytes) ? available : sizeof(bytes);
    if (fread(bytes, 1, count, file) != count) {
        cfg_upload_abort();
        return "DOWNLOAD_READ_FAILED";
    }
    const char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < count; ++i) {
        hex[2U * i] = digits[bytes[i] >> 4];
        hex[2U * i + 1U] = digits[bytes[i] & 15U];
    }
    hex[2U * count] = '\0';
    upload.info.crc = vcom_crc32(upload.info.crc, bytes, count);
    upload.info.received += (uint32_t)count;
    ++upload.info.sequence;
    upload.activity_ms = now_ms();
    return NULL;
}

const char *file_download_end(uint32_t id, uint32_t epoch)
{
    if (!cfg_upload_active() || !upload.info.downloading || id!=upload.info.id || epoch!=upload.info.epoch)
        return "DOWNLOAD_SESSION_MISMATCH";
    int complete = upload.info.received == upload.info.size;
    cfg_upload_abort();
    return complete ? NULL : "DOWNLOAD_LENGTH_MISMATCH";
}
