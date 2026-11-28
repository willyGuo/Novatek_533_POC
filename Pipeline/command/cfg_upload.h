#ifndef CFG_UPLOAD_H
#define CFG_UPLOAD_H
#include <stddef.h>
#include <stdint.h>

#define CFG_UPLOAD_CHUNK 256U
#define FILE_DOWNLOAD_CHUNK 1024U
#define CFG_UPLOAD_MAX (2U*1024U*1024U)
#ifndef CFG_UPLOAD_TIMEOUT_SEC
#define CFG_UPLOAD_TIMEOUT_SEC 30U
#endif
typedef struct {
    uint32_t id,sequence,received,size,crc,epoch;
    const char *kind,*target;
    int downloading;
} CFG_UPLOAD_INFO;
/* Owned by the command worker; no filesystem work runs on the CDC RX thread. */
int cfg_upload_active(void);
const CFG_UPLOAD_INFO *cfg_upload_info(void);
const char *cfg_upload_begin(const char *kind,uint32_t size,uint32_t crc,uint32_t epoch,uint32_t id);
const char *cfg_upload_data(uint32_t id,uint32_t sequence,const char *hex,uint32_t epoch);
const char *cfg_upload_end(uint32_t id,uint32_t epoch,int activate_nuc);
const char *file_download_begin(const char *kind,uint32_t epoch,uint32_t id);
const char *file_download_read(uint32_t id,uint32_t sequence,uint32_t epoch,
                               char hex[2U * FILE_DOWNLOAD_CHUNK + 1U]);
const char *file_download_end(uint32_t id,uint32_t epoch);
void cfg_upload_abort(void);
/* Cancels on link generation change or inactivity; returns 1 when cancelled. */
int cfg_upload_expire(uint32_t epoch);
#endif
