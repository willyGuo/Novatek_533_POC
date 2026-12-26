#ifndef TEST_HDAL_H
#define TEST_HDAL_H
#include <stdint.h>
typedef uint8_t UINT8;
typedef uint16_t UINT16;
typedef int16_t INT16;
typedef uint32_t UINT32;
typedef int32_t INT32;
typedef uint64_t UINT64;
typedef uintptr_t UINTPTR;
typedef uintptr_t HD_COMMON_MEM_VB_BLK;
typedef int HD_RESULT;
typedef struct { UINTPTR phy_addr[3]; HD_COMMON_MEM_VB_BLK blk; UINT32 loff[3], ph[3]; } HD_VIDEO_FRAME;
#define HD_OK 0
#define FALSE 0
static int fail_cache_after;
static inline int hd_common_mem_flush_cache(void *p, UINT32 n)
{ (void)p; (void)n; return fail_cache_after && --fail_cache_after == 0 ? -7 : 0; }
#endif
