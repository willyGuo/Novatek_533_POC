"""Compile real CDC/command sources against host SDK stubs; no USB/board proof."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
HDAL = r"""
#ifndef TEST_HDAL_H
#define TEST_HDAL_H
#include <stdint.h>
typedef uint8_t UINT8;
typedef uint32_t UINT32;
typedef int32_t INT32;
typedef uintptr_t ULONG;
typedef int BOOL;
#define TRUE 1
#define FALSE 0
#define HD_OK 0
#define DDR_ID0 0
int hd_common_mem_alloc(const char *, uintptr_t *, void **, unsigned int, int);
int hd_common_mem_free(uintptr_t, void *);
int hd_common_mem_flush_cache(void *, unsigned int);
#endif
"""
UVAC = r"""
#include "hdal.h"
typedef int CDC_COM_ID;
#define CDC_COM_1ST 0
#define UVAC_CONFIG_CDC_PSTN_REQUEST_CB 1
#define UVAC_CONFIG_CDC_ENABLE 2
void UVAC_SetConfig(int, ULONG);
INT32 UVAC_ReadCdcData(CDC_COM_ID, void *, UINT32, INT32);
INT32 UVAC_WriteCdcData(CDC_COM_ID, void *, UINT32, INT32);
void UVAC_AbortCdcRead(CDC_COM_ID);
"""
HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <time.h>
#include "hdal.h"
#include "UVAC.h"
#include "Driver/CDC/cdc.h"
#include "Pipeline/command/command.h"

void vos_util_delay_ms(unsigned int n) {
    struct timespec ts = {n / 1000, (n % 1000) * 1000000L};
    nanosleep(&ts, NULL);
}
static unsigned char output[8192];
static size_t used;
static int send_fail;
static int collect(void *ctx, const unsigned char *p, size_t n) {
    (void)ctx;
    if (send_fail) return -1;
    assert(used + n <= sizeof(output));
    memcpy(output + used, p, n); used += n;
    return 0;
}
static void parser_tests(void) {
    COMMAND_STATE s;
    const unsigned char input[] = "hello\r\nworld\r\n\r\ntest\r\n";
    const char expected[] = COMMAND_ECHO_PREFIX "hello\r\n"
        COMMAND_ECHO_PREFIX "world\r\n" COMMAND_ECHO_PREFIX "\r\n"
        COMMAND_ECHO_PREFIX "test\r\n";
    const size_t prefix_length = sizeof(COMMAND_ECHO_PREFIX)-1;
    unsigned char large[COMMAND_LINE_MAX + 1];
    /* Every possible two-chunk split, including the middle of CRLF. */
    for (size_t split = 0; split < sizeof(input); ++split) {
        used = 0; command_reset(&s);
        assert(!command_receive(&s, input, split, collect, NULL));
        assert(!command_receive(&s, input + split, sizeof(input)-1-split, collect, NULL));
        assert(used == sizeof(expected)-1 && !memcmp(output, expected, used));
    }
    command_reset(&s); used = 0;
    memset(large, 'x', sizeof(large));
    assert(!command_receive(&s, large, COMMAND_LINE_MAX, collect, NULL));
    assert(used == 0);
    assert(!command_receive(&s, (const unsigned char *)"\r", 1, collect, NULL));
    assert(used == 0);
    assert(!command_receive(&s, (const unsigned char *)"\n", 1, collect, NULL));
    assert(used == prefix_length + COMMAND_LINE_MAX + 2);
    assert(!memcmp(output, COMMAND_ECHO_PREFIX, prefix_length));
    assert(!memcmp(output + prefix_length, large, COMMAND_LINE_MAX));
    assert(output[used-2] == '\r' && output[used-1] == '\n');
    command_reset(&s); used = 0;
    assert(!command_receive(&s, large, sizeof(large), collect, NULL));
    assert(!command_receive(&s, (const unsigned char *)"\r\nok\r\n", 6, collect, NULL));
    assert(used == prefix_length + 4 &&
        !memcmp(output, COMMAND_ECHO_PREFIX "ok\r\n", used));
    command_reset(&s); used = 0;
    const unsigned char invalid[] = "bad\0tail\r\nonlyLF\n\r\nbare\rCR\r\nrepeated\r\r\nOK\r\n";
    assert(!command_receive(&s, invalid, sizeof(invalid) - 1, collect, NULL));
    assert(used == prefix_length + 4 &&
        !memcmp(output, COMMAND_ECHO_PREFIX "OK\r\n", used));
    command_reset(&s); used = 0; send_fail = 1;
    assert(command_receive(&s, (const unsigned char *)"fail\r\n", 6, collect, NULL) == -1);
    send_fail = 0;
    assert(!command_receive(&s, (const unsigned char *)"next\r\n", 6, collect, NULL));
    assert(used == prefix_length + 6 &&
        !memcmp(output, COMMAND_ECHO_PREFIX "next\r\n", used));
    puts("PASS: CRLF-only echo, fragmented line endings, malformed framing, NUL and overflow recovery");
}

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
static void *buffers[2];
static int alloc_count, fail_alloc, freed, reads, aborted, writes, flushed, synced;
static BOOL (*request_cb)(CDC_COM_ID, UINT8, UINT8 *, UINT32 *);
int hd_common_mem_alloc(const char *name, uintptr_t *pa, void **va, unsigned int n, int ddr) {
    int idx = alloc_count++;
    (void)name; (void)ddr;
    if (alloc_count == fail_alloc) return -1;
    assert(idx < 2); buffers[idx] = malloc(n); assert(buffers[idx]);
    *va = buffers[idx]; *pa = (uintptr_t)(0x10000 + idx * 0x10000);
    return HD_OK;
}
int hd_common_mem_free(uintptr_t pa, void *va) {
    int idx = (int)(pa / 0x10000) - 1;
    assert(idx >= 0 && idx < 2 && buffers[idx] == va);
    free(va); buffers[idx] = NULL; ++freed; return HD_OK;
}
int hd_common_mem_flush_cache(void *va, unsigned int n) {
    assert(va == buffers[1] && n); ++flushed; return HD_OK;
}
int vendor_common_mem_cache_sync(void *va, unsigned int n, int dir) {
    assert(va == buffers[0] && n && dir == 1); ++synced; return HD_OK;
}
void UVAC_SetConfig(int key, ULONG value) {
    if (key == UVAC_CONFIG_CDC_PSTN_REQUEST_CB)
        request_cb = (BOOL (*)(CDC_COM_ID, UINT8, UINT8 *, UINT32 *))value;
    else assert(key == UVAC_CONFIG_CDC_ENABLE && value == TRUE);
}
INT32 UVAC_ReadCdcData(CDC_COM_ID id, void *pa, UINT32 n, INT32 timeout) {
    const char *chunks[] = {"hello\r", "\nsecond\r\n"};
    int result = -1;
    assert(id == 0 && pa == (void *)0x10000 && n >= 16 && timeout > 0);
    pthread_mutex_lock(&lock);
    if (reads < 2) {
        result = (int)strlen(chunks[reads]);
        memcpy(buffers[0], chunks[reads++], result);
    } else {
        while (!aborted) pthread_cond_wait(&cond, &lock);
    }
    pthread_mutex_unlock(&lock);
    return result;
}
INT32 UVAC_WriteCdcData(CDC_COM_ID id, void *pa, UINT32 n, INT32 timeout) {
    assert(id == 0 && pa == (void *)0x20000 && timeout > 0);
    pthread_mutex_lock(&lock);
    assert(flushed > writes);
    assert(!collect(NULL, buffers[1], n)); ++writes;
    pthread_mutex_unlock(&lock);
    return (INT32)n;
}
void UVAC_AbortCdcRead(CDC_COM_ID id) {
    assert(id == 0);
    pthread_mutex_lock(&lock); aborted = 1;
    pthread_cond_broadcast(&cond); pthread_mutex_unlock(&lock);
}
static int driver_send(void *ctx, const unsigned char *p, size_t n) {
    (void)ctx; return cdc_write(p, n);
}
static int receive(void *ctx, const unsigned char *p, size_t n) {
    return command_receive(ctx, p, n, driver_send, NULL);
}
static void driver_tests(void) {
    COMMAND_STATE s;
    UINT8 coding[7]; UINT32 n = 7;
    fail_alloc = 1; assert(cdc_prepare() == -1); assert(freed == 0);
    alloc_count = 0; fail_alloc = 2;
    assert(cdc_prepare() == -1 && freed == 1);
    assert(!cdc_release());
    for (int cycle = 0; cycle < 2; ++cycle) {
        alloc_count = 0; fail_alloc = 0; reads = 0; aborted = 0;
        writes = flushed = synced = 0; used = 0; command_reset(&s);
        assert(!cdc_prepare());
        assert(request_cb && request_cb(0, 0x21, coding, &n));
        assert(n == 7 && coding[0] == 0 && coding[1] == 0xc2 && coding[6] == 8);
        n = 6; assert(!request_cb(0, 0x20, coding, &n));
        n = 7; assert(request_cb(0, 0x20, coding, &n));
        assert(request_cb(0, 0x22, coding, &n));
        assert(!request_cb(0, 0xff, coding, &n));
        assert(!cdc_start(receive, &s));
        assert(cdc_release() == -1);
        int done = 0;
        for (int i = 0; i < 2000 && !done; ++i) {
            pthread_mutex_lock(&lock); done = writes == 2; pthread_mutex_unlock(&lock);
            if (!done) vos_util_delay_ms(1);
        }
        assert(done); assert(!cdc_stop()); assert(!cdc_stop());
        const char expected[] = COMMAND_ECHO_PREFIX "hello\r\n"
            COMMAND_ECHO_PREFIX "second\r\n";
        assert(used == sizeof(expected)-1 && !memcmp(output, expected, used));
        assert(synced == 2 && flushed == 2);
        assert(cdc_write((const unsigned char *)"x", 1) == -1);
        assert(!cdc_release()); assert(!cdc_release());
        assert(!buffers[0] && !buffers[1]);
    }
    puts("PASS: CDC allocation rollback, line coding, PA/cache path, threaded echo, abort/join and reopen");
}
int main(void) { parser_tests(); driver_tests(); return 0; }
"""


def main():
    cc = shutil.which(os.environ.get("CC", "gcc"))
    if not cc:
        raise RuntimeError("A host C compiler is required (CC or gcc)")
    env = dict(os.environ)
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="cdc_echo_") as directory:
        tmp = Path(directory)
        (tmp / "kwrap").mkdir()
        for name, source in {
            "hdal.h": HDAL,
            "UVAC.h": UVAC,
            "vendor_common.h": "#define VENDOR_COMMON_MEM_DMA_FROM_DEVICE 1\n"
                "int vendor_common_mem_cache_sync(void *, unsigned int, int);\n",
            "kwrap/util.h": "void vos_util_delay_ms(unsigned int);\n",
            "test.c": HARNESS,
        }.items():
            (tmp / name).write_text(source, encoding="utf-8")
        exe = tmp / ("test.exe" if os.name == "nt" else "test")
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-pthread",
                        "-I", str(tmp), "-I", str(ROOT), str(tmp / "test.c"),
                        str(ROOT / "Driver/CDC/cdc.c"),
                        str(ROOT / "Pipeline/command/command.c"),
                        "-o", str(exe)], check=True, env=env)
        subprocess.run([str(exe)], check=True, env=env, timeout=15)


if __name__ == "__main__":
    main()
