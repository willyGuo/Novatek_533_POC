#ifndef VCOM_PROTOCOL_H
#define VCOM_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>

#define VCOM_HEADER_SIZE 32U
#define VCOM_PAYLOAD_MAX 32768U
#define VCOM_RAW_CHUNK 16384U
enum { VCOM_RESPONSE=1, VCOM_EVENT=2, VCOM_RAW_BEGIN=3, VCOM_RAW_DATA=4, VCOM_RAW_END=5 };
typedef int (*VCOM_WRITE)(void *, const unsigned char *, size_t);
/* All integers are explicitly little-endian. CRC32 matches zlib.crc32. */
uint32_t vcom_crc32(uint32_t previous, const void *data, size_t size);
int vcom_write_frame(VCOM_WRITE write, void *context, unsigned type,
    uint32_t request_id, uint32_t transfer_id, uint32_t sequence,
    const void *payload, size_t size);
#endif
