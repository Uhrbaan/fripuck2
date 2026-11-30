#include <string.h>

#include "file_hash.h"

/* CRC-32 (IEEE 802.3 / zlib): reflected, polynomial 0xEDB88320, init/final XOR
 * 0xFFFFFFFF. Same algorithm as zlib.crc32() on the host. */
#define CRC32_POLY 0xEDB88320u

void file_hash_init(file_hash_t* h) {
    if (h != NULL) h->crc = 0xFFFFFFFFu;
}

void file_hash_update(file_hash_t* h, const void* data, size_t len) {
    if (h == NULL || data == NULL) return;

    const uint8_t* p = (const uint8_t*)data;
    uint32_t crc = h->crc;


    for (size_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc >> 1) ^ (CRC32_POLY & (uint32_t)(-(int32_t)(crc & 1u)));
        }
    }

    h->crc = crc;
}

void file_hash_final(const file_hash_t* h, uint8_t out[FILE_HASH_LEN]) {
    uint32_t value = (h != NULL) ? ~h->crc : 0u;
    // Little endian, zero-extended to the 8-byte digest format.
    out[0] = (uint8_t)(value);
    out[1] = (uint8_t)(value >> 8);
    out[2] = (uint8_t)(value >> 16);
    out[3] = (uint8_t)(value >> 24);
    memset(&out[4], 0, FILE_HASH_LEN - 4);
}

void file_hash_buffer(const void* data, size_t len, uint8_t out[FILE_HASH_LEN]) {
    file_hash_t h;
    file_hash_init(&h);
    file_hash_update(&h, data, len);
    file_hash_final(&h, out);
}
