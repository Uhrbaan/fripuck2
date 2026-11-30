#ifndef FILE_HASH_H
#define FILE_HASH_H

#include <stddef.h>
#include <stdint.h>

/** Length of a digest produced by file_hash_update(), in bytes. */
#define FILE_HASH_LEN 8

/**
 * @brief Running CRC-32 (IEEE 802.3, as zlib) over a file, truncated to 64 bits.
 *
 * Used to skip re-uploading a file that did not change. It is not a cryptographic
 * hash on purpose: the two chips only need to agree cheaply, and both already have
 * a CRC-32 implementation. The 8-byte digest is the 32-bit CRC zero-extended, so a
 * future switch to SHA-256 can be detected by the digest length.
 */
typedef struct {
    uint32_t crc; /**< Running CRC-32 value. */
} file_hash_t;

/** @brief Initialises a running hash. */
void file_hash_init(file_hash_t* h);

/** @brief Feeds @p len bytes into the running hash. */
void file_hash_update(file_hash_t* h, const void* data, size_t len);

/** @brief Writes FILE_HASH_LEN bytes of digest into @p out. */
void file_hash_final(const file_hash_t* h, uint8_t out[FILE_HASH_LEN]);

/**
 * @brief One-shot helper: hashes a whole buffer.
 * @param out Receives FILE_HASH_LEN bytes.
 */
void file_hash_buffer(const void* data, size_t len, uint8_t out[FILE_HASH_LEN]);

#endif
