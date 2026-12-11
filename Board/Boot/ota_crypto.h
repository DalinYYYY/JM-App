#ifndef JM_OTA_CRYPTO_H
#define JM_OTA_CRYPTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t hash[8];
    uint64_t size;
    uint8_t buffer[64];
} ota_sha256_t;

void ota_sha256_init(ota_sha256_t *sha);
void ota_sha256_update(ota_sha256_t *sha, const void *data, size_t size);
void ota_sha256_end(ota_sha256_t *sha, uint8_t digest[32]);
void ota_sha256(const void *data, size_t size, uint8_t digest[32]);
bool ota_verify_signature(const uint8_t digest[32], const uint8_t signature[64]);

#endif
