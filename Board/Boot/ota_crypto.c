#include "ota_crypto.h"
#include "ota_public_key.h"
#include "uECC.h"

#include <string.h>

/* FIPS 180-4, SHA-256. Words are decoded explicitly on either host byte order. */
static const uint32_t k[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2
};

static uint32_t rotate(uint32_t v, unsigned n)
{
    return (v >> n) | (v << (32u - n));
}

static void compress(ota_sha256_t *sha, const uint8_t *block)
{
    uint32_t w[64];

    for (unsigned i = 0; i < 16u; ++i) {
        const uint8_t *p = block + i * 4u;
        w[i] = ((uint32_t)p[0] << 24u) | ((uint32_t)p[1] << 16u) |
               ((uint32_t)p[2] << 8u) | (uint32_t)p[3];
    }
    for (unsigned i = 16; i < 64u; ++i) {
        uint32_t a = w[i - 15u];
        uint32_t b = w[i - 2u];
        w[i] = w[i - 16u] + (rotate(a, 7) ^ rotate(a, 18) ^ (a >> 3)) +
               w[i - 7u] + (rotate(b, 17) ^ rotate(b, 19) ^ (b >> 10));
    }

    uint32_t a = sha->hash[0], b = sha->hash[1], c = sha->hash[2], d = sha->hash[3];
    uint32_t e = sha->hash[4], f = sha->hash[5], g = sha->hash[6], h = sha->hash[7];

    for (unsigned i = 0; i < 64u; ++i) {
        const uint32_t choose = (e & f) ^ (~e & g);
        const uint32_t majority = (a & b) ^ (a & c) ^ (b & c);
        const uint32_t t1 = h + (rotate(e, 6) ^ rotate(e, 11) ^ rotate(e, 25)) + choose + k[i] + w[i];
        const uint32_t t2 = (rotate(a, 2) ^ rotate(a, 13) ^ rotate(a, 22)) + majority;

        h = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }
    sha->hash[0] += a;
    sha->hash[1] += b;
    sha->hash[2] += c;
    sha->hash[3] += d;
    sha->hash[4] += e;
    sha->hash[5] += f;
    sha->hash[6] += g;
    sha->hash[7] += h;
}

void ota_sha256_init(ota_sha256_t *sha)
{
    static const uint32_t initial[8] = {
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19
    };
    sha->size = 0;
    memcpy(sha->hash, initial, sizeof(initial));
}

void ota_sha256_update(ota_sha256_t *sha, const void *data, size_t size)
{
    const uint8_t *p = data;
    size_t used = (size_t)(sha->size % 64u);

    sha->size += size;
    while (size > 0u) {
        const size_t free_bytes = 64u - used;
        const size_t take = size < free_bytes ? size : free_bytes;

        memcpy(sha->buffer + used, p, take);
        p += take;
        size -= take;
        used += take;
        if (used == 64u) {
            compress(sha, sha->buffer);
            used = 0;
        }
    }
}

void ota_sha256_end(ota_sha256_t *sha, uint8_t digest[32])
{
    uint8_t padding[64] = {0x80};
    uint8_t length[8];
    const uint64_t bits = sha->size * 8u;
    const size_t used = (size_t)(sha->size % 64u);

    for (unsigned i = 0; i < 8u; ++i) {
        length[7u - i] = (uint8_t)(bits >> (8u * i));
    }
    ota_sha256_update(sha, padding, used < 56u ? 56u - used : 120u - used);
    ota_sha256_update(sha, length, sizeof(length));

    for (unsigned i = 0; i < 8u; ++i) {
        for (unsigned j = 0; j < 4u; ++j) {
            digest[i * 4u + j] = (uint8_t)(sha->hash[i] >> (24u - 8u * j));
        }
    }
}

void ota_sha256(const void *data, size_t size, uint8_t digest[32])
{
    ota_sha256_t sha;
    ota_sha256_init(&sha);
    ota_sha256_update(&sha, data, size);
    ota_sha256_end(&sha, digest);
}

bool ota_verify_signature(const uint8_t digest[32], const uint8_t signature[64])
{
    return uECC_verify(jm_ota_public_key, digest, 32, signature, uECC_secp256r1()) == 1;
}
