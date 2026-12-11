#ifndef JM_OTA_WIRE_H
#define JM_OTA_WIRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define JM_OTA_LAYOUT          3u
#define JM_OTA_PAGE            2048u
#define JM_OTA_BLOCK           128u
#define JM_OTA_MANIFEST        144u
#define JM_OTA_DIGEST          32u
#define JM_OTA_UID             12u
#define JM_OTA_APP_BASE        0x08008000u
#define JM_OTA_APP_END         0x0803F800u
#define JM_OTA_BACKUP_BASE     0x08040000u
#define JM_OTA_DOWNLOAD_BASE   0x08040800u
#define JM_OTA_LOG0            0x08078000u
#define JM_OTA_LOG1            0x08078800u
#define JM_OTA_PARAMETER       0x08079000u
#define JM_OTA_COGGING         0x0807F800u
#define JM_OTA_MAX_IMAGE       (JM_OTA_APP_END - JM_OTA_APP_BASE)
#define JM_OTA_MAX_PAGES       (JM_OTA_MAX_IMAGE / JM_OTA_PAGE)
#define JM_OTA_MAILBOX_BASE    0x20017F80u
#define JM_OTA_BOOT_VERSION    0x00010000u
#define JM_OTA_CONFIG_SCHEMA   6u

#define JM_OTA_ENTER           0xB2u
#define JM_OTA_BEGIN           0xCCu
#define JM_OTA_WRITE           0xCDu
#define JM_OTA_CONTROL         0xCEu
#define JM_OTA_QUERY           0xCFu
#define JM_OTA_REPLY           0xF7u
#define JM_OTA_DISCOVER        0xF4u
#define JM_OTA_MULTI           0x10000u
#define JM_OTA_RX_BYTES        256u
#define JM_OTA_INFO_BYTES      112u
#define JM_OTA_REQUEST_BYTES   7u
#define JM_OTA_REPLY_BYTES     12u
#define JM_OTA_MAGIC_ENTER     0x31424D4Au /* ASCII JMB1 */

enum jm_ota_state {
    JM_OTA_EMPTY, JM_OTA_CONFIRMED, JM_OTA_RECEIVING, JM_OTA_VERIFIED,
    JM_OTA_ARMED, JM_OTA_TRIAL, JM_OTA_RECOVERY, JM_OTA_INSTALLING, JM_OTA_ROLLBACK
};

enum jm_ota_error {
    JM_OTA_OK = 0, JM_OTA_DENIED = 3, JM_OTA_LENGTH = 6, JM_OTA_BUSY = 12,
    JM_OTA_FLASH = 0x12, JM_OTA_TARGET = 0x40, JM_OTA_SESSION = 0x41,
    JM_OTA_OFFSET = 0x42, JM_OTA_HASH = 0x43, JM_OTA_SIGNATURE = 0x44,
    JM_OTA_SEQUENCE = 0x45, JM_OTA_SCHEMA = 0x46, JM_OTA_TRIAL_FAILED = 0x47
};

enum jm_ota_phase {
    JM_OTA_NO_PHASE, JM_OTA_SAVE_OLD, JM_OTA_WRITE_NEW, JM_OTA_RESTORE_OLD
};

enum jm_ota_mail_command {
    JM_OTA_MAIL_NONE, JM_OTA_MAIL_ENTER, JM_OTA_MAIL_CONFIRM
};

typedef struct {
    uint32_t magic;
    uint32_t command;
    uint32_t active_sid;
    uint32_t confirmed_seq;
    uint32_t confirmed_version;
    uint32_t trial_version;
    uint8_t active_id[JM_OTA_DIGEST];
    uint8_t confirmed_id[JM_OTA_DIGEST];
    uint8_t node;
    uint8_t state;
    uint8_t error;
    uint8_t board;
    uint32_t crc;
} jm_ota_mailbox_t;

static inline uint16_t jm_ota_rd16(const uint8_t *p)
{
    return (uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8u);
}

static inline uint32_t jm_ota_rd32(const uint8_t *p)
{
    return (uint32_t)jm_ota_rd16(p) | ((uint32_t)jm_ota_rd16(p + 2) << 16u);
}

static inline void jm_ota_wr16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8u);
}

static inline void jm_ota_wr32(uint8_t *p, uint32_t v)
{
    jm_ota_wr16(p, (uint16_t)v);
    jm_ota_wr16(p + 2, (uint16_t)(v >> 16u));
}

static inline uint32_t jm_ota_crc32(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = UINT32_MAX;

    while (len-- > 0u) {
        crc ^= *p++;
        for (unsigned bit = 0; bit < 8u; ++bit) {
            crc = (crc >> 1u) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
        }
    }
    return ~crc;
}

#define JM_OTA_MAIL_MAGIC 0x334F4D4Au
static inline bool jm_ota_mail_valid(const jm_ota_mailbox_t *m)
{
    return m->magic == JM_OTA_MAIL_MAGIC &&
           m->crc == jm_ota_crc32(m, offsetof(jm_ota_mailbox_t, crc));
}

static inline void jm_ota_mail_seal(jm_ota_mailbox_t *m)
{
    m->magic = JM_OTA_MAIL_MAGIC;
    m->crc = jm_ota_crc32(m, offsetof(jm_ota_mailbox_t, crc));
}

static inline void jm_ota_info(uint8_t *out, const jm_ota_mailbox_t *m,
                               const uint8_t *uid, uint8_t role, uint32_t hw)
{
    out[0] = role;
    out[1] = 1;
    out[2] = m->board;
    out[3] = JM_OTA_LAYOUT;
    for (unsigned i = 0; i < JM_OTA_UID; ++i) {
        out[4 + i] = uid[i];
    }
    jm_ota_wr32(out + 16, hw);
    jm_ota_wr32(out + 20, JM_OTA_BOOT_VERSION);
    jm_ota_wr16(out + 24, 512);
    jm_ota_wr16(out + 26, JM_OTA_CONFIG_SCHEMA);
    jm_ota_wr16(out + 28, 6); /* Page resume and local rollback. */
    jm_ota_wr16(out + 30, JM_OTA_BLOCK);
    jm_ota_wr32(out + 32, m->active_sid);
    for (unsigned i = 0; i < JM_OTA_DIGEST; ++i) {
        out[36 + i] = m->active_id[i];
        out[68 + i] = m->confirmed_id[i];
    }
    jm_ota_wr32(out + 100, m->confirmed_seq);
    jm_ota_wr32(out + 104, m->error);
    jm_ota_wr32(out + 108, m->confirmed_version);
}

static inline void jm_ota_reply_header(uint8_t *out, uint8_t cmd, uint8_t op,
                                       uint16_t rid, uint32_t sid, uint8_t rc, uint8_t state)
{
    out[0] = cmd;
    out[1] = op;
    jm_ota_wr16(out + 2, rid);
    jm_ota_wr32(out + 4, sid);
    out[8] = rc;
    out[9] = state;
    out[10] = 0;
    out[11] = 0;
}

#endif
