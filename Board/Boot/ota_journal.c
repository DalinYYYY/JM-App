#include "ota_core.h"

#include <string.h>

#define OTA_LOG_MAGIC   0x334C4D4Au
#define OTA_LOG_FORMAT  1u
#define OTA_LOG_SEAL    0x314B4F4Au

typedef struct {
    uint32_t magic;
    uint32_t format;
    ota_snapshot_t snapshot;
    uint32_t crc;
    uint32_t reserved;
    uint32_t seal[2];
} ota_log_header_t;

typedef struct {
    ota_progress_t progress;
    uint32_t crc;
    uint32_t reserved;
    uint32_t seal[2];
} ota_log_delta_t;

_Static_assert(sizeof(ota_progress_t) == 24u, "Journal progress format");
_Static_assert(sizeof(ota_log_header_t) == 336u, "Factory journal header format");
_Static_assert(sizeof(ota_log_delta_t) == 40u, "Journal delta format");

static bool sealed(const uint32_t seal[2])
{
    return seal[0] == OTA_LOG_SEAL && seal[1] == ~OTA_LOG_SEAL;
}

static void mark(uint32_t seal[2])
{
    seal[0] = OTA_LOG_SEAL;
    seal[1] = ~OTA_LOG_SEAL;
}

static bool progress_valid(const ota_progress_t *p)
{
    return p->node >= 1u && p->node <= 127u && p->state <= JM_OTA_ROLLBACK &&
           p->page <= JM_OTA_MAX_PAGES && p->phase <= JM_OTA_RESTORE_OLD &&
           p->durable <= JM_OTA_MAX_IMAGE && p->durable % JM_OTA_PAGE == 0u;
}

static bool blank(const void *record, size_t size)
{
    const uint8_t *p = record;
    while (size-- > 0u) {
        if (*p++ != 0xffu) {
            return false;
        }
    }
    return true;
}

static bool read_header(const ota_flash_t *f, uint32_t address, ota_log_header_t *h)
{
    return f->read(f->context, address, h, sizeof(*h)) &&
           h->magic == OTA_LOG_MAGIC && h->format == OTA_LOG_FORMAT &&
           sealed(h->seal) && h->crc == jm_ota_crc32(h, offsetof(ota_log_header_t, crc)) &&
           progress_valid(&h->snapshot.progress);
}

void ota_journal_load(ota_journal_t *j, const ota_flash_t *f)
{
    ota_log_header_t h;
    ota_log_delta_t d;
    const uint32_t pages[] = { JM_OTA_LOG0, JM_OTA_LOG1 };

    memset(j, 0, sizeof(*j));
    j->flash = *f;
    j->snapshot.progress.node = 1u;

    for (unsigned i = 0; i < 2u; ++i) {
        if (read_header(f, pages[i], &h) &&
            (j->log_address == 0u ||
             (int32_t)(h.snapshot.progress.generation - j->snapshot.progress.generation) > 0)) {
            j->snapshot = h.snapshot;
            j->log_address = pages[i];
        }
    }

    if (j->log_address == 0u) {
        return;
    }

    j->delta_offset = sizeof(h);
    while (j->delta_offset + sizeof(d) <= JM_OTA_PAGE) {
        if (!f->read(f->context, j->log_address + j->delta_offset, &d, sizeof(d))) {
            j->delta_offset = JM_OTA_PAGE;
            break;
        }
        if (blank(&d, sizeof(d))) {
            break;
        }
        if (!sealed(d.seal) || d.crc != jm_ota_crc32(&d, offsetof(ota_log_delta_t, crc)) ||
            !progress_valid(&d.progress) ||
            d.progress.generation != j->snapshot.progress.generation + 1u) {
            /* A torn record consumes its double words, even if they look erased. */
            j->delta_offset = JM_OTA_PAGE;
            break;
        }
        j->snapshot.progress = d.progress;
        j->delta_offset += sizeof(d);
    }
}

static bool write_sealed(const ota_flash_t *f, uint32_t address,
                         const void *record, size_t size)
{
    uint8_t readback[sizeof(ota_log_header_t)];
    const uint8_t *bytes = record;
    const size_t body = size - 8u;

    return f->program(f->context, address, bytes, body) &&
           f->read(f->context, address, readback, body) &&
           memcmp(readback, bytes, body) == 0 &&
           f->program(f->context, address + (uint32_t)body, bytes + body, 8u) &&
           f->read(f->context, address + (uint32_t)body, readback, 8u) &&
           memcmp(readback, bytes + body, 8u) == 0;
}

bool ota_journal_commit(ota_journal_t *j, const ota_snapshot_t *next)
{
    ota_snapshot_t snapshot = *next;
    const ota_flash_t *f = &j->flash;

    snapshot.progress.generation = j->snapshot.progress.generation + 1u;
    if (j->log_address != 0u && j->delta_offset + sizeof(ota_log_delta_t) <= JM_OTA_PAGE &&
        memcmp(snapshot.confirmed, j->snapshot.confirmed, sizeof(snapshot.confirmed)) == 0 &&
        memcmp(snapshot.candidate, j->snapshot.candidate, sizeof(snapshot.candidate)) == 0) {
        ota_log_delta_t delta = {0};
        delta.progress = snapshot.progress;
        delta.crc = jm_ota_crc32(&delta, offsetof(ota_log_delta_t, crc));
        mark(delta.seal);
        if (!write_sealed(f, j->log_address + j->delta_offset, &delta, sizeof(delta))) {
            j->delta_offset = JM_OTA_PAGE;
            return false;
        }
        j->delta_offset += sizeof(delta);
    } else {
        ota_log_header_t header = {0};
        const uint32_t address = j->log_address == JM_OTA_LOG0 ? JM_OTA_LOG1 : JM_OTA_LOG0;

        header.magic = OTA_LOG_MAGIC;
        header.format = OTA_LOG_FORMAT;
        header.snapshot = snapshot;
        header.crc = jm_ota_crc32(&header, offsetof(ota_log_header_t, crc));
        mark(header.seal);
        if (!f->erase(f->context, address) || !write_sealed(f, address, &header, sizeof(header))) {
            return false;
        }
        j->log_address = address;
        j->delta_offset = sizeof(header);
    }

    j->snapshot = snapshot;
    return true;
}
