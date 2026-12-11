#include "ota_core.h"
#include "ota_crypto.h"

#include <string.h>

static uint8_t manifest_check(const ota_core_t *c, const uint8_t *m)
{
    const uint32_t length = jm_ota_rd32(m + 36);
    uint8_t digest[JM_OTA_DIGEST];

    if (memcmp(m, "JMOT", 4) != 0 || m[4] != 1u || m[5] != JM_OTA_MANIFEST ||
        m[6] != c->board || m[7] != JM_OTA_LAYOUT || c->hardware < jm_ota_rd32(m + 8) ||
        c->hardware > jm_ota_rd32(m + 12) || jm_ota_rd32(m + 16) > JM_OTA_BOOT_VERSION ||
        jm_ota_rd32(m + 32) != JM_OTA_APP_BASE || jm_ota_rd32(m + 40) != 0u ||
        jm_ota_rd32(m + 44) != 0u || length == 0u || length > JM_OTA_MAX_IMAGE ||
        length % JM_OTA_PAGE != 0u || jm_ota_rd32(m + 24) == 0u || m[30] != 0u || m[31] != 0u) {
        return JM_OTA_TARGET;
    }
    if (jm_ota_rd16(m + 28) != JM_OTA_CONFIG_SCHEMA) {
        return JM_OTA_SCHEMA;
    }
    ota_sha256(m, 80, digest);
    return ota_verify_signature(digest, m + 80) ? JM_OTA_OK : JM_OTA_SIGNATURE;
}

uint32_t ota_image_size(const uint8_t *m)
{
    const uint32_t length = jm_ota_rd32(m + 36);

    if (memcmp(m, "JMOT", 4) != 0 || length > JM_OTA_MAX_IMAGE || length % JM_OTA_PAGE != 0u) {
        return 0;
    }
    return length;
}

static const ota_progress_t *progress(const ota_core_t *c)
{
    return &c->journal.snapshot.progress;
}

uint16_t ota_core_pages(const ota_core_t *c)
{
    const uint32_t old = ota_image_size(c->journal.snapshot.confirmed);
    const uint32_t new_size = ota_image_size(c->journal.snapshot.candidate);
    return (uint16_t)((old > new_size ? old : new_size) / JM_OTA_PAGE);
}

static bool read_data(ota_core_t *c, uint32_t address, void *data, size_t len)
{
    const ota_flash_t *f = &c->journal.flash;
    return f->read(f->context, address, data, len);
}

static bool vector_ok(const uint8_t vector[8], uint32_t length)
{
    const uint32_t stack = jm_ota_rd32(vector);
    const uint32_t entry = jm_ota_rd32(vector + 4);

    return (stack & 7u) == 0u && stack > 0x20000000u && stack <= JM_OTA_MAILBOX_BASE &&
           (entry & 1u) != 0u && entry >= JM_OTA_APP_BASE + 8u &&
           entry < JM_OTA_APP_BASE + length;
}

static bool image_ok(ota_core_t *c, const uint8_t *m, uint32_t address)
{
    const uint32_t length = ota_image_size(m);
    uint8_t digest[JM_OTA_DIGEST];
    ota_sha256_t sha;

    if (length == 0u || manifest_check(c, m) != JM_OTA_OK) {
        return false;
    }

    ota_sha256_init(&sha);
    for (uint32_t offset = 0; offset < length; offset += JM_OTA_PAGE) {
        if (!read_data(c, address + offset, c->buffer, JM_OTA_PAGE) ||
            (offset == 0u && !vector_ok(c->buffer, length))) {
            return false;
        }
        ota_sha256_update(&sha, c->buffer, JM_OTA_PAGE);
    }
    ota_sha256_end(&sha, digest);
    return memcmp(digest, m + 48, sizeof(digest)) == 0;
}

static bool write_page(ota_core_t *c, uint32_t address)
{
    const ota_flash_t *f = &c->journal.flash;
    uint8_t check[JM_OTA_BLOCK];

    if (!f->erase(f->context, address) ||
        !f->program(f->context, address, c->buffer, JM_OTA_PAGE)) {
        return false;
    }
    for (uint32_t offset = 0; offset < JM_OTA_PAGE; offset += sizeof(check)) {
        if (!read_data(c, address + offset, check, sizeof(check)) ||
            memcmp(check, c->buffer + offset, sizeof(check)) != 0) {
            return false;
        }
    }
    return true;
}

static bool copy_page(ota_core_t *c, uint32_t source, uint32_t destination, bool present)
{
    if (present) {
        if (!read_data(c, source, c->buffer, JM_OTA_PAGE)) {
            return false;
        }
    } else {
        memset(c->buffer, 0xff, sizeof(c->buffer));
    }
    return write_page(c, destination);
}

static bool commit(ota_core_t *c, ota_snapshot_t *s)
{
    if (!ota_journal_commit(&c->journal, s)) {
        c->failed = true;
        return false;
    }
    return true;
}

void ota_core_open(ota_core_t *c, const ota_flash_t *flash, uint8_t board, uint32_t hardware)
{
    memset(c, 0, sizeof(*c));
    ota_journal_load(&c->journal, flash);
    c->board = board;
    c->hardware = hardware;
    c->next = progress(c)->durable;
}

bool ota_core_set_node(ota_core_t *c, uint8_t node)
{
    ota_snapshot_t s = c->journal.snapshot;
    if (c->failed || node == 0u || node > 127u || s.progress.sid != 0u) {
        return false;
    }
    if (s.progress.node == node) {
        return true;
    }
    s.progress.node = node;
    return commit(c, &s);
}

uint8_t ota_core_begin(ota_core_t *c, uint32_t sid, const uint8_t *m)
{
    ota_snapshot_t s = c->journal.snapshot;
    uint8_t rc;

    if (c->failed) {
        return JM_OTA_FLASH;
    }
    if (sid == 0u) {
        return JM_OTA_SESSION;
    }
    if (s.progress.sid == sid && memcmp(s.candidate, m, JM_OTA_MANIFEST) == 0 &&
        (s.progress.state == JM_OTA_RECEIVING || s.progress.state == JM_OTA_VERIFIED)) {
        return JM_OTA_OK;
    }
    if (s.progress.state != JM_OTA_CONFIRMED || s.progress.sid != 0u) {
        return JM_OTA_BUSY;
    }

    rc = manifest_check(c, m);
    if (rc != JM_OTA_OK) {
        return rc;
    }
    if (!image_ok(c, s.confirmed, JM_OTA_APP_BASE)) {
        return JM_OTA_HASH;
    }
    if (jm_ota_rd32(m + 24) <= jm_ota_rd32(s.confirmed + 24) &&
        memcmp(m, s.confirmed, 80) != 0) {
        return JM_OTA_SEQUENCE;
    }

    memcpy(s.candidate, m, sizeof(s.candidate));
    s.progress.sid = sid;
    s.progress.durable = 0u;
    s.progress.page = 0u;
    s.progress.phase = JM_OTA_NO_PHASE;
    s.progress.state = JM_OTA_RECEIVING;
    s.progress.error = 0u;
    c->next = 0;
    return commit(c, &s) ? JM_OTA_OK : JM_OTA_FLASH;
}

uint8_t ota_core_write(ota_core_t *c, uint32_t sid, uint32_t offset, const uint8_t *bytes)
{
    ota_snapshot_t s = c->journal.snapshot;
    const uint32_t total = ota_image_size(s.candidate);
    const uint32_t in_page = offset % JM_OTA_PAGE;

    if (c->failed) {
        return JM_OTA_FLASH;
    }
    if (sid == 0u || sid != s.progress.sid) {
        return JM_OTA_SESSION;
    }
    if (s.progress.state != JM_OTA_RECEIVING) {
        return JM_OTA_DENIED;
    }
    if (total < JM_OTA_BLOCK || offset > total - JM_OTA_BLOCK ||
        offset % JM_OTA_BLOCK != 0u || offset > c->next) {
        return JM_OTA_OFFSET;
    }
    if (offset < c->next) {
        uint8_t existing[JM_OTA_BLOCK];
        const uint8_t *received = c->buffer + in_page;
        if (offset < s.progress.durable) {
            if (!read_data(c, JM_OTA_DOWNLOAD_BASE + offset, existing, sizeof(existing))) {
                return JM_OTA_FLASH;
            }
            received = existing;
        }
        return memcmp(received, bytes, JM_OTA_BLOCK) == 0 ? JM_OTA_OK : JM_OTA_OFFSET;
    }

    memcpy(c->buffer + in_page, bytes, JM_OTA_BLOCK);
    c->next += JM_OTA_BLOCK;
    if (c->next % JM_OTA_PAGE != 0u) {
        return JM_OTA_OK;
    }
    if (!write_page(c, JM_OTA_DOWNLOAD_BASE + s.progress.durable)) {
        c->next = s.progress.durable;
        return JM_OTA_FLASH;
    }
    s.progress.durable = c->next;
    if (!commit(c, &s)) {
        c->next = progress(c)->durable;
        return JM_OTA_FLASH;
    }
    return JM_OTA_OK;
}

static void close_session(ota_snapshot_t *s, uint8_t error)
{
    memset(s->candidate, 0, sizeof(s->candidate));
    s->progress.sid = 0;
    s->progress.state = JM_OTA_CONFIRMED;
    s->progress.phase = JM_OTA_NO_PHASE;
    s->progress.durable = 0;
    s->progress.page = 0;
    s->progress.error = error;
}

uint8_t ota_core_control(ota_core_t *c, uint32_t sid, uint8_t op)
{
    ota_snapshot_t s = c->journal.snapshot;
    ota_progress_t *p = &s.progress;

    if (c->failed) {
        return JM_OTA_FLASH;
    }
    if (op == 4u) { /* EXIT */
        return sid == 0u && ota_core_can_boot(c) ? JM_OTA_OK : JM_OTA_DENIED;
    }
    if (sid == 0u || p->sid != sid) {
        return JM_OTA_SESSION;
    }
    switch (op) {
    case 0: /* VERIFY */
        if (p->state == JM_OTA_VERIFIED) {
            return JM_OTA_OK;
        }
        if (p->state != JM_OTA_RECEIVING || p->durable != ota_image_size(s.candidate)) {
            return JM_OTA_DENIED;
        }
        if (!image_ok(c, s.candidate, JM_OTA_DOWNLOAD_BASE)) {
            return JM_OTA_HASH;
        }
        p->state = JM_OTA_VERIFIED;
        break;
    case 1: /* ACTIVATE */
        if (p->state == JM_OTA_ARMED || p->state == JM_OTA_INSTALLING ||
            p->state == JM_OTA_TRIAL || p->state == JM_OTA_ROLLBACK) {
            return JM_OTA_OK;
        }
        if (p->state != JM_OTA_VERIFIED) {
            return JM_OTA_DENIED;
        }
        p->state = JM_OTA_ARMED;
        break;
    case 2: /* PAUSE */
        if (p->state != JM_OTA_RECEIVING) {
            return JM_OTA_DENIED;
        }
        c->next = p->durable;
        return JM_OTA_OK;
    case 3: /* DISCARD */
        if (p->state != JM_OTA_RECEIVING && p->state != JM_OTA_VERIFIED) {
            return JM_OTA_DENIED;
        }
        if (!image_ok(c, s.confirmed, JM_OTA_APP_BASE)) {
            return JM_OTA_HASH;
        }
        close_session(&s, 0);
        c->next = 0;
        break;
    default:
        return JM_OTA_DENIED;
    }
    return commit(c, &s) ? JM_OTA_OK : JM_OTA_FLASH;
}

bool ota_core_matches(const ota_core_t *c, uint32_t sid, const uint8_t *id)
{
    uint8_t digest[JM_OTA_DIGEST];
    if (sid == 0u || sid != progress(c)->sid) {
        return false;
    }
    ota_sha256(c->journal.snapshot.candidate, 80, digest);
    return memcmp(digest, id, sizeof(digest)) == 0;
}

bool ota_core_can_boot(ota_core_t *c)
{
    return !c->failed && progress(c)->state == JM_OTA_CONFIRMED &&
           image_ok(c, c->journal.snapshot.confirmed, JM_OTA_APP_BASE);
}

enum ota_boot_action ota_core_resume(ota_core_t *c, const jm_ota_mailbox_t *mail)
{
    ota_snapshot_t s = c->journal.snapshot;
    ota_progress_t *p = &s.progress;

    if (p->state != JM_OTA_TRIAL) {
        return OTA_WAIT;
    }
    if (mail != NULL && jm_ota_mail_valid(mail) && mail->command == JM_OTA_MAIL_CONFIRM &&
        ota_core_matches(c, mail->active_sid, mail->active_id) &&
        image_ok(c, s.candidate, JM_OTA_APP_BASE)) {
        memcpy(s.confirmed, s.candidate, sizeof(s.confirmed));
        close_session(&s, 0);
        return commit(c, &s) ? OTA_BOOT_CONFIRMED : OTA_WAIT;
    }
    if (!image_ok(c, s.confirmed, JM_OTA_BACKUP_BASE)) {
        c->failed = true;
        return OTA_WAIT;
    }
    p->state = JM_OTA_ROLLBACK;
    p->phase = JM_OTA_RESTORE_OLD;
    p->page = 0;
    (void)commit(c, &s);
    return OTA_WAIT;
}

enum ota_boot_action ota_core_step(ota_core_t *c)
{
    ota_snapshot_t s = c->journal.snapshot;
    ota_progress_t *p = &s.progress;
    const uint32_t count = ota_core_pages(c);
    const uint32_t old = ota_image_size(s.confirmed);
    const uint32_t new_size = ota_image_size(s.candidate);
    const uint32_t offset = p->page * JM_OTA_PAGE;
    enum ota_boot_action action = OTA_WAIT;

    if (c->failed) {
        return OTA_WAIT;
    }
    switch (p->state) {
    case JM_OTA_ARMED:
        if (!image_ok(c, s.confirmed, JM_OTA_APP_BASE) ||
            !image_ok(c, s.candidate, JM_OTA_DOWNLOAD_BASE)) {
            c->failed = true;
            return OTA_WAIT;
        }
        p->state = JM_OTA_INSTALLING;
        p->phase = JM_OTA_SAVE_OLD;
        p->page = 0;
        break;
    case JM_OTA_INSTALLING:
        if (p->page >= count) {
            if (!image_ok(c, s.confirmed, JM_OTA_BACKUP_BASE)) {
                c->failed = true;
                return OTA_WAIT;
            }
            if (image_ok(c, s.candidate, JM_OTA_APP_BASE)) {
                p->state = JM_OTA_TRIAL;
                p->phase = JM_OTA_NO_PHASE;
                action = OTA_BOOT_TRIAL;
            } else {
                p->state = JM_OTA_ROLLBACK;
                p->phase = JM_OTA_RESTORE_OLD;
                p->page = 0;
            }
        } else if (p->phase == JM_OTA_SAVE_OLD) {
            if (!copy_page(c, JM_OTA_APP_BASE + offset, JM_OTA_BACKUP_BASE + offset, offset < old)) {
                c->failed = true;
                return OTA_WAIT;
            }
            p->phase = JM_OTA_WRITE_NEW;
        } else if (p->phase == JM_OTA_WRITE_NEW) {
            if (!copy_page(c, JM_OTA_DOWNLOAD_BASE + offset, JM_OTA_APP_BASE + offset, offset < new_size)) {
                c->failed = true;
                return OTA_WAIT;
            }
            ++p->page;
            p->phase = JM_OTA_SAVE_OLD;
        } else {
            c->failed = true;
            return OTA_WAIT;
        }
        break;
    case JM_OTA_ROLLBACK:
        if (p->page >= count) {
            if (!image_ok(c, s.confirmed, JM_OTA_APP_BASE)) {
                c->failed = true;
                return OTA_WAIT;
            }
            close_session(&s, JM_OTA_TRIAL_FAILED);
            action = OTA_BOOT_CONFIRMED;
        } else {
            if (!copy_page(c, JM_OTA_BACKUP_BASE + offset, JM_OTA_APP_BASE + offset, offset < old)) {
                c->failed = true;
                return OTA_WAIT;
            }
            ++p->page;
        }
        break;
    default:
        return OTA_WAIT;
    }
    return commit(c, &s) ? action : OTA_WAIT;
}

void ota_core_mailbox(const ota_core_t *c, jm_ota_mailbox_t *m)
{
    const ota_snapshot_t *s = &c->journal.snapshot;

    memset(m, 0, sizeof(*m));
    m->state = s->progress.state;
    m->node = s->progress.node;
    m->board = c->board;
    m->error = c->failed ? JM_OTA_FLASH : s->progress.error;
    m->active_sid = s->progress.sid;
    if (m->active_sid != 0u) {
        ota_sha256(s->candidate, 80, m->active_id);
        m->trial_version = jm_ota_rd32(s->candidate + 20);
    }
    if (ota_image_size(s->confirmed) != 0u) {
        m->confirmed_seq = jm_ota_rd32(s->confirmed + 24);
        m->confirmed_version = jm_ota_rd32(s->confirmed + 20);
        ota_sha256(s->confirmed, 80, m->confirmed_id);
    }
    jm_ota_mail_seal(m);
}
