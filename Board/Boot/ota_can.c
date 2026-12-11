#include "ota_can.h"
#include "crc16.h"

#include <string.h>

static bool reply(ota_can_t *can, uint8_t cmd, uint16_t len, uint8_t *data)
{
    uint32_t id = ((uint32_t)cmd << 8u) | can->node;
    uint8_t frame[8];
    uint8_t seq = 0;
    uint16_t offset = 0;

    if (len <= 8u) {
        return can->send(can->context, id, data, (uint8_t)len);
    }

    id |= JM_OTA_MULTI;
    jm_ota_wr16(data + len, crc16_calc(data, len));
    len += 2u;
    while (offset < len) {
        uint8_t take = (uint8_t)((len - offset) < 7 ? (len - offset) : 7);
        frame[0] = seq++;
        memcpy(frame + 1, data + offset, take);
        offset += take;
        if (offset == len) {
            frame[0] |= 0x80u;
        }
        if (!can->send(can->context, id, frame, take + 1u)) {
            return false;
        }
    }
    return true;
}

static void dispatch(ota_can_t *can, uint8_t cmd, const uint8_t *data, uint16_t len)
{
    ota_core_t *core = can->core;
    const ota_progress_t *p = &core->journal.snapshot.progress;
    uint8_t out[JM_OTA_REPLY_BYTES + JM_OTA_INFO_BYTES + 2u] = {0};
    uint8_t *body = out + JM_OTA_REPLY_BYTES;
    uint16_t count = 0;
    uint8_t rc = JM_OTA_LENGTH;
    uint8_t op;
    uint32_t sid;

    if (cmd == JM_OTA_ENTER) {
        if (len == 4u + JM_OTA_UID && jm_ota_rd32(data) == JM_OTA_MAGIC_ENTER &&
            memcmp(data + 4, can->uid, JM_OTA_UID) == 0) {
            can->maintenance = true;
            can->halt_transfer = false;
        }
        return;
    }

    if (len < JM_OTA_REQUEST_BYTES) {
        return;
    }
    op = data[0];
    sid = jm_ota_rd32(data + 3);
    len -= JM_OTA_REQUEST_BYTES;
    const uint16_t rid = jm_ota_rd16(data + 1);
    data += JM_OTA_REQUEST_BYTES;

    if (cmd == JM_OTA_QUERY && op == 0u && len == 0u && sid == 0u) {
        jm_ota_mailbox_t mail;
        ota_core_mailbox(core, &mail);
        jm_ota_info(body, &mail, can->uid, 1u, core->hardware);
        count = JM_OTA_INFO_BYTES;
        rc = JM_OTA_OK;
    } else if (cmd == JM_OTA_QUERY && op == 1u && len == JM_OTA_DIGEST) {
        rc = ota_core_matches(core, sid, data) ? JM_OTA_OK : JM_OTA_SESSION;
        if (rc == JM_OTA_OK) {
            jm_ota_wr32(body + 8, ota_image_size(core->journal.snapshot.candidate));
            jm_ota_wr16(body + 12, p->page);
            jm_ota_wr16(body + 14, ota_core_pages(core));
            body[16] = p->phase;
            count = 17;
        }
    } else if (cmd == JM_OTA_BEGIN && op == 0u && len == JM_OTA_UID + JM_OTA_MANIFEST) {
        if (memcmp(data, can->uid, JM_OTA_UID) != 0) {
            return;
        }
        rc = can->maintenance && !can->halt_transfer ?
             ota_core_begin(core, sid, data + JM_OTA_UID) : JM_OTA_DENIED;
        count = 8;
    } else if (cmd == JM_OTA_WRITE && op == 0u && len == 4u + JM_OTA_BLOCK) {
        rc = can->halt_transfer ? JM_OTA_DENIED : ota_core_write(core, sid, jm_ota_rd32(data), data + 4);
        count = 8;
    } else if (cmd == JM_OTA_CONTROL && op <= 4u &&
               len == (op == 3u ? JM_OTA_UID + JM_OTA_DIGEST : 0u)) {
        if (op == 3u) {
            if (memcmp(data, can->uid, JM_OTA_UID) != 0) {
                return;
            }
            rc = ota_core_matches(core, sid, data + JM_OTA_UID) ?
                 ota_core_control(core, sid, op) : JM_OTA_SESSION;
        } else {
            rc = can->halt_transfer && op == 1u ? JM_OTA_DENIED : ota_core_control(core, sid, op);
        }
        count = op == 2u ? 8u : 0u;
    }

    if (rc != JM_OTA_OK) {
        count = 0;
    } else if (count == 8u || (cmd == JM_OTA_QUERY && op == 1u)) {
        jm_ota_wr32(body, core->next);
        jm_ota_wr32(body + 4, p->durable);
    }
    jm_ota_reply_header(out, cmd, op, rid, sid, rc, p->state);
    if (reply(can, JM_OTA_REPLY, JM_OTA_REPLY_BYTES + count, out) &&
        rc == JM_OTA_OK && cmd == JM_OTA_CONTROL && op == 4u) {
        can->exit_requested = true;
    }
}

static void discover(ota_can_t *can, const uint8_t *data, uint32_t now)
{
    uint8_t slot_input[16];
    const uint8_t exponent = data[2];
    const uint8_t milliseconds = data[3];

    if (data[0] != 1u || exponent < 6u || exponent > 10u ||
        milliseconds < 1u || milliseconds > 10u) {
        return;
    }

    memcpy(slot_input, can->uid, JM_OTA_UID);
    memcpy(slot_input + JM_OTA_UID, data + 4, 4u);
    can->discover_at = now + (crc16_calc(slot_input, sizeof(slot_input)) % (1u << exponent)) * milliseconds;
    can->discover_pending = true;
}

void ota_can_ingest(ota_can_t *can, uint32_t id, const uint8_t *data, uint8_t len, uint32_t now)
{
    const uint8_t node = (uint8_t)id;
    const uint8_t cmd = (uint8_t)(id >> 8u);
    const bool multi = (id & JM_OTA_MULTI) != 0u;

    if (id > 0x1ffffu || len > 8u) {
        return;
    }
    if (node == 0u && !multi && cmd == JM_OTA_DISCOVER && len == 8u) {
        discover(can, data, now);
        return;
    }
    if ((node == 0u || node == can->node) && !multi && cmd == 0x03u) {
        can->halt_transfer = true;
        can->used = 0;
        return;
    }
    if (node != can->node ||
        (cmd != JM_OTA_ENTER && (cmd < JM_OTA_BEGIN || cmd > JM_OTA_QUERY))) {
        return;
    }
    if (!multi) {
        dispatch(can, cmd, data, len);
        return;
    }
    if (len < 2u) {
        return;
    }

    const uint8_t seq = data[0] & 0x7fu;
    if (seq == 0u) {
        can->used = 0u;
        can->seq = 0u;
        can->rx_id = id;
        can->rx_start = now;
    }

    if (can->rx_id != id || can->seq != seq || now - can->rx_start > 200u ||
        can->used + len - 1u > sizeof(can->rx)) {
        can->rx_id = 0u;
        return;
    }
    memcpy(can->rx + can->used, data + 1, len - 1u);
    can->used += len - 1u;
    ++can->seq;

    if ((data[0] & 0x80u) != 0u) {
        can->rx_id = 0u;
        if (can->used >= 2u &&
            jm_ota_rd16(can->rx + can->used - 2u) == crc16_calc(can->rx, can->used - 2u)) {
            dispatch(can, cmd, can->rx, can->used - 2u);
        }
    }
}

void ota_can_poll(ota_can_t *can, uint32_t now)
{
    if (can->discover_pending && (int32_t)(now - can->discover_at) >= 0) {
        uint8_t fingerprint[8];
        can->discover_pending = false;
        memcpy(fingerprint, can->uid, 5);
        jm_ota_wr16(fingerprint + 5, crc16_calc(can->uid + 5, 7));
        fingerprint[7] = (uint8_t)(crc16_calc(can->uid, JM_OTA_UID) >> 8u);
        (void)reply(can, JM_OTA_DISCOVER, sizeof(fingerprint), fingerprint);
    }
}
