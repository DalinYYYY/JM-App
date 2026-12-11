#include "ota_can.h"
#include "ota_crypto.h"
#include "crc16.h"

#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#define BASE 0x08000000u
#define SID 0x71a1u

static uint8_t flash_contents[512u * 1024u];
static uint8_t original[JM_OTA_MANIFEST + JM_OTA_MAX_IMAGE];
static uint8_t candidate[JM_OTA_MANIFEST + JM_OTA_MAX_IMAGE];
static ota_core_t core;
static ota_can_t can;
static jmp_buf power_out;
static unsigned cut_at;
static unsigned writes;
static uint32_t tick;
static uint16_t request_id;

static uint8_t response[JM_OTA_RX_BYTES];
static uint16_t response_len;
static bool response_done;

static size_t load(const char *path, uint8_t *data, size_t capacity)
{
    FILE *file = fopen(path, "rb");
    assert(file != NULL);
    const size_t size = fread(data, 1u, capacity, file);
    assert(fgetc(file) == EOF && !ferror(file));
    fclose(file);
    return size;
}

static uint8_t *flash_pointer(uint32_t address, size_t size)
{
    assert(address >= BASE && size <= sizeof(flash_contents) && address - BASE <= sizeof(flash_contents) - size);
    return flash_contents + address - BASE;
}

static uint8_t *writable(uint32_t address, size_t size)
{
    assert((address >= JM_OTA_APP_BASE && address + size <= JM_OTA_APP_END) ||
           (address >= JM_OTA_BACKUP_BASE && address + size <= JM_OTA_LOG1 + JM_OTA_PAGE));
    return flash_pointer(address, size);
}

static bool read_memory(void *unused, uint32_t address, void *data, size_t size)
{
    (void)unused;
    memcpy(data, flash_pointer(address, size), size);
    return true;
}

static bool erase_memory(void *unused, uint32_t address)
{
    (void)unused;
    const bool power_cut = ++writes == cut_at;
    uint8_t *page = writable(address, JM_OTA_PAGE);

    assert(address % JM_OTA_PAGE == 0u);
    memset(page, 0xff, power_cut ? JM_OTA_PAGE / 2u : JM_OTA_PAGE);
    if (power_cut) {
        longjmp(power_out, 1);
    }
    return true;
}

static bool program_memory(void *unused, uint32_t address, const void *data, size_t size)
{
    (void)unused;
    const bool power_cut = ++writes == cut_at;
    uint8_t *dst = writable(address, size);
    const uint8_t *src = data;

    assert((address | size) % 8u == 0u);
    for (size_t i = 0; i < (power_cut ? size / 2u : size); ++i) {
        assert((src[i] & dst[i]) == src[i]);
        dst[i] &= src[i];
    }
    if (power_cut) {
        longjmp(power_out, 1);
    }
    return true;
}

static bool catch_can(void *unused, uint32_t id, const uint8_t *bytes, uint8_t size)
{
    (void)unused;
    if (id == (JM_OTA_DISCOVER << 8u | 7u)) {
        assert(size == 8u);
        memcpy(response, bytes, size);
        response_len = size;
        response_done = true;
        return true;
    }
    assert(id == (JM_OTA_MULTI | JM_OTA_REPLY << 8u | 7u));
    const uint8_t seq = bytes[0] & 0x7fu;
    assert(seq == response_len / 7u && response_len + size <= sizeof(response));
    memcpy(response + response_len, bytes + 1u, size - 1u);
    response_len += size - 1u;
    if (bytes[0] & 0x80u) {
        response_len -= 2u;
        assert(jm_ota_rd16(response + response_len) == crc16_calc(response, response_len));
        response_done = true;
    }
    return true;
}

static void reboot(bool confirm)
{
    jm_ota_mailbox_t mail;
    const ota_flash_t sim = { NULL, read_memory, erase_memory, program_memory };
    if (confirm) {
        ota_core_mailbox(&core, &mail);
        mail.command = JM_OTA_MAIL_CONFIRM;
        jm_ota_mail_seal(&mail);
    }

    ota_core_open(&core, &sim, 2u, 0x01000000u);
    can = (ota_can_t){.core = &core, .send = catch_can, .node = 7u};
    memcpy(can.uid, "0123456789AB", sizeof(can.uid));
    (void)ota_core_resume(&core, confirm ? &mail : NULL);
}

static void send_wire(uint8_t cmd, uint8_t *payload, uint16_t size)
{
    uint32_t id = ((uint32_t)cmd << 8u) | can.node;
    if (size <= 8u) {
        ota_can_ingest(&can, id, payload, (uint8_t)size, tick++);
        return;
    }

    id |= JM_OTA_MULTI;
    jm_ota_wr16(payload + size, crc16_calc(payload, size));
    size += 2u;
    uint16_t offset = 0;
    uint8_t seq = 0;
    while (offset < size) {
        uint8_t frame[8];
        const uint8_t take = (uint8_t)((size - offset) < 7 ? (size - offset) : 7);
        frame[0] = seq++;
        memcpy(frame + 1, payload + offset, take);
        offset += take;
        if (offset == size) {
            frame[0] |= 0x80u;
        }
        ota_can_ingest(&can, id, frame, take + 1u, tick++);
    }
}

static uint8_t request(uint8_t cmd, uint8_t op, uint32_t sid, const void *body, uint16_t size)
{
    uint8_t payload[JM_OTA_RX_BYTES + 2u] = {0};
    payload[0] = op;
    jm_ota_wr16(payload + 1, ++request_id);
    jm_ota_wr32(payload + 3, sid);
    if (size > 0u) {
        memcpy(payload + 7, body, size);
    }

    response_len = 0;
    response_done = false;
    send_wire(cmd, payload, size + 7u);
    assert(response_done && response_len >= JM_OTA_REPLY_BYTES &&
           response[0] == cmd && response[1] == op && jm_ota_rd16(response + 2) == request_id &&
           jm_ota_rd32(response + 4) == sid);
    return response[8];
}

static void enter_maintenance(void)
{
    uint8_t enter[18];
    jm_ota_wr32(enter, JM_OTA_MAGIC_ENTER);
    memcpy(enter + 4, can.uid, JM_OTA_UID);
    send_wire(JM_OTA_ENTER, enter, 16u);
    assert(can.maintenance);
}

static void program_block(uint32_t offset)
{
    uint8_t block[4 + JM_OTA_BLOCK];
    jm_ota_wr32(block, offset);
    memcpy(block + 4, candidate + JM_OTA_MANIFEST + offset, JM_OTA_BLOCK);
    assert(request(JM_OTA_WRITE, 0u, SID, block, sizeof(block)) == JM_OTA_OK);
}

static void run_swap(enum ota_boot_action expected)
{
    for (unsigned n = 0; n < 3u * JM_OTA_MAX_PAGES + 5u; ++n) {
        const enum ota_boot_action action = ota_core_step(&core);
        assert(!core.failed);
        if (action != OTA_WAIT) {
            assert(action == expected);
            return;
        }
    }
    assert(!"swap did not terminate");
}

static void start_download(void)
{
    uint8_t begin[JM_OTA_UID + JM_OTA_MANIFEST];
    memcpy(begin, can.uid, JM_OTA_UID);
    memcpy(begin + JM_OTA_UID, candidate, JM_OTA_MANIFEST);
    enter_maintenance();
    begin[JM_OTA_UID + 95] ^= 1u;
    assert(request(JM_OTA_BEGIN, 0, SID, begin, sizeof(begin)) == JM_OTA_SIGNATURE);
    begin[JM_OTA_UID + 95] ^= 1u;
    assert(request(JM_OTA_BEGIN, 0, SID, begin, sizeof(begin)) == JM_OTA_OK);
}

int main(int argc, char **argv)
{
    assert(argc == 4);
    const size_t original_size = load(argv[1], original, sizeof(original)) - JM_OTA_MANIFEST;
    const size_t candidate_size = load(argv[2], candidate, sizeof(candidate)) - JM_OTA_MANIFEST;
    memset(flash_contents, 0xff, sizeof(flash_contents));

    const size_t seed_size = load(argv[3], flash_pointer(JM_OTA_LOG0, 336u), 336u);
    assert(seed_size == 336u);
    memcpy(flash_pointer(JM_OTA_APP_BASE, original_size), original + JM_OTA_MANIFEST, original_size);
    memset(flash_pointer(JM_OTA_COGGING, JM_OTA_PAGE), 0x5a, JM_OTA_PAGE);

    reboot(false);
    assert(ota_core_can_boot(&core));
    assert(request(JM_OTA_QUERY, 0, 0, NULL, 0) == JM_OTA_OK);
    assert(response_len == JM_OTA_REPLY_BYTES + JM_OTA_INFO_BYTES && response[12] == 1u);
    const uint8_t f4[8] = {1u, 1u, 8u, 2u, 1u, 2u, 3u, 4u};
    ota_can_ingest(&can, JM_OTA_DISCOVER << 8u, f4, sizeof(f4), tick);
    ota_can_poll(&can, tick + 512u);
    assert(response_done && response_len == 8u && memcmp(response, can.uid, 5) == 0);

    start_download();
    for (uint32_t i = 0; i < JM_OTA_PAGE - JM_OTA_BLOCK; i += JM_OTA_BLOCK) {
        program_block(i);
    }

    if (setjmp(power_out) == 0) {
        cut_at = writes + 2u; /* Program of the first download page. */
        program_block(JM_OTA_PAGE - JM_OTA_BLOCK);
        assert(!"missing power cut during download");
    }
    cut_at = 0;
    reboot(false);
    assert(core.next == 0u && core.journal.snapshot.progress.state == JM_OTA_RECEIVING);
    assert(memcmp(flash_pointer(JM_OTA_APP_BASE, original_size), original + JM_OTA_MANIFEST, original_size) == 0);
    uint8_t image_id[32];
    ota_sha256(candidate, 80, image_id);
    assert(request(JM_OTA_QUERY, 1, SID, image_id, sizeof(image_id)) == JM_OTA_OK);

    for (uint32_t i = 0; i < JM_OTA_PAGE - JM_OTA_BLOCK; i += JM_OTA_BLOCK) {
        program_block(i);
    }
    if (setjmp(power_out) == 0) {
        cut_at = writes + 4u; /* A partially written journal seal must be ignored. */
        program_block(JM_OTA_PAGE - JM_OTA_BLOCK);
        assert(!"missing power cut at the journal commit");
    }
    cut_at = 0;
    reboot(false);
    assert(core.next == 0u);

    for (uint32_t i = 0; i < candidate_size; i += JM_OTA_BLOCK) {
        program_block(i);
    }
    assert(request(JM_OTA_CONTROL, 0, SID, NULL, 0) == JM_OTA_OK);
    assert(request(JM_OTA_CONTROL, 1, SID, NULL, 0) == JM_OTA_OK);

    assert(ota_core_step(&core) == OTA_WAIT); /* ARMED to INSTALLING. */
    assert(ota_core_step(&core) == OTA_WAIT); /* Old A page is durable in B. */
    if (setjmp(power_out) == 0) {
        cut_at = writes + 2u; /* A page is partially written. */
        (void)ota_core_step(&core);
        assert(!"missing power cut during installation");
    }
    cut_at = 0;
    reboot(false);
    assert(core.journal.snapshot.progress.phase == JM_OTA_WRITE_NEW);
    run_swap(OTA_BOOT_TRIAL);
    assert(memcmp(flash_pointer(JM_OTA_APP_BASE, candidate_size), candidate + JM_OTA_MANIFEST, candidate_size) == 0);
    assert(memcmp(flash_pointer(JM_OTA_BACKUP_BASE, original_size), original + JM_OTA_MANIFEST, original_size) == 0);

    reboot(false); /* Reset before the application confirms. */
    assert(core.journal.snapshot.progress.state == JM_OTA_ROLLBACK);
    if (setjmp(power_out) == 0) {
        cut_at = writes + 2u;
        (void)ota_core_step(&core);
        assert(!"missing power cut during rollback");
    }
    cut_at = 0;
    reboot(false);
    run_swap(OTA_BOOT_CONFIRMED);
    assert(ota_core_can_boot(&core) && core.journal.snapshot.progress.error == JM_OTA_TRIAL_FAILED);
    assert(memcmp(flash_pointer(JM_OTA_APP_BASE, original_size), original + JM_OTA_MANIFEST, original_size) == 0);
    for (size_t i = original_size; i < candidate_size; ++i) {
        assert(*flash_pointer(JM_OTA_APP_BASE + (uint32_t)i, 1) == 0xffu);
    }

    start_download();
    for (uint32_t i = 0; i < candidate_size; i += JM_OTA_BLOCK) {
        program_block(i);
    }
    assert(request(JM_OTA_CONTROL, 0, SID, NULL, 0) == JM_OTA_OK);
    assert(request(JM_OTA_CONTROL, 1, SID, NULL, 0) == JM_OTA_OK);
    run_swap(OTA_BOOT_TRIAL);
    reboot(true);
    assert(ota_core_can_boot(&core));
    assert(memcmp(core.journal.snapshot.confirmed, candidate, JM_OTA_MANIFEST) == 0);
    for (unsigned i = 0; i < JM_OTA_PAGE; ++i) {
        assert(flash_pointer(JM_OTA_COGGING, JM_OTA_PAGE)[i] == 0x5au);
    }

    puts("CE signed OTA on CAN: download resume, interrupted swap, interrupted rollback, confirmation, cogging preserved");
    return 0;
}
