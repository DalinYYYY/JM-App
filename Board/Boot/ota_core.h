#ifndef JM_OTA_CORE_H
#define JM_OTA_CORE_H

#include "jm_ota_wire.h"

typedef struct {
    void *context;
    bool (*read)(void *context, uint32_t address, void *data, size_t len);
    bool (*erase)(void *context, uint32_t address);
    bool (*program)(void *context, uint32_t address, const void *data, size_t len);
} ota_flash_t;

typedef struct {
    uint32_t generation;
    uint32_t sid;
    uint32_t durable;
    uint16_t page;
    uint8_t state;
    uint8_t phase;
    uint8_t node;
    uint8_t error;
    uint8_t reserved[6];
} ota_progress_t;

typedef struct {
    ota_progress_t progress;
    uint8_t confirmed[JM_OTA_MANIFEST];
    uint8_t candidate[JM_OTA_MANIFEST];
} ota_snapshot_t;

typedef struct {
    ota_flash_t flash;
    ota_snapshot_t snapshot;
    uint32_t log_address;
    uint32_t delta_offset;
} ota_journal_t;

typedef struct {
    ota_journal_t journal;
    uint32_t hardware;
    uint32_t next;
    uint8_t board;
    bool failed;
    uint8_t buffer[JM_OTA_PAGE];
} ota_core_t;

enum ota_boot_action { OTA_WAIT, OTA_BOOT_CONFIRMED, OTA_BOOT_TRIAL };

void ota_journal_load(ota_journal_t *journal, const ota_flash_t *flash);
bool ota_journal_commit(ota_journal_t *journal, const ota_snapshot_t *next);

void ota_core_open(ota_core_t *core, const ota_flash_t *flash,
                   uint8_t board, uint32_t hardware);
bool ota_core_set_node(ota_core_t *core, uint8_t node);
uint8_t ota_core_begin(ota_core_t *core, uint32_t sid, const uint8_t *manifest);
uint8_t ota_core_write(ota_core_t *core, uint32_t sid, uint32_t offset,
                       const uint8_t *data);
uint8_t ota_core_control(ota_core_t *core, uint32_t sid, uint8_t op);
bool ota_core_matches(const ota_core_t *core, uint32_t sid, const uint8_t *image_id);
bool ota_core_can_boot(ota_core_t *core);
enum ota_boot_action ota_core_resume(ota_core_t *core, const jm_ota_mailbox_t *confirm);
enum ota_boot_action ota_core_step(ota_core_t *core);
uint16_t ota_core_pages(const ota_core_t *core);
void ota_core_mailbox(const ota_core_t *core, jm_ota_mailbox_t *mail);
uint32_t ota_image_size(const uint8_t *manifest);

#endif
