#ifndef JM_OTA_CAN_H
#define JM_OTA_CAN_H

#include "ota_core.h"

typedef struct {
    ota_core_t *core;
    bool (*send)(void *data, uint32_t id, const uint8_t *bytes, uint8_t len);
    void *context;
    uint32_t rx_start;
    uint32_t rx_id;
    uint32_t discover_at;
    uint16_t used;
    uint8_t seq;
    uint8_t node;
    uint8_t uid[JM_OTA_UID];
    bool discover_pending;
    bool maintenance;
    bool exit_requested;
    bool halt_transfer;
    uint8_t rx[JM_OTA_RX_BYTES + 2u];
} ota_can_t;

void ota_can_ingest(ota_can_t *can, uint32_t id, const uint8_t *data, uint8_t len, uint32_t now);
void ota_can_poll(ota_can_t *can, uint32_t now);

#endif
