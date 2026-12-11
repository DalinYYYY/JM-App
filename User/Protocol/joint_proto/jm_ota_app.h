#ifndef JM_OTA_APP_H
#define JM_OTA_APP_H

#if defined(JM_OTA_CE)
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t tag[8];
    uint32_t app_version;
    uint32_t hardware_version;
    uint16_t config_schema;
    uint8_t board;
    uint8_t layout;
} jm_ota_app_identity_t;

extern const jm_ota_app_identity_t jm_ota_app_identity;

void jm_ota_app_init(void);
bool jm_ota_app_available(void);
bool jm_ota_app_holding(void);
void jm_ota_app_power(bool enable);
uint8_t jm_ota_app_enter(const uint8_t *payload, uint16_t size, uint8_t node);
uint16_t jm_ota_app_query(uint8_t *reply, const uint8_t *payload, uint16_t size);
void jm_ota_app_poll(bool can_ready);
#endif

#endif
