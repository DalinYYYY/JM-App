#include "jm_ota_app.h"
#include "jm_ota_wire.h"

#if defined(JM_OTA_CE)
#include "main.h"
#include "motor_loop.h"
#include "motor_info_storage.h"
#include "motor_profile.h"
#include "jm_proto_ops.h"
#include "version.h"

#include <string.h>

static jm_ota_mailbox_t boot_info;
static volatile bool hold_output;
static bool entering;
static uint32_t reset_at;

#if MOTOR_PROFILE_CONFIG_VERSION != JM_OTA_CONFIG_SCHEMA
#error "Update the OTA configuration schema"
#endif

/* Keep the signed package metadata tied to the application that was linked. */
const jm_ota_app_identity_t jm_ota_app_identity = {
    .tag = {'J', 'M', 'C', 'E', 'A', 'P', 'P', 1},
    .app_version = ((uint32_t)APP_VERSION_MAJOR << 24) | ((uint32_t)APP_VERSION_MINOR << 16) |
                   ((uint32_t)APP_VERSION_PATCH << 8) | APP_VERSION_BUILD,
    .hardware_version = ((uint32_t)HW_VERSION_MAJOR << 24) | ((uint32_t)HW_VERSION_MINOR << 16) |
                        ((uint32_t)HW_VERSION_PATCH << 8) | HW_VERSION_BUILD,
    .config_schema = JM_OTA_CONFIG_SCHEMA,
    .board = JM_OTA_BOARD_NUMBER,
    .layout = JM_OTA_LAYOUT,
};

static void force_off(void)
{
    GPIOB->BRR = GPIO_PIN_12;
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
}

void jm_ota_app_power(bool enable)
{
    if (enable && !hold_output) {
        GPIOB->BSRR = GPIO_PIN_12;
        SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    } else {
        force_off();
    }
}

static void handoff(uint32_t command, uint8_t node)
{
    jm_ota_mailbox_t mail = boot_info;
    mail.command = command;
    mail.node = node;
    jm_ota_mail_seal(&mail);
    memcpy((void *)JM_OTA_MAILBOX_BASE, &mail, sizeof(mail));
    __DSB();
    NVIC_SystemReset();
}

void jm_ota_app_init(void)
{
    memcpy(&boot_info, (const void *)JM_OTA_MAILBOX_BASE, sizeof(boot_info));
    if (!jm_ota_mail_valid(&boot_info) || boot_info.board != JM_OTA_BOARD_NUMBER) {
        memset(&boot_info, 0, sizeof(boot_info));
        return;
    }
    hold_output = boot_info.state == JM_OTA_TRIAL;
}

bool jm_ota_app_available(void)
{
    return boot_info.magic == JM_OTA_MAIL_MAGIC;
}

bool jm_ota_app_holding(void)
{
    return hold_output;
}

uint8_t jm_ota_app_enter(const uint8_t *payload, uint16_t size, uint8_t node)
{
    motor_loop_t *loop = motor_loop_get();
    jm_feedback_t feedback;
    uint8_t result = JM_OTA_DENIED;

    if (size != 16u || jm_ota_rd32(payload) != JM_OTA_MAGIC_ENTER) {
        return JM_OTA_LENGTH;
    }
    if (memcmp(payload + 4, (const void *)UID_BASE, JM_OTA_UID) != 0) {
        return JM_OTA_TARGET;
    }
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    (void)jm_app_get_feedback(&feedback);
    if (jm_ota_app_available() && !hold_output && !loop->position_config_busy &&
        loop->sys.top_state == TOP_FSM_IDLE && loop->sys.fault_code == 0u &&
        feedback.enable == 0u && feedback.vel >= -0.1f && feedback.vel <= 0.1f) {
        motor_loop_set_cmd(CONTROL_MODE_ENTER_BOOTLOADER);
        if (loop->sys.top_state == TOP_FSM_BOOTLOADER) {
            force_off();
            boot_info.node = node;
            hold_output = true;
            reset_at = HAL_GetTick() + 200u;
            entering = true;
            result = JM_OTA_OK;
        }
    }
    __set_PRIMASK(mask);
    return result;
}

uint16_t jm_ota_app_query(uint8_t *out, const uint8_t *payload, uint16_t size)
{
    if (!jm_ota_app_available() || size != JM_OTA_REQUEST_BYTES ||
        payload[0] != 0u || jm_ota_rd32(payload + 3) != 0u) {
        return 0;
    }
    jm_ota_reply_header(out, JM_OTA_QUERY, 0, jm_ota_rd16(payload + 1), 0,
                        JM_OTA_OK, boot_info.state);
    jm_ota_info(out + JM_OTA_REPLY_BYTES, &boot_info, (const void *)UID_BASE, 0,
                jm_ota_app_identity.hardware_version);
    return JM_OTA_REPLY_BYTES + JM_OTA_INFO_BYTES;
}

void jm_ota_app_poll(bool can_ready)
{
    if (!hold_output) {
        return;
    }
    force_off();
    if (entering) {
        if ((int32_t)(HAL_GetTick() - reset_at) >= 0) {
            handoff(JM_OTA_MAIL_ENTER, boot_info.node);
        }
        return;
    }

    const motor_loop_t *loop = motor_loop_get();
    if (can_ready && HAL_GetTick() >= 500u && loop->sys.top_state == TOP_FSM_IDLE &&
        loop->sys.fault_code == 0u && (FDCAN1->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP)) == 0u &&
        boot_info.trial_version == jm_ota_app_identity.app_version && g_motor_info_storage.inited &&
        (g_motor_info_storage.last_load_status == MOTOR_INFO_STORAGE_OK ||
         g_motor_info_storage.last_load_status == MOTOR_INFO_STORAGE_NO_DATA)) {
        handoff(JM_OTA_MAIL_CONFIRM, boot_info.node);
    }
}
#endif
