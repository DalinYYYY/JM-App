#include "ota_can.h"

#include "stm32g4xx_hal.h"
#include "version.h"

#include <string.h>

#define FLASH_LIMIT 0x08080000u
#define SR_ERRORS (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | \
                   FLASH_SR_PGAERR | FLASH_SR_SIZERR | FLASH_SR_PGSERR | \
                   FLASH_SR_MISERR | FLASH_SR_FASTERR | FLASH_SR_RDERR | FLASH_SR_OPTVERR)

static ota_core_t core;
static ota_can_t link;
static FDCAN_HandleTypeDef fdcan;
static bool flash_layout_ok;
static volatile bool ecc_error;

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void);
void NMI_Handler(void);
void SysTick_Handler(void);
void Error_Handler(void);

_Static_assert(sizeof(jm_ota_mailbox_t) <= 128u, "Shared SRAM allocation");

__attribute__((used, section(".isr_vector")))
const uintptr_t jm_boot_vectors[16] = {
    (uintptr_t)&_estack, (uintptr_t)Reset_Handler, (uintptr_t)NMI_Handler,
    (uintptr_t)Error_Handler, (uintptr_t)Error_Handler, (uintptr_t)Error_Handler, (uintptr_t)Error_Handler,
    0, 0, 0, 0, (uintptr_t)Error_Handler, (uintptr_t)Error_Handler, 0,
    (uintptr_t)Error_Handler, (uintptr_t)SysTick_Handler
};

static void gate_off(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIOB->BRR = GPIO_PIN_12;
    GPIO_InitTypeDef pin = { .Pin = GPIO_PIN_12, .Mode = GPIO_MODE_OUTPUT_PP,
                            .Pull = GPIO_PULLDOWN, .Speed = GPIO_SPEED_FREQ_LOW };
    HAL_GPIO_Init(GPIOB, &pin);
}

void Error_Handler(void)
{
    __disable_irq();
    gate_off();
    for (;;) {
        __NOP();
    }
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void NMI_Handler(void)
{
    if ((FLASH->ECCR & FLASH_ECCR_ECCD) != 0u) {
        ecc_error = true;
        FLASH->ECCR |= FLASH_ECCR_ECCD;
    } else {
        Error_Handler();
    }
}

static bool read_flash(void *ctx, uint32_t address, void *data, size_t size)
{
    (void)ctx;
    if (address < FLASH_BASE || address >= FLASH_LIMIT || size > FLASH_LIMIT - address) {
        return false;
    }
    ecc_error = false;
    memcpy(data, (const void *)(uintptr_t)address, size);
    return !ecc_error;
}

static bool writable(uint32_t address, size_t size)
{
    return flash_layout_ok && size > 0u &&
           ((address >= JM_OTA_APP_BASE && address < JM_OTA_APP_END && size <= JM_OTA_APP_END - address) ||
            (address >= JM_OTA_BACKUP_BASE && address < JM_OTA_LOG1 + JM_OTA_PAGE &&
             size <= JM_OTA_LOG1 + JM_OTA_PAGE - address));
}

static bool flash_unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0u) {
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xCDEF89ABu;
    }
    return (FLASH->CR & FLASH_CR_LOCK) == 0u;
}

__attribute__((section(".ramfunc"), noinline))
static bool erase_ram(uint32_t page_control)
{
    FLASH->SR = SR_ERRORS | FLASH_SR_EOP;
    FLASH->CR = page_control;
    FLASH->CR = page_control | FLASH_CR_STRT;
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
        /* Active on a watchdog-supervised reset path as well. */
        IWDG->KR = 0xAAAAu;
    }
    const bool ok = (FLASH->SR & SR_ERRORS) == 0u;
    FLASH->CR = 0u;
    return ok;
}

__attribute__((section(".ramfunc"), noinline))
static bool program_ram(uint32_t address, uint32_t low, uint32_t high)
{
    FLASH->SR = SR_ERRORS | FLASH_SR_EOP;
    FLASH->CR = FLASH_CR_PG;
    volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)address;
    dst[0] = low;
    __ISB();
    dst[1] = high;
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
        IWDG->KR = 0xAAAAu;
    }
    const bool ok = (FLASH->SR & SR_ERRORS) == 0u;
    FLASH->CR = 0u;
    return ok;
}

static bool erase_flash(void *ctx, uint32_t address)
{
    (void)ctx;
    const uint32_t page = ((address - FLASH_BASE) / JM_OTA_PAGE) % 128u;
    const uint32_t bank = address < JM_OTA_BACKUP_BASE ? 0u : FLASH_CR_BKER;
    if ((address % JM_OTA_PAGE) != 0u || !writable(address, JM_OTA_PAGE) || !flash_unlock()) {
        return false;
    }

    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool ok = erase_ram(FLASH_CR_PER | bank | (page << FLASH_CR_PNB_Pos));
    FLASH->CR = FLASH_CR_LOCK;
    __set_PRIMASK(mask);
    return ok;
}

static bool program_flash(void *ctx, uint32_t address, const void *data, size_t size)
{
    (void)ctx;
    const uint8_t *p = data;
    bool ok = true;
    if (((address | size) & 7u) != 0u || !writable(address, size) || !flash_unlock()) {
        return false;
    }

    for (size_t i = 0; i < size && ok; i += 8u) {
        const uint32_t low = jm_ota_rd32(p + i);
        const uint32_t high = jm_ota_rd32(p + i + 4);
        if (low != UINT32_MAX || high != UINT32_MAX) {
            const uint32_t mask = __get_PRIMASK();
            __disable_irq();
            ok = program_ram(address + (uint32_t)i, low, high);
            __set_PRIMASK(mask);
        }
    }
    FLASH->CR = FLASH_CR_LOCK;
    return ok;
}

static bool can_start(uint8_t node)
{
    GPIO_InitTypeDef pins = { .Pin = GPIO_PIN_11 | GPIO_PIN_12, .Mode = GPIO_MODE_AF_PP,
                             .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF9_FDCAN1 };
    FDCAN_FilterTypeDef filter = { .IdType = FDCAN_EXTENDED_ID, .FilterType = FDCAN_FILTER_MASK,
                                  .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, .FilterID2 = 0xffu };

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_FDCAN_CLK_ENABLE();
    HAL_GPIO_Init(GPIOA, &pins);

    fdcan.Instance = FDCAN1;
    fdcan.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    fdcan.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    fdcan.Init.Mode = FDCAN_MODE_NORMAL;
    fdcan.Init.AutoRetransmission = ENABLE;
    fdcan.Init.NominalPrescaler = 1;
    fdcan.Init.NominalSyncJumpWidth = 1;
    fdcan.Init.NominalTimeSeg1 = 13;
    fdcan.Init.NominalTimeSeg2 = 2; /* HSI 16 MHz / 16 tq = 1 Mbit/s. */
    fdcan.Init.ExtFiltersNbr = 2;
    fdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;

    if (HAL_FDCAN_Init(&fdcan) != HAL_OK) {
        return false;
    }
    filter.FilterID1 = node;
    if (HAL_FDCAN_ConfigFilter(&fdcan, &filter) != HAL_OK) {
        return false;
    }
    filter.FilterIndex = 1;
    filter.FilterID1 = 0u;
    return HAL_FDCAN_ConfigFilter(&fdcan, &filter) == HAL_OK &&
           HAL_FDCAN_ConfigGlobalFilter(&fdcan, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
           HAL_FDCAN_Start(&fdcan) == HAL_OK;
}

static bool can_send(void *context, uint32_t id, const uint8_t *data, uint8_t size)
{
    (void)context;
    const uint32_t start = HAL_GetTick();
    FDCAN_TxHeaderTypeDef header = {
        .Identifier = id, .IdType = FDCAN_EXTENDED_ID, .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = size, .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF, .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS
    };

    while (HAL_FDCAN_GetTxFifoFreeLevel(&fdcan) == 0u) {
        if (HAL_GetTick() - start >= 25u) {
            (void)HAL_FDCAN_AbortTxRequest(&fdcan, FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2);
            return false;
        }
    }
    return HAL_FDCAN_AddMessageToTxFifoQ(&fdcan, &header, (uint8_t *)data) == HAL_OK;
}

static void can_poll(void)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64];

    /* Bound the receive batch so local installation progresses on a busy bus. */
    for (unsigned i = 0u; i < 3u && HAL_FDCAN_GetRxFifoFillLevel(&fdcan, FDCAN_RX_FIFO0) != 0u; ++i) {
        if (HAL_FDCAN_GetRxMessage(&fdcan, FDCAN_RX_FIFO0, &header, data) == HAL_OK &&
            header.IdType == FDCAN_EXTENDED_ID && header.RxFrameType == FDCAN_DATA_FRAME &&
            header.FDFormat == FDCAN_CLASSIC_CAN && header.DataLength <= 8u) {
            ota_can_ingest(&link, header.Identifier, data, (uint8_t)header.DataLength, HAL_GetTick());
        }
    }
    if ((FDCAN1->PSR & FDCAN_PSR_BO) != 0u) {
        CLEAR_BIT(FDCAN1->CCCR, FDCAN_CCCR_INIT);
    }
    ota_can_poll(&link, HAL_GetTick());
}

static void start_watchdog(void)
{
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = 6u; /* /256 */
    IWDG->RLR = 1999u;
    while (IWDG->SR != 0u) {
    }
    IWDG->KR = 0xAAAAu;
}

__attribute__((naked, noreturn))
static void run_image(uint32_t stack __attribute__((unused)), uint32_t entry __attribute__((unused)))
{
    __asm volatile ("msr msp, r0\n"
                    "cpsie i\n"
                    "bx r1\n");
}

static void launch(bool trial)
{
    jm_ota_mailbox_t mail;
    ota_core_mailbox(&core, &mail);
    gate_off();

    const uint32_t start = HAL_GetTick();
    while (fdcan.Instance != NULL && (FDCAN1->TXBRP & 7u) != 0u && HAL_GetTick() - start < 50u) {
    }
    __disable_irq();
    __HAL_RCC_FDCAN_FORCE_RESET();
    __HAL_RCC_FDCAN_RELEASE_RESET();
    SysTick->CTRL = 0u;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    for (unsigned i = 0; i < 4; ++i) {
        NVIC->ICER[i] = UINT32_MAX;
        NVIC->ICPR[i] = UINT32_MAX;
    }
    memcpy((void *)JM_OTA_MAILBOX_BASE, &mail, sizeof(mail));
    SCB->VTOR = JM_OTA_APP_BASE;
    __DSB();
    __ISB();
    if (trial) {
        start_watchdog();
    }
    const uint32_t *vectors = (const uint32_t *)JM_OTA_APP_BASE;
    run_image(vectors[0], vectors[1]);
}

static void boot_main(void)
{
    jm_ota_mailbox_t mail;
    const ota_flash_t flash = { NULL, read_flash, erase_flash, program_flash };
    const uint32_t reset_cause = RCC->CSR;
    const uint32_t hardware = (HW_VERSION_MAJOR << 24) | (HW_VERSION_MINOR << 16) |
                              (HW_VERSION_PATCH << 8) | HW_VERSION_BUILD;

    gate_off();
    HAL_Init();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    CLEAR_BIT(FLASH->ACR, FLASH_ACR_DCEN | FLASH_ACR_ICEN | FLASH_ACR_PRFTEN);
    SET_BIT(FLASH->ACR, FLASH_ACR_DCRST | FLASH_ACR_ICRST);
    CLEAR_BIT(FLASH->ACR, FLASH_ACR_DCRST | FLASH_ACR_ICRST);
    flash_layout_ok = *(const volatile uint16_t *)FLASHSIZE_BASE == 512u &&
                      (FLASH->OPTR & (FLASH_OPTR_DBANK | FLASH_OPTR_BFB2 | FLASH_OPTR_IWDG_SW)) ==
                          (FLASH_OPTR_DBANK | FLASH_OPTR_IWDG_SW) &&
                      (SYSCFG->MEMRMP & SYSCFG_MEMRMP_FB_MODE) == 0u;
    memcpy(&mail, (const void *)JM_OTA_MAILBOX_BASE, sizeof(mail));
    memset((void *)JM_OTA_MAILBOX_BASE, 0, sizeof(mail));
    SET_BIT(RCC->CSR, RCC_CSR_RMVF);
    const bool from_app = (reset_cause & RCC_CSR_SFTRSTF) != 0u &&
                          (reset_cause & RCC_CSR_IWDGRSTF) == 0u && jm_ota_mail_valid(&mail);

    ota_core_open(&core, &flash, JM_OTA_BOARD_NUMBER, hardware);
    if (!flash_layout_ok) {
        core.failed = true;
    }
    if (!core.failed && ota_core_resume(&core, from_app ? &mail : NULL) == OTA_BOOT_CONFIRMED) {
        launch(false);
    }
    if (from_app && mail.command == JM_OTA_MAIL_ENTER) {
        link.maintenance = ota_core_set_node(&core, mail.node);
    }
    const uint8_t state = core.journal.snapshot.progress.state;
    if (state == JM_OTA_RECEIVING || state == JM_OTA_VERIFIED) {
        link.maintenance = true;
    }

    link.node = core.journal.snapshot.progress.node;
    link.core = &core;
    link.send = can_send;
    memcpy(link.uid, (const void *)UID_BASE, JM_OTA_UID);
    const bool can_ready = can_start(link.node);
    const uint32_t listen_start = HAL_GetTick();

    for (;;) {
        if (can_ready) {
            can_poll();
        }
        enum ota_boot_action action = ota_core_step(&core);
        if (action != OTA_WAIT) {
            launch(action == OTA_BOOT_TRIAL);
        }
        if (link.exit_requested || (!link.maintenance && state == JM_OTA_CONFIRMED &&
                                    HAL_GetTick() - listen_start >= 300u)) {
            if (ota_core_can_boot(&core)) {
                launch(false);
            }
            link.maintenance = true;
        }
    }
}

void Reset_Handler(void)
{
    SystemInit();
    const uint32_t *load = &_sidata;
    for (volatile uint32_t *p = &_sdata; p < &_edata; ++p) {
        *p = *load++;
    }
    for (volatile uint32_t *p = &_sbss; p < &_ebss; ++p) {
        *p = 0;
    }
    boot_main();
    Error_Handler();
}
