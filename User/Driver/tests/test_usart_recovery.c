#include "hal_stub.h"
#include "dev_commun_uart.h"
#include "crc16.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
static USART_TypeDef registers;
static uint8_t *rx_buffer;
static uint16_t rx_size;
static unsigned fail_receive, fail_abort, tx_count, dispatched, tx_stops;
const dev_commun_uart_config_t commun_uart_list[JM_UART_COMM_ID_MAX] = {{"test", DRV_UART1, 1}};

HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *h, uint8_t *data, uint16_t size)
{
    if (fail_receive) { --fail_receive; return HAL_BUSY; }
    rx_buffer = data; rx_size = size;
    h->hdmarx->NDTR = size; h->hdmarx->State = HAL_DMA_STATE_BUSY;
    h->RxState = HAL_UART_STATE_BUSY_RX; h->Instance->CR3 |= USART_CR3_DMAR;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h)
{
    if (fail_abort) { --fail_abort; return HAL_ERROR; }
    h->Instance->CR3 &= ~USART_CR3_DMAR;
    h->RxState = HAL_UART_STATE_READY; h->hdmarx->State = HAL_DMA_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_DMAStop(UART_HandleTypeDef *h)
{
    ++tx_stops; h->gState = HAL_UART_STATE_READY;
    return HAL_UART_AbortReceive(h);
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *data, uint16_t size, uint32_t timeout)
{
    (void)h; (void)timeout;
    assert(size >= 8 && data[0] == STX_H && data[1] == STX_L);
    ++tx_count;
    return HAL_OK;
}

/* The production UART binding/CRC/parser execute normally; dispatch just echoes. */
void jm_proto_init(jm_proto_t *p, const jm_proto_ops_t *ops, uint8_t id)
{ (void)ops; (void)id; memset(p, 0, sizeof(*p)); }
jm_err_e jm_proto_dispatch(jm_proto_t *p, uint8_t cmd, const uint8_t *payload, uint16_t len)
{
    (void)payload; assert(len == 0); assert(cmd == JM_CMD_READ_STATE);
    ++dispatched; p->reply[0] = cmd; p->reply[1] = 0; p->reply_len = 2;
    return JM_ERR_OK;
}

static void inject(const uint8_t *data, uint16_t len)
{
    assert(huart1.Instance->CR3 & USART_CR3_DMAR);
    uint16_t pos = (uint16_t)(rx_size - hdma_usart1_rx.NDTR);
    for (uint16_t i = 0; i < len; ++i) rx_buffer[(pos + i) % rx_size] = data[i];
    hdma_usart1_rx.NDTR = rx_size - (pos + len) % rx_size;
    dev_commun_uart.poll(&dev_commun_uart);
}

static void query(void)
{
    uint8_t frame[] = {STX_H, STX_L, 0, 1, 0, JM_CMD_READ_STATE, 0, 0};
    uint16_t crc = crc16_calc(frame + 5, 1);
    frame[4] = (uint8_t)(STX_H + STX_L + 1);
    frame[6] = (uint8_t)crc; frame[7] = (uint8_t)(crc >> 8);
    unsigned before = dispatched;
    inject(frame, sizeof(frame));
    assert(dispatched == before + 1);
}

static void stop_rx(void)
{
    huart1.Instance->CR3 &= ~USART_CR3_DMAR;
    huart1.RxState = HAL_UART_STATE_READY;
    hdma_usart1_rx.State = HAL_DMA_STATE_READY;
}

int main(void)
{
    huart1.Instance = &registers; huart1.hdmarx = &hdma_usart1_rx;
    dev_commun_uart_init(&dev_commun_uart, JM_UART_COMM_ID_1);
    assert(dev_commun_uart.start(&dev_commun_uart) == DEV_EOK);
    query();
    /* Simulate a truncated long frame before RX dies. */
    uint8_t partial[] = {STX_H, STX_L, 3, 232, 0};
    partial[4] = (uint8_t)(STX_H + STX_L + 3 + 232);
    inject(partial, sizeof(partial));
    assert(dev_commun_uart.jm.packer.state != 0);
    stop_rx(); huart1.ErrorCode = HAL_UART_ERROR_ORE; registers.flags = 31;
    huart1.gState = HAL_UART_STATE_BUSY_TX; fail_receive = 1;
    HAL_UART_ErrorCallback(&huart1);
    unsigned before_tx = tx_count;
    uint8_t telemetry[] = {0, 0};
    dev_commun_uart.report(&dev_commun_uart, JM_CMD_TELEMETRY, telemetry, sizeof(telemetry));
    assert(tx_count == before_tx + 1); /* The reported symptom: TX still works. */
    dev_commun_uart.poll(&dev_commun_uart);
    dev_commun_uart.poll(&dev_commun_uart);
    assert(huart1.Instance->CR3 & USART_CR3_DMAR);
    assert(usart_idle_get_status(DRV_UART1)->recovery_count == 1);
    assert(usart_idle_get_status(DRV_UART1)->recovery_fail_count == 1);
    assert(huart1.gState == HAL_UART_STATE_BUSY_TX && tx_stops == 0);
    assert(registers.flags == 0 && dev_commun_uart.jm.packer.state == 0);
    query();
    puts("PASS RX abort + failed first rearm: telemetry continues; polling retries; first new command replies without reset");
    puts("PASS reset DMA pointers and truncated frame; RX recovery leaves TX untouched");

    /* A missed callback/disabled DMA is also recovered; failed abort is retried. */
    stop_rx(); fail_abort = 1;
    dev_commun_uart.poll(&dev_commun_uart);
    assert((huart1.Instance->CR3 & USART_CR3_DMAR) == 0);
    dev_commun_uart.poll(&dev_commun_uart); query();
    assert(usart_idle_get_status(DRV_UART1)->recovery_count == 2);
    puts("PASS silent RX stop and transient abort failure recover on a later poll");
    for (unsigned i = 0; i < 4; ++i) {
        stop_rx(); huart1.ErrorCode = HAL_UART_ERROR_ORE;
        HAL_UART_ErrorCallback(&huart1);
        dev_commun_uart.poll(&dev_commun_uart); query();
    }
    assert(usart_idle_get_status(DRV_UART1)->error_count == 5);
    assert(tx_stops == 0);
    puts("PASS repeated recovery and circular DMA reads preserve valid command framing");
    return 0;
}
