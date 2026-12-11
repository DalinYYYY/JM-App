"""UART recovery regression: production driver, device glue and frame parser.

Only HAL/register behavior and application dispatch are faked. No hardware I/O.
"""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[3]
compiler = shutil.which('clang')
if not compiler:
    raise SystemExit('clang is required')

hal = r'''
#pragma once
#include <stdint.h>
#include <stddef.h>
#define __weak __attribute__((weak))
#define USE_USART_DRIVER
#define USE_DEV_COMMUN_UART
#define DRV_EOK 0
#define DRV_ERROR 1
#define DEV_EOK 0
#define DEV_ERROR 1
#define DEV_JM_UART_RX_BUF_SIZE 256
#define RESET 0
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { HAL_DMA_STATE_READY, HAL_DMA_STATE_BUSY } HAL_DMA_StateTypeDef;
typedef struct { uint32_t CR3, flags; } USART_TypeDef;
typedef struct { uint32_t NDTR; HAL_DMA_StateTypeDef State; } DMA_HandleTypeDef;
typedef struct {
    USART_TypeDef *Instance;
    DMA_HandleTypeDef *hdmarx;
    uint32_t RxState, gState, ErrorCode;
} UART_HandleTypeDef;
#define HAL_UART_STATE_READY 0u
#define HAL_UART_STATE_BUSY_RX 1u
#define HAL_UART_STATE_BUSY_TX 2u
#define USART_CR3_DMAR 1u
#define UART_FLAG_IDLE 16u
#define UART_IT_IDLE 1u
#define HAL_UART_ERROR_NONE 0u
#define HAL_UART_ERROR_ORE 8u
#define __HAL_DMA_GET_COUNTER(d) ((d)->NDTR)
#define __HAL_UART_GET_FLAG(h,f) ((h)->Instance->flags & (f))
#define __HAL_UART_CLEAR_PEFLAG(h) ((h)->Instance->flags &= ~1u)
#define __HAL_UART_CLEAR_FEFLAG(h) ((h)->Instance->flags &= ~2u)
#define __HAL_UART_CLEAR_NEFLAG(h) ((h)->Instance->flags &= ~4u)
#define __HAL_UART_CLEAR_OREFLAG(h) ((h)->Instance->flags &= ~8u)
#define __HAL_UART_CLEAR_IDLEFLAG(h) ((h)->Instance->flags &= ~16u)
#define __HAL_UART_ENABLE_IT(h,f) ((void)(h))
static inline HAL_DMA_StateTypeDef HAL_DMA_GetState(DMA_HandleTypeDef *d) { return d->State; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_DMAStop(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
#define HAL_UART_Transmit_IT(h,d,n) HAL_UART_Transmit(h,d,n,0)
#define HAL_UART_Transmit_DMA(h,d,n) HAL_UART_Transmit(h,d,n,0)
#define HAL_UART_Receive(h,d,n,t) HAL_UART_Receive_DMA(h,d,n)
#define HAL_UART_Receive_IT(h,d,n) HAL_UART_Receive_DMA(h,d,n)
#define HAL_UARTEx_ReceiveToIdle_IT(h,d,n) HAL_UART_Receive_DMA(h,d,n)
'''

with tempfile.TemporaryDirectory(prefix='jm_uart_recovery_') as tmp:
    folder = Path(tmp)
    # Copies preserve the source/header pair while allowing fake board includes.
    for name in ('drv_usart.c', 'drv_usart.h'):
        source = root / 'User/Driver' / name
        if name == 'drv_usart.c' and len(sys.argv) > 1:
            source = Path(sys.argv[1]).resolve()
        shutil.copy2(source, folder / name)
    for name in ('dev_commun_uart.c', 'dev_commun_uart.h'):
        shutil.copy2(root / 'User/Devices' / name, folder / name)
    (folder / 'hal_stub.h').write_text(hal)
    for name in ('drv_config.h', 'dev_config.h', 'dma.h', 'usart.h', 'main.h'):
        (folder / name).write_text('#include "hal_stub.h"\n')
    (folder / 'assert_report.h').write_text('#include <assert.h>\n#define assert_report(x) assert(x)\n')
    output = folder / 'uart_recovery.exe'
    args = [compiler, '-std=c11', '-O1', '-Wall', '-Wextra', '-Werror',
            '-Wno-unused-parameter', '-Wno-unused-function',
            '-Dfputc=jm_test_fputc', '-I', str(folder)]
    for path in ('User/Protocol/joint_proto', 'User/Protocol/packer_parser', 'User/Common'):
        args += ['-I', str(root / path)]
    args += [str(folder / 'drv_usart.c'), str(folder / 'dev_commun_uart.c'),
             str(root / 'User/Protocol/joint_proto/jm_proto_uart.c'),
             str(root / 'User/Protocol/packer_parser/packer_parser.c'),
             str(root / 'User/Common/crc16.c'),
             str(root / 'User/Driver/tests/test_usart_recovery.c'), '-o', str(output)]
    subprocess.run(args, check=True)
    subprocess.run([str(output)], check=True)
