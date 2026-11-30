/**
 * @file    log.c
 * @brief   USB CDC console.
 *
 * TX uses two buffers: CDC_Transmit_FS() keeps a pointer to the buffer until
 * the transfer completes, so we must never overwrite a buffer in flight. We
 * only switch to the other buffer after a transmission was accepted.
 */
#include "log.h"
#include "ring_buffer.h"
#include "usbd_cdc_if.h"
#include <stdarg.h>
#include <stdio.h>

#define LOG_TX_SIZE 128U
#define LOG_RX_SIZE 128U /* power of two */

extern USBD_HandleTypeDef hUsbDeviceFS;

static char s_tx[2][LOG_TX_SIZE];
static uint8_t s_tx_idx;
static uint32_t s_dropped;

static uint8_t s_rx_storage[LOG_RX_SIZE];
static RingBuf_t s_rx;
static char s_line[LOG_RX_SIZE];
static uint32_t s_line_len;

void Log_Init(void) {
    (void)RingBuf_Init(&s_rx, s_rx_storage, (uint16_t)LOG_RX_SIZE);
    s_tx_idx = 0U;
    s_dropped = 0U;
    s_line_len = 0U;
}

void Log_Printf(const char *fmt, ...) {
    /* pClassData is NULL until the host has configured the device:
     * CDC_Transmit_FS() would dereference it, so check the state first. */
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        s_dropped++;
        return;
    }

    char *buf = s_tx[s_tx_idx];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, LOG_TX_SIZE, fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return;
    }
    if (n >= (int)LOG_TX_SIZE) {
        n = (int)LOG_TX_SIZE - 1; /* truncated */
    }
    if (CDC_Transmit_FS((uint8_t *)buf, (uint16_t)n) == USBD_OK) {
        s_tx_idx ^= 1U;
    } else {
        s_dropped++;
    }
}

void Log_OnUsbRx(const uint8_t *data, uint32_t len) {
    for (uint32_t i = 0U; i < len; i++) {
        if (!RingBuf_Put(&s_rx, data[i])) {
            break; /* full: drop the rest */
        }
    }
}

bool Log_ReadLine(char *out, uint32_t size) {
    uint8_t ch;

    if ((out == 0) || (size == 0U)) {
        return false;
    }
    while (RingBuf_Get(&s_rx, &ch)) {
        if ((ch == (uint8_t)'\n') || (ch == (uint8_t)'\r')) {
            if (s_line_len == 0U) {
                continue; /* skip empty lines / "\r\n" */
            }
            uint32_t n = (s_line_len < (size - 1U)) ? s_line_len : (size - 1U);
            for (uint32_t i = 0U; i < n; i++) {
                out[i] = s_line[i];
            }
            out[n] = '\0';
            s_line_len = 0U;
            return true;
        }
        if (s_line_len < (LOG_RX_SIZE - 1U)) {
            s_line[s_line_len++] = (char)ch;
        }
    }
    return false;
}

uint32_t Log_GetDroppedCount(void) {
    return s_dropped;
}
