/**
 * @file    log.h
 * @brief   Console over USB CDC (virtual COM port): printf-style TX + line RX.
 *
 * TX is non-blocking. If the USB is busy or not connected, the message is
 * dropped and counted, so the control loop is never stalled by logging.
 * Do NOT call Log_Printf() from an interrupt.
 *
 * %f is not supported (newlib-nano). Print scaled integers instead.
 */
#ifndef LOG_H
#define LOG_H

#include <stdbool.h>
#include <stdint.h>

void Log_Init(void);
void Log_Printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/** Call from CDC_Receive_FS() in USB_DEVICE/App/usbd_cdc_if.c (ISR context). */
void Log_OnUsbRx(const uint8_t *data, uint32_t len);

/** @return true when a full line ('\n' or '\r' terminated) was copied to @p out. */
bool Log_ReadLine(char *out, uint32_t size);

uint32_t Log_GetDroppedCount(void);

#endif /* LOG_H */
