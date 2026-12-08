#include "debug_cdc.h"

#ifdef DEBUG_CDC

#include <stdarg.h>
#include <stdio.h>

#include "main.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceFS;

#define DEBUG_TX_WAIT_MS 20

/* USB sends from this buffer after CDC_Transmit_FS returns: must be static */
static char buf[256];

void debug_printf(const char *fmt, ...)
{
    /* Before the host opens the port pClassData is NULL: CDC_Transmit_FS would crash */
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        return;
    }
    USBD_CDC_HandleTypeDef *hcdc = hUsbDeviceFS.pClassData;
    if (hcdc == NULL) {
        return;
    }

    /* Wait for the previous line to leave buf before overwriting it */
    const uint32_t t0 = HAL_GetTick();
    while (hcdc->TxState != 0) {
        if (HAL_GetTick() - t0 > DEBUG_TX_WAIT_MS) {
            return;
        }
    }

    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if ((size_t)n >= sizeof buf) {
        n = sizeof buf - 1;   /* truncated */
    }

    (void)CDC_Transmit_FS((uint8_t *)buf, (uint16_t)n);
}

#endif /* DEBUG_CDC */
