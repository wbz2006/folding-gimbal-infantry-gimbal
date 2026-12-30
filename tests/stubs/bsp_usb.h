#pragma once
#include <stdint.h>
#include <stddef.h>

#ifndef USBD_OK
#define USBD_OK 0U
#endif
#ifndef USBD_BUSY
#define USBD_BUSY 1U
#endif
#ifndef USBD_FAIL
#define USBD_FAIL 2U
#endif

typedef void (*USBCallback)(uint16_t len);
typedef void (*USBResetCallback)(void);

typedef struct
{
    USBCallback tx_cbk;
    USBCallback rx_cbk;
    USBResetCallback reset_cbk;
} USB_Init_Config_s;

uint8_t *USBInit(USB_Init_Config_s usb_conf);
uint8_t USBTransmit(uint8_t *buffer, uint16_t len);
