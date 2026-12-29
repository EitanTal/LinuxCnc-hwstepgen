#pragma once

#include <stdint.h>

/*
 * USB link to the PC: hands incoming frames to motion.c and sends a status frame every 1ms.
 * The frames are described in protocol/motion-card-protocol.h.
 */

void usb_link_init(void);                       /* call before MX_USB_DEVICE_Init() */
void usb_link_poll(void);                       /* call from the main loop, forever */

void usb_link_frame_received(const uint8_t *p); /* USB interrupt: a frame arrived */
