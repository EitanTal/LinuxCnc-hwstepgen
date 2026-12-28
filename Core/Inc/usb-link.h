#pragma once

#include <stdint.h>

#define USB_LINK_FRAME_SIZE 32

/*
 * USB link to the PC. For now this is only the round-trip test: every frame the
 * PC sends is answered with one frame. No step/dir pins or outputs are touched.
 */

/* What the card answers (little-endian, 32 bytes). See pythons/usb_roundtrip.py */
typedef struct
{
    uint32_t sequence;      /* first 4 bytes of the PC's frame, unchanged */
    uint32_t checksum;      /* sum of the other 28 bytes, as received */
    uint32_t rx_cycles;     /* CPU cycle counter when the frame arrived */
    uint32_t rx_count;      /* frames received since the PC connected */
    uint32_t rx_dropped;    /* frames lost because the queue was full */
    uint32_t cpu_hz;        /* CPU clock */
    uint32_t reply_cycles;  /* cycles from arrival until this reply was built */
    uint8_t  usbclk_locked; /* 1: the 48MHz USB clock is tracking the PC */
    uint8_t  usbclk_trim;   /* current HSI48 trim value */
    uint16_t reserved;
} S_LINK_TEST_REPLY;

void usb_link_init(void);                       /* call before MX_USB_DEVICE_Init() */
void usb_link_poll(void);                       /* call from the main loop, forever */

void usb_link_reset(void);                      /* USB interrupt: PC (re)connected */
void usb_link_frame_received(const uint8_t *p); /* USB interrupt: a frame arrived */
