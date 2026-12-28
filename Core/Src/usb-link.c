#include "usb-link.h"
#include "main.h"
#include "usb_device.h"
#include "usbd_customhid.h"
#include <string.h>

_Static_assert(sizeof(S_LINK_TEST_REPLY) == USB_LINK_FRAME_SIZE, "reply must fill one frame");

extern USBD_HandleTypeDef hUsbDeviceFS;

#define QUEUE_LEN 8 /* power of 2 */

typedef struct
{
    uint8_t  data[USB_LINK_FRAME_SIZE];
    uint32_t rx_cycles;
} S_QUEUED_FRAME;

/* Written by the USB interrupt, read by the main loop. The indexes run freely. */
static S_QUEUED_FRAME queue[QUEUE_LEN];
static volatile uint32_t queue_head = 0;
static volatile uint32_t queue_tail = 0;
static volatile uint32_t rx_count = 0;
static volatile uint32_t rx_dropped = 0;

/* USB keeps reading the buffer after SendReport returns, so we alternate between two */
static uint32_t tx_buf[2][USB_LINK_FRAME_SIZE / 4];
static int tx_next = 0;

static uint32_t usbclk_last_ok = 0;
static uint8_t  usbclk_ok_seen = 0;

void usb_link_init(void)
{
    /* USB runs from HSI48, which is not accurate enough by itself. The CRS trims
       it against the 1ms start-of-frame marks that the PC sends. */
    RCC_CRSInitTypeDef crs = {0};
    __HAL_RCC_CRS_CLK_ENABLE();
    crs.Prescaler             = RCC_CRS_SYNC_DIV1;
    crs.Source                = RCC_CRS_SYNC_SOURCE_USB;
    crs.Polarity              = RCC_CRS_SYNC_POLARITY_RISING;
    crs.ReloadValue           = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000, 1000);
    crs.ErrorLimitValue       = RCC_CRS_ERRORLIMIT_DEFAULT;
    crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
    HAL_RCCEx_CRSConfig(&crs);

    /* Free-running CPU cycle counter, for timestamps */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void usb_link_reset(void)
{
    queue_head = 0;
    queue_tail = 0;
    rx_count = 0;
    rx_dropped = 0;
}

void usb_link_frame_received(const uint8_t *p)
{
    uint32_t now = DWT->CYCCNT;
    uint32_t head = queue_head;

    rx_count++;
    if (head - queue_tail >= QUEUE_LEN)
    {
        rx_dropped++;
        return;
    }
    S_QUEUED_FRAME *f = &queue[head % QUEUE_LEN];
    memcpy(f->data, p, sizeof(f->data));
    f->rx_cycles = now;
    __DMB(); /* the frame must be complete before the main loop can see it */
    queue_head = head + 1;
}

static int usbclk_locked(void)
{
    uint32_t isr = CRS->ISR;
    if (isr & CRS_ISR_SYNCOKF)
    {
        CRS->ICR = CRS_ICR_SYNCOKC;
        usbclk_last_ok = HAL_GetTick();
        usbclk_ok_seen = 1;
    }
    if (isr & CRS_ISR_ERRF) CRS->ICR = CRS_ICR_ERRC;
    return usbclk_ok_seen && (HAL_GetTick() - usbclk_last_ok < 10);
}

static void reply_to_oldest_frame(int locked)
{
    const S_QUEUED_FRAME *f = &queue[queue_tail % QUEUE_LEN];
    S_LINK_TEST_REPLY r = {0};

    memcpy(&r.sequence, f->data, sizeof(r.sequence));
    for (int i = sizeof(r.sequence); i < USB_LINK_FRAME_SIZE; i++) r.checksum += f->data[i];
    r.rx_cycles     = f->rx_cycles;
    r.rx_count      = rx_count;
    r.rx_dropped    = rx_dropped;
    r.cpu_hz        = SystemCoreClock;
    r.usbclk_locked = locked;
    r.usbclk_trim   = (CRS->CR & CRS_CR_TRIM) >> CRS_CR_TRIM_Pos;
    r.reply_cycles  = DWT->CYCCNT - f->rx_cycles;
    memcpy(tx_buf[tx_next], &r, sizeof(r));

    /* If the PC hasn't collected the previous reply yet we get BUSY, and try again later */
    if (USBD_CUSTOM_HID_SendReport(&hUsbDeviceFS, (uint8_t*)tx_buf[tx_next], USB_LINK_FRAME_SIZE) == USBD_OK)
    {
        tx_next = !tx_next;
        queue_tail = queue_tail + 1;
    }
}

void usb_link_poll(void)
{
    static uint32_t led_last = 0;
    static uint32_t led_rx_count = 0;
    static uint32_t led_period = 500;

    int locked = usbclk_locked();

    /* The USB driver isn't safe to call while its own interrupt can run */
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && queue_head != queue_tail)
    {
        reply_to_oldest_frame(locked);
    }
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);

    /* LED: slow blink = alive, fast blink = frames are arriving */
    uint32_t now = HAL_GetTick();
    if (now - led_last >= led_period)
    {
        led_last = now;
        led_period = (rx_count != led_rx_count) ? 100 : 500;
        led_rx_count = rx_count;
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
}
