#include "usb-link.h"
#include "main.h"
#include "motion.h"
#include "usb_device.h"
#include "usbd_customhid.h"

extern USBD_HandleTypeDef hUsbDeviceFS;

static volatile uint32_t rx_count = 0;

/* USB keeps reading the buffer after SendReport returns, so we alternate between two */
static mc_card_frame_t tx_buf[2] __ALIGNED(4);
static int tx_next = 0;

/* The TRIM field is 7 bits wide with 64 in the middle (ST AN5676). ST's header still says 6 bits and 32. */
#define HSI48_TRIM_MIDDLE 64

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
    crs.HSI48CalibrationValue = HSI48_TRIM_MIDDLE;
    HAL_RCCEx_CRSConfig(&crs);

    /* Free-running CPU cycle counter, to check that the step timer keeps up */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void usb_link_frame_received(const uint8_t *p)
{
    rx_count++;
    motion_frame_received(p);
}

static void send_status(void)
{
    static uint32_t sent = 0;
    uint32_t number = motion_get_status(&tx_buf[tx_next]);

    if (number == sent) return; /* nothing new yet */

    /* The USB driver isn't safe to call while its own interrupt can run. If the PC hasn't
       collected the previous frame yet we get BUSY, and try again with the newest status. */
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
        USBD_CUSTOM_HID_SendReport(&hUsbDeviceFS, tx_buf[tx_next].raw, MC_FRAME_SIZE) == USBD_OK)
    {
        tx_next = !tx_next;
        sent = number;
    }
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
}

void usb_link_poll(void)
{
    static uint32_t led_last = 0;
    static uint32_t led_rx_count = 0;
    static uint32_t led_period = 500;

    send_status();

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
