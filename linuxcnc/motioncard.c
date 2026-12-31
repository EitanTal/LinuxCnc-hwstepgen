/*
 * motioncard.c : LinuxCNC (HAL) driver for the USB motion card
 *
 * The rules are in ../protocol/usb-protocol.md, the frames in ../protocol/motion-card-protocol.h.
 *
 * Three threads:
 *   LinuxCNC's servo thread   motioncard.read and motioncard.write, every 1 ms. Never touches USB.
 *   sender                    sends the newest frame that motioncard.write made
 *   reader                    finds and opens the card, and receives its status frames
 *
 * They talk to the card's USB endpoints directly (usbfs) and not through /dev/hidraw. There, every write
 * needs a lock that is shared with all keyboards and mice, and after a USB error usbhid waits 20 ms.
 *
 *   loadrt motioncard
 *   addf motioncard.read   servo-thread      (first)
 *   addf motion-command-handler servo-thread
 *   addf motion-controller servo-thread
 *   addf motioncard.write  servo-thread      (last)
 *
 *   net ... motion.motion-enabled => motioncard.enable
 *   net ... motioncard.ready      => motion.enable
 *   motioncard.ok belongs in the e-stop chain (iocontrol.0.emc-enable-in)
 */

#include "rtapi.h"
#include "rtapi_app.h"
#include "hal.h"
#include "../protocol/motion-card-protocol.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <linux/usb/ch9.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <semaphore.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#define NAME            "motioncard"
#define USB_VENDOR      0x0483
#define USB_PRODUCT     0x575a
#define SERVO_NS        1000000
#define STATUS_LOST_MS  50      /* this long without a status frame means the card is lost */
#define START_MS        100     /* the card must react to enable within this time */
#define FAULT_HOLD_MS   500     /* keep 'ok' off long enough for iocontrol to see it */
#define IO_PINS         4

MODULE_AUTHOR("Eitan Tal");
MODULE_DESCRIPTION("USB motion card");
MODULE_LICENSE("GPL");

static char *device = "";
RTAPI_MP_STRING(device, "sim:/path for the simulated card, or a /dev/hidraw device. Empty: find the card and use it directly");
static int priority = 80;
RTAPI_MP_INT(priority, "real-time priority of the USB threads");

/* ------------------------------------------------------------------------------------------
 * HAL
 * ------------------------------------------------------------------------------------------ */

typedef struct {
    struct {
        hal_float_t *cmd, *fb;
        hal_float_t scale;              /* steps per mm or degree. Negative reverses the axis */
        hal_float_t stop_accel;         /* mm/s^2 or deg/s^2 */
    } axis[MC_AXES];

    hal_bit_t   *enable, *ready, *ok, *connected, *position_lost;
    hal_bit_t   *out[IO_PINS], *in[IO_PINS], *in_not[IO_PINS];
    hal_float_t *pwm;
    hal_float_t pwm_scale;

    hal_s32_t   *state, *fault, *buffer_level, *buffer_count, *underruns, *skipped, *status_gap, *usb_errors, *usb_last_error, *usb_row_max, *usb_errors_out;
    hal_s32_t   status_gap_max;
    hal_s32_t   delay_max[3];           /* us, see note_delay() */

    hal_u32_t   buffer_ms, grace_ms, step_high_us, step_low_us, dir_setup_us, dir_hold_us;
    hal_u32_t   max_rate, pwm_hz, disconnect_pulse_outputs, disconnect_pulse_ms;
} hal_t;

static hal_t *hal;
static int comp_id = -1;

/* ------------------------------------------------------------------------------------------
 * Handing frames between the servo thread and the USB threads, without locks.
 * One side writes, the other always takes the newest one.
 * ------------------------------------------------------------------------------------------ */

#define SLOTS 8

typedef struct {
    uint8_t  raw[MC_FRAME_SIZE];
    uint32_t session;           /* status only: goes up every time the card is opened */
} item_t;

typedef struct {
    item_t   slot[SLOTS];
    uint32_t number;            /* of the newest item. 0 = nothing yet */
} mailbox_t;

static mailbox_t to_card, from_card;

static void mailbox_put(mailbox_t *m, const item_t *item)
{
    uint32_t n = __atomic_load_n(&m->number, __ATOMIC_RELAXED) + 1;
    if (n == 0) n = SLOTS;                          /* 0 is taken. SLOTS is the same slot */
    m->slot[n % SLOTS] = *item;
    __atomic_store_n(&m->number, n, __ATOMIC_RELEASE);
}

static uint32_t mailbox_get(mailbox_t *m, item_t *item)
{
    for (int tries = 0; tries < 4; tries++)
    {
        uint32_t n = __atomic_load_n(&m->number, __ATOMIC_ACQUIRE);
        if (n == 0) return 0;
        *item = m->slot[n % SLOTS];
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        /* good unless the writer went nearly all the way around while we copied */
        if (__atomic_load_n(&m->number, __ATOMIC_RELAXED) - n < SLOTS - 1) return n;
    }
    return 0;
}

/* ------------------------------------------------------------------------------------------
 * USB threads
 * ------------------------------------------------------------------------------------------ */

static pthread_t reader_thread, sender_thread;
static int reader_started, sender_started;
static int quit_sender, quit_reader;
static sem_t new_frame;
static pthread_mutex_t fd_lock = PTHREAD_MUTEX_INITIALIZER; /* between the two USB threads only */
static int card_fd = -1;
static uint32_t configs_sent;       /* config frames that really went out */
static uint32_t frames_skipped;     /* frames that were replaced by a newer one before they went out */

/* Real time between two things that should happen every ms, and how long USB took. If the card ever stops
   because we went quiet, this tells who was late. Kept for the last 1 to 2 seconds, in us. */
enum { D_SERVO, D_SENDER, D_USB, DELAYS };       /* D_USB: how long nothing arrived at the card */
static int32_t delay_now[DELAYS], delay_before[DELAYS];
static int32_t errors_out, errors_in;           /* transfers that failed, ever */
static int32_t errors_out_before[2], errors_in_before[2];
static int     last_error;
static int32_t out_row, out_row_max;            /* frames to the card that failed in a row. Same thread as last_delivered, except refused ones */
static int64_t last_delivered;                  /* 0 = nothing yet since the card was opened. One thread at a time uses it: the reader for USB, the sender for the rest */

/* A frame for the card went out, or failed */
static void delivered(int64_t since, int status);

static int64_t now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000LL + t.tv_nsec / 1000;
}

static void note_delay(int who, int64_t us)
{
    if (us > 999999999) us = 999999999;
    if (us > __atomic_load_n(&delay_now[who], __ATOMIC_RELAXED)) __atomic_store_n(&delay_now[who], us, __ATOMIC_RELAXED);
    if (us > hal->delay_max[who]) hal->delay_max[who] = us;
}

static void sleep_ms(int ms)
{
    struct timespec t = {ms / 1000, (ms % 1000) * 1000000L};
    nanosleep(&t, NULL);
}

static void delivered(int64_t since, int status)
{
    int64_t t = now_us(), last = last_delivered;
    if (status)
    {
        last_error = status;
        __atomic_add_fetch(&errors_out, 1, __ATOMIC_RELAXED);
        if (++out_row > out_row_max) out_row_max = out_row;
        return;
    }
    /* counted from when there was something to send, so a late sender isn't blamed on USB */
    if (last && since > last) last = since;
    if (last) note_delay(D_USB, t - last);
    last_delivered = t;
    out_row = 0;
}

static int open_simulated(const char *path)
{
    struct sockaddr_un a = {.sun_family = AF_UNIX};
    int fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    snprintf(a.sun_path, sizeof(a.sun_path), "%s", path);
    if (connect(fd, (struct sockaddr *)&a, sizeof(a)) == 0) return fd;
    close(fd);
    return -1;
}

/* ---------- the card's USB endpoints ---------- */

#define IN_URBS     4       /* always waiting for the next status frame */
#define OUT_URBS    2       /* one on its way and one behind it. More would only make targets old */
#define USB_ERRORS  200     /* this many in a row: open it again */

typedef struct {
    struct usbdevfs_urb urb;
    uint8_t data[MC_FRAME_SIZE];
    int     busy;               /* OUT only: the sender sets it, the reader clears it */
    int     config;
    int64_t since;
} transfer_t;

static transfer_t in_urb[IN_URBS], out_urb[OUT_URBS];
static int direct;              /* card_fd is usbfs. Otherwise the simulated card or hidraw */
static int usb_interface, in_ep, out_ep;
static sem_t out_done;
static int64_t last_sent;       /* 0 = nothing yet since the card was opened */

static int sysfs_number(const char *dev, const char *what, int base)
{
    char path[400], text[32] = "";
    snprintf(path, sizeof(path), "/sys/bus/usb/devices/%s/%s", dev, what);
    FILE *f = fopen(path, "re");
    if (!f) return -1;
    char *ok = fgets(text, sizeof(text), f);
    fclose(f);
    return ok ? (int)strtol(text, NULL, base) : -1;
}

/* Which interface and endpoints: the first HID one with interrupt endpoints both ways */
static int find_endpoints(int fd)
{
    uint8_t d[1024];
    ssize_t n = read(fd, d, sizeof(d));
    int hid = 0;
    usb_interface = in_ep = out_ep = -1;
    for (ssize_t i = 0; i + 2 <= n && d[i] >= 2 && i + d[i] <= n; i += d[i])
    {
        if (d[i + 1] == USB_DT_INTERFACE && d[i] >= USB_DT_INTERFACE_SIZE)
        {
            hid = d[i + 5] == USB_CLASS_HID && d[i + 3] == 0;
            if (hid) { usb_interface = d[i + 2]; in_ep = out_ep = -1; }
        }
        else if (d[i + 1] == USB_DT_ENDPOINT && d[i] >= USB_DT_ENDPOINT_SIZE && hid && (d[i + 3] & 3) == USB_ENDPOINT_XFER_INT)
        {
            if (d[i + 2] & USB_DIR_IN) in_ep = d[i + 2];
            else out_ep = d[i + 2];
        }
        if (in_ep >= 0 && out_ep >= 0) return 1;
    }
    return 0;
}

static int submit(int fd, transfer_t *t, int ep)
{
    memset(&t->urb, 0, sizeof(t->urb));
    t->urb.type          = USBDEVFS_URB_TYPE_INTERRUPT;
    t->urb.endpoint      = ep;
    t->urb.buffer        = t->data;
    t->urb.buffer_length = MC_FRAME_SIZE;
    return ioctl(fd, USBDEVFS_SUBMITURB, &t->urb) == 0;
}

static int open_direct(void)
{
    static int complained = 0;
    char path[64] = "";
    struct dirent *e;
    DIR *d = opendir("/sys/bus/usb/devices");
    while (d && (e = readdir(d)))
        if (sysfs_number(e->d_name, "idVendor", 16) == USB_VENDOR && sysfs_number(e->d_name, "idProduct", 16) == USB_PRODUCT)
            snprintf(path, sizeof(path), "/dev/bus/usb/%03d/%03d", sysfs_number(e->d_name, "busnum", 10),
                     sysfs_number(e->d_name, "devnum", 10));
    if (d) closedir(d);
    if (!path[0]) { complained = 0; return -1; }

    const char *problem = NULL;
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) problem = errno == EACCES ? "no permission. Is the udev rule installed?" : strerror(errno);
    else if (!find_endpoints(fd)) problem = "it has no HID interface with two interrupt endpoints";
    else
    {
        /* takes it away from usbhid */
        struct usbdevfs_disconnect_claim claim = {.interface = usb_interface};
        if (ioctl(fd, USBDEVFS_DISCONNECT_CLAIM, &claim) < 0) problem = strerror(errno);
    }
    if (!problem)
    {
        for (int i = 0; i < IN_URBS && !problem; i++)
            if (!submit(fd, &in_urb[i], in_ep)) problem = strerror(errno);
    }
    if (!problem) { complained = 0; return fd; }
    if (fd >= 0) close(fd);
    /* it can fail once or twice while the card is still starting */
    if (++complained == 5) rtapi_print_msg(RTAPI_MSG_ERR, NAME ": can't open the card at %s: %s\n", path, problem);
    return -1;
}

static void close_direct(int fd)
{
    /* back to usbhid, for programs that use /dev/hidraw */
    struct usbdevfs_ioctl connect = {.ifno = usb_interface, .ioctl_code = USBDEVFS_CONNECT};
    ioctl(fd, USBDEVFS_RELEASEINTERFACE, &usb_interface);   /* cancels everything that's still waiting */
    ioctl(fd, USBDEVFS_IOCTL, &connect);
    close(fd);
    for (int i = 0; i < OUT_URBS; i++) __atomic_store_n(&out_urb[i].busy, 0, __ATOMIC_RELEASE);
    sem_post(&out_done);
}

static int open_card(void)
{
    if (strncmp(device, "sim:", 4) == 0) return open_simulated(device + 4);
    if (device[0]) return open(device, O_RDWR | O_CLOEXEC);
    return open_direct();
}

static void frame_came_in(item_t *item, const uint8_t *raw, int *first)
{
    if (*first) { *first = 0; return; }     /* it can be old, from before we opened the device */
    memcpy(item->raw, raw, MC_FRAME_SIZE);
    mailbox_put(&from_card, item);
}

/* The simulated card and hidraw. Returns when the card is gone */
static void read_plain(int fd, item_t *item, int *first)
{
    uint8_t raw[64];
    if (read(fd, raw, sizeof(raw)) != MC_FRAME_SIZE) *first = -1;
    else frame_came_in(item, raw, first);
}

/* Everything that's finished, both ways. *first = -1 when the card is gone */
static void read_direct(int fd, item_t *item, int *first)
{
    static int errors;
    struct usbdevfs_urb *u;

    while (ioctl(fd, USBDEVFS_REAPURBNDELAY, &u) == 0)
    {
        transfer_t *t = (transfer_t *)u;    /* urb is its first member */
        int out = t >= out_urb && t < out_urb + OUT_URBS;

        if (u->status && !out) { last_error = u->status; __atomic_add_fetch(&errors_in, 1, __ATOMIC_RELAXED); }
        if (u->status == 0) errors = 0;
        else if (u->status == -ENODEV || u->status == -ESHUTDOWN || ++errors > USB_ERRORS) { errors = 0; *first = -1; return; }
        if (u->status == -EPIPE) { unsigned ep = u->endpoint; ioctl(fd, USBDEVFS_CLEAR_HALT, &ep); }

        if (out)
        {
            delivered(t->since, u->status);
            if (u->status == 0 && t->config) __atomic_add_fetch(&configs_sent, 1, __ATOMIC_RELEASE);
            __atomic_store_n(&t->busy, 0, __ATOMIC_RELEASE);
            sem_post(&out_done);
            continue;
        }
        if (u->status == 0 && u->actual_length == MC_FRAME_SIZE) frame_came_in(item, t->data, first);
        if (!submit(fd, t, in_ep)) { *first = -1; return; }
    }
    if (errno != EAGAIN && errno != EINTR) *first = -1;
}

static void *reader(void *arg)
{
    item_t item;
    memset(&item, 0, sizeof(item));

    while (!__atomic_load_n(&quit_reader, __ATOMIC_ACQUIRE))
    {
        int fd = open_card();
        if (fd < 0) { sleep_ms(200); continue; }
        int usb = !device[0];

        pthread_mutex_lock(&fd_lock);
        card_fd   = fd;
        direct    = usb;
        last_sent = 0;
        last_delivered = 0;
        pthread_mutex_unlock(&fd_lock);
        item.session++;

        int first = 1;      /* -1 = the card is gone */
        while (first >= 0 && !__atomic_load_n(&quit_reader, __ATOMIC_ACQUIRE))
        {
            struct pollfd p = {.fd = fd, .events = usb ? POLLOUT : POLLIN};    /* usbfs: 'out' means something finished */
            int r = poll(&p, 1, 100);
            if (r == 0 || (r < 0 && errno == EINTR)) continue;
            if (r < 0 || !(p.revents & p.events)) break;
            if (usb) read_direct(fd, &item, &first);
            else     read_plain(fd, &item, &first);
        }

        pthread_mutex_lock(&fd_lock);
        card_fd = -1;
        if (usb) close_direct(fd);
        else close(fd);
        pthread_mutex_unlock(&fd_lock);
    }
    return NULL;
}

static transfer_t *free_transfer(void)
{
    for (int i = 0; i < OUT_URBS; i++) if (!__atomic_load_n(&out_urb[i].busy, __ATOMIC_ACQUIRE)) return &out_urb[i];
    return NULL;
}

/* USB is behind: wait until there's room. After that, the newest frame goes out */
static void wait_for_room(void)
{
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    t.tv_nsec += 100000000;
    if (t.tv_nsec >= 1000000000) { t.tv_nsec -= 1000000000; t.tv_sec++; }
    while (!free_transfer()) if (sem_timedwait(&out_done, &t) && errno != EINTR) break;
}

static void send_frame(const uint8_t *frame)
{
    int config = frame[offsetof(mc_config_t, frame_type)] == MC_FRAME_CONFIG;

    pthread_mutex_lock(&fd_lock);
    if (card_fd >= 0)
    {
        int64_t t = now_us();
        if (last_sent) note_delay(D_SENDER, t - last_sent);
        last_sent = t;
        if (direct)
        {
            transfer_t *u = free_transfer();
            if (u)
            {
                memcpy(u->data, frame, MC_FRAME_SIZE);
                u->config = config;
                u->since  = t;
                __atomic_store_n(&u->busy, 1, __ATOMIC_RELEASE);
                if (!submit(card_fd, u, out_ep))        /* Linux didn't take it */
                {
                    delivered(t, -errno);
                    __atomic_store_n(&u->busy, 0, __ATOMIC_RELEASE);
                }
            }
        }
        else
        {
            uint8_t raw[1 + MC_FRAME_SIZE] = {0};
            memcpy(raw + 1, frame, MC_FRAME_SIZE);
            int good = write(card_fd, raw, sizeof(raw)) == sizeof(raw);
            if (good && config) __atomic_add_fetch(&configs_sent, 1, __ATOMIC_RELEASE);
            delivered(t, good ? 0 : -errno);
        }
    }
    pthread_mutex_unlock(&fd_lock);
    /* a lost card is the reader's business */
}

static void *sender(void *arg)
{
    item_t item;
    mc_pc_frame_t f;
    uint32_t last = 0;

    memset(&f, 0, sizeof(f));
    for (;;)
    {
        while (sem_wait(&new_frame) && errno == EINTR) { }
        wait_for_room();
        while (sem_trywait(&new_frame) == 0) { }        /* late: only the newest one counts */
        if (__atomic_load_n(&quit_sender, __ATOMIC_ACQUIRE)) break;

        uint32_t n = mailbox_get(&to_card, &item);
        if (n == 0 || n == last) continue;
        if (last && n - last > 1) __atomic_add_fetch(&frames_skipped, n - last - 1, __ATOMIC_RELAXED);
        last = n;
        memcpy(f.raw, item.raw, sizeof(f.raw));
        send_frame(f.raw);
    }

    /* LinuxCNC is closing: stop the axes and switch everything off */
    uint16_t seq = f.header.seq;
    memset(&f, 0, sizeof(f));
    f.motion.version    = MC_VERSION;
    f.motion.frame_type = MC_FRAME_MOTION;
    for (int i = 0; i < 20; i++)
    {
        f.motion.seq = ++seq;
        wait_for_room();
        send_frame(f.raw);
        sleep_ms(1);
    }
    sleep_ms(5);        /* the last ones are still on their way */
    return NULL;
}

/* ------------------------------------------------------------------------------------------
 * Servo thread
 * ------------------------------------------------------------------------------------------ */

typedef enum {
    LINK_NONE,          /* no card */
    LINK_CONFIGURE,     /* sending the settings */
    LINK_READY          /* the card has them */
} link_t;

static link_t   link_state = LINK_NONE;
static mc_status_t status;              /* the newest one */
static uint32_t status_number;          /* 0 = never had one */
static uint32_t status_session;
static uint32_t status_age;             /* ms */

static int64_t  count[MC_AXES];         /* the card's position without wrapping, 1/65536 step */
static int64_t  offset[MC_AXES];        /* what 'count' is where LinuxCNC says 0 */
static int      have_count;

static uint16_t seq;
static uint32_t configs_mark;           /* configs_sent when we began configuring */
static uint32_t configure_count;        /* status frames since the card got the settings */
static uint32_t ready_ms;

static int      enabled;                /* we are telling the card to follow */
static int      was_enable;             /* the enable pin, last time */
static uint32_t enabled_ms;
static int      started;                /* the card reacted to it */

static int      faulted;                /* until LinuxCNC has let go of enable */
static uint32_t fault_ms;
static int      refuse;                 /* never going to work: wrong version, servo period or setting */
static uint8_t  underruns_seen;

static const char *fault_name(int f)
{
    static const char *const name[] = {"none", "DISCONNECTED: the PC went quiet for too long",
        "OVERSPEED: an axis was asked to go faster than max-rate",
        "START_MISMATCH: the first target was not where the axis stands",
        "BAD_CONFIG: a setting is out of range", "INTERNAL"};
    return f >= 0 && f < (int)(sizeof(name) / sizeof(name[0])) ? name[f] : "unknown";
}

static void set_fault(const char *why)
{
    if (!faulted) rtapi_print_msg(RTAPI_MSG_ERR, NAME ": %s. Machine off.\n", why);
    faulted  = 1;
    fault_ms = 0;
    enabled  = 0;
}

static void lost_link(const char *why)
{
    if (link_state == LINK_NONE) return;
    link_state = LINK_NONE;
    set_fault(why);
}

static double axis_scale(int i)
{
    double s = hal->axis[i].scale;
    return s != 0 ? s : 1;
}

/* A new status frame came in */
static void take_status(const item_t *item)
{
    mc_card_frame_t f;
    memcpy(f.raw, item->raw, sizeof(f.raw));

    if (f.status.version != MC_VERSION)
    {
        if (!refuse)
            rtapi_print_msg(RTAPI_MSG_ERR, NAME ": the card speaks protocol version %d, this driver %d. Refusing to run.\n",
                            f.status.version, MC_VERSION);
        refuse = 1;
        return;
    }

    int rebooted = have_count &&
        (item->session != status_session ||                             /* it was unplugged */
         (int32_t)(f.status.uptime_ms - status.uptime_ms) < 0 ||
         (f.status.state == MC_STATE_UNCONFIGURED && status.state != MC_STATE_UNCONFIGURED));

    for (int i = 0; i < MC_AXES; i++)
    {
        int32_t now = f.status.position[i];
        if (!have_count)
        {
            count[i] = offset[i] = now;                                 /* here is 0 */
        }
        else if (rebooted)
        {
            offset[i] = now - (count[i] - offset[i]);                   /* no jump in the feedback */
            count[i]  = now;
        }
        else
        {
            count[i] += (int32_t)((uint32_t)now - (uint32_t)status.position[i]);
        }
    }
    if (!have_count || rebooted) underruns_seen = f.status.underrun_count;
    have_count = 1;

    if (rebooted)
    {
        lost_link("the card restarted");
        rtapi_print_msg(RTAPI_MSG_ERR, NAME ": the card restarted, so its position is lost. Go back to your start point and home again.\n");
        *hal->position_lost = 1;
    }
    status         = f.status;
    status_session = item->session;
    *hal->underruns += (uint8_t)(status.underrun_count - underruns_seen);
    underruns_seen   = status.underrun_count;

    if (link_state == LINK_NONE)
    {
        link_state      = LINK_CONFIGURE;
        configure_count = 0;
        configs_mark = __atomic_load_n(&configs_sent, __ATOMIC_ACQUIRE);
    }
}

static void check_link(int new_status)
{
    if (link_state == LINK_CONFIGURE)
    {
        /* Don't judge by a status from before the card had the settings */
        int arrived = __atomic_load_n(&configs_sent, __ATOMIC_ACQUIRE) - configs_mark >= 3;
        if (!arrived) configure_count = 0;
        else if (new_status) configure_count++;
        if (configure_count < 20) return;

        if (status.last_fault == MC_FAULT_BAD_CONFIG)
        {
            if (!refuse) rtapi_print_msg(RTAPI_MSG_ERR, NAME ": the card refused the settings: one is out of range.\n");
            refuse = 1;
        }
        else if (status.state == MC_STATE_IDLE)
        {
            link_state = LINK_READY;
            ready_ms   = 0;
        }
    }
    else if (link_state == LINK_READY) ready_ms++;
}

static int recent_delay(int who)       /* ms */
{
    int32_t us = __atomic_load_n(&delay_now[who], __ATOMIC_RELAXED);
    if (delay_before[who] > us) us = delay_before[who];
    if (who == D_USB && direct)         /* and what still hasn't arrived */
        for (int i = 0; i < OUT_URBS; i++)
            if (__atomic_load_n(&out_urb[i].busy, __ATOMIC_ACQUIRE) && now_us() - out_urb[i].since > us) us = now_us() - out_urb[i].since;
    return us / 1000;
}

static void check_delays(void)          /* every ms */
{
    static int64_t last;
    static int count;
    int64_t t = now_us();
    if (last) note_delay(D_SERVO, t - last);
    last = t;
    if (++count < 1000) return;
    count = 0;
    errors_out_before[0] = errors_out_before[1];
    errors_in_before[0]  = errors_in_before[1];
    errors_out_before[1] = __atomic_load_n(&errors_out, __ATOMIC_RELAXED);
    errors_in_before[1]  = __atomic_load_n(&errors_in, __ATOMIC_RELAXED);
    for (int i = 0; i < DELAYS; i++) delay_before[i] = __atomic_exchange_n(&delay_now[i], 0, __ATOMIC_RELAXED);
}

static int64_t reserve_full;            /* when the card last had most of its buffer */

static void check_enabled(void)
{
    char text[400];
    if (!enabled) return;
    if (!enabled_ms++ || status.buffer_level + 4u >= hal->buffer_ms) reserve_full = now_us();

    switch (status.state)
    {
        case MC_STATE_ARMING:
        case MC_STATE_RUNNING:
        case MC_STATE_UNDERRUN:
            started = 1;
            return;
        case MC_STATE_STOPPING:
        case MC_STATE_FAULT:
            snprintf(text, sizeof(text), "the card stopped, %s", fault_name(status.last_fault));
            if (status.last_fault == MC_FAULT_DISCONNECTED)
            {
                size_t n = strlen(text);
                snprintf(text + n, sizeof(text) - n, " (longest pause just now: LinuxCNC %d ms, sending %d ms, USB %d ms. "
                         "USB errors to card %d, from card %d, last %d. Reserve gone in %d ms)",
                         recent_delay(D_SERVO), recent_delay(D_SENDER), recent_delay(D_USB),
                         errors_out - errors_out_before[0], errors_in - errors_in_before[0], last_error,
                         (int)((now_us() - reserve_full) / 1000));
            }
            set_fault(text);
            return;
        default:
            if (started) set_fault("the card stopped by itself");
            else if (enabled_ms > START_MS) set_fault("the card did not react to enable");
    }
}

static void motioncard_read(void *arg, long period)
{
    item_t item;

    if ((period < SERVO_NS * 99 / 100 || period > SERVO_NS * 101 / 100) && !refuse)
    {
        rtapi_print_msg(RTAPI_MSG_ERR, NAME ": the servo period is %ld ns and must be 1000000. Refusing to run.\n", period);
        refuse = 1;
    }

    check_delays();
    uint32_t n = mailbox_get(&from_card, &item);
    int new_status = n && n != status_number;
    if (new_status)
    {
        status_number = n;
        status_age    = 0;
        take_status(&item);
    }
    else if (status_age < 1000000) status_age++;

    if (status_age > STATUS_LOST_MS) lost_link("no answer from the card");
    check_link(new_status);
    check_enabled();
    if (refuse && enabled) set_fault("refusing to run");

    if (faulted)
    {
        fault_ms++;
        if (!*hal->enable && fault_ms > FAULT_HOLD_MS && link_state == LINK_READY && status.state == MC_STATE_IDLE)
            faulted = 0;
    }

    /* ---------- pins ---------- */

    int up = link_state != LINK_NONE;
    if (have_count)
        for (int i = 0; i < MC_AXES; i++)
            *hal->axis[i].fb = (double)(count[i] - offset[i]) / MC_STEP_ONE / axis_scale(i);

    for (int i = 0; i < IO_PINS; i++)
    {
        int on = up && (status.inputs >> i & 1);
        *hal->in[i]     = on;
        *hal->in_not[i] = !on;
    }
    *hal->connected    = up;
    *hal->ok           = link_state == LINK_READY && !faulted && !refuse;
    /* ready_ms: the card must have seen enable off after the settings */
    *hal->ready        = *hal->ok && (enabled || (status.state == MC_STATE_IDLE && ready_ms > 20));
    *hal->state        = up ? status.state : -1;
    *hal->fault        = status.last_fault;
    *hal->buffer_level = up ? status.buffer_level : 0;
    *hal->buffer_count = up ? status.buffer_count : 0;
    *hal->skipped      = __atomic_load_n(&frames_skipped, __ATOMIC_RELAXED);
    *hal->usb_errors   = __atomic_load_n(&errors_out, __ATOMIC_RELAXED) + __atomic_load_n(&errors_in, __ATOMIC_RELAXED);
    *hal->usb_errors_out = __atomic_load_n(&errors_out, __ATOMIC_RELAXED);
    *hal->usb_row_max  = out_row_max;
    *hal->usb_last_error = last_error;
    *hal->status_gap   = up ? status_age : 0;
    if (up && (hal_s32_t)status_age > hal->status_gap_max) hal->status_gap_max = status_age;
}

static void make_config(mc_config_t *c)
{
    int fits = hal->buffer_ms <= 255 && hal->grace_ms <= 255 && hal->step_high_us <= 255 &&
               hal->step_low_us <= 255 && hal->dir_setup_us <= 255 && hal->dir_hold_us <= 255 &&
               hal->max_rate <= 65535 && hal->pwm_hz <= 65535 &&
               hal->disconnect_pulse_outputs <= 15 && hal->disconnect_pulse_ms <= 2550;

    c->frame_type = MC_FRAME_CONFIG;
    for (int i = 0; i < MC_AXES; i++)
    {
        double d = fabs(hal->axis[i].stop_accel * hal->axis[i].scale);
        if (d >= 1 && d < 4e9) c->stop_decel[i] = (uint32_t)d;
        else fits = 0;
    }
    /* A setting that's too big for its field must not quietly turn into another one.
       The card checks everything else, and refuses a buffer of 0. */
    c->buffer_ms    = fits ? hal->buffer_ms : 0;
    c->grace_ms     = hal->grace_ms;
    c->step_high_us = hal->step_high_us;
    c->step_low_us  = hal->step_low_us;
    c->dir_setup_us = hal->dir_setup_us;
    c->dir_hold_us  = hal->dir_hold_us;
    c->max_rate     = hal->max_rate;
    c->pwm_hz       = hal->pwm_hz;
    c->disconnect_pulse_outputs = hal->disconnect_pulse_outputs;
    c->disconnect_pulse_10ms    = hal->disconnect_pulse_ms / 10;
}

static void make_motion(mc_motion_t *m)
{
    m->frame_type = MC_FRAME_MOTION;
    m->control    = enabled ? MC_CTRL_ENABLE : 0;
    for (int i = 0; i < MC_AXES; i++)
    {
        int64_t t = enabled ? offset[i] + llround(*hal->axis[i].cmd * axis_scale(i) * MC_STEP_ONE) : count[i];
        m->target[i] = (int32_t)(uint32_t)(uint64_t)t;
    }
    for (int i = 0; i < IO_PINS; i++) if (*hal->out[i]) m->outputs |= 1 << i;

    double duty = hal->pwm_scale != 0 ? *hal->pwm / hal->pwm_scale : 0;
    if (!(duty > 0)) duty = 0;          /* also catches NaN */
    if (duty > 1) duty = 1;
    m->pwm = (uint16_t)(duty * 65535 + 0.5);
}

static void motioncard_write(void *arg, long period)
{
    int enable = *hal->enable;
    if (enable && !was_enable)
    {
        if (*hal->ready)
        {
            enabled = 1;
            enabled_ms = 0;
            started = 0;
            *hal->position_lost = 0;
        }
        else set_fault("switched on while the card wasn't ready");
    }
    if (!enable) enabled = 0;
    was_enable = enable;

    seq++;                              /* the time stamp: always, also when nothing gets sent */
    if (link_state == LINK_NONE || refuse) return;

    item_t item;
    mc_pc_frame_t f;
    memset(&item, 0, sizeof(item));
    memset(&f, 0, sizeof(f));
    f.header.version = MC_VERSION;
    f.header.seq     = seq;

    /* The card only takes settings in these two states. Otherwise enable off gets it there */
    int takes_config = status.state == MC_STATE_UNCONFIGURED || status.state == MC_STATE_IDLE;
    if (link_state == LINK_CONFIGURE && takes_config) make_config(&f.config);
    else make_motion(&f.motion);
    if (link_state == LINK_CONFIGURE && !takes_config)
        configs_mark = __atomic_load_n(&configs_sent, __ATOMIC_ACQUIRE);

    f.header.version = MC_VERSION;
    memcpy(item.raw, f.raw, sizeof(item.raw));
    mailbox_put(&to_card, &item);
    sem_post(&new_frame);
}

/* ------------------------------------------------------------------------------------------
 * Loading and unloading
 * ------------------------------------------------------------------------------------------ */

static int start_thread(pthread_t *t, void *(*f)(void *), const char *name)
{
    pthread_attr_t a;
    struct sched_param p = {.sched_priority = priority};

    pthread_attr_init(&a);
    pthread_attr_setstacksize(&a, 256 * 1024);
    pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&a, SCHED_FIFO);
    pthread_attr_setschedparam(&a, &p);

    int r = pthread_create(t, &a, f, NULL);
    if (r == EPERM)
    {
        rtapi_print_msg(RTAPI_MSG_WARN, NAME ": no real-time priority for the USB %s thread\n", name);
        pthread_attr_setinheritsched(&a, PTHREAD_INHERIT_SCHED);
        r = pthread_create(t, &a, f, NULL);
    }
    pthread_attr_destroy(&a);
    if (r) rtapi_print_msg(RTAPI_MSG_ERR, NAME ": can't start the USB %s thread: %s\n", name, strerror(r));
    return r;
}

static int make_pins(void)
{
    int r = 0;
#define PIN(type, dir, where, ...)   r |= hal_pin_##type##_newf(dir, &(where), comp_id, NAME "." __VA_ARGS__)
#define PARAM(type, dir, where, ...) r |= hal_param_##type##_newf(dir, &(where), comp_id, NAME "." __VA_ARGS__)
    for (int i = 0; i < MC_AXES; i++)
    {
        PIN(float, HAL_IN,  hal->axis[i].cmd, "%d.position-cmd", i);
        PIN(float, HAL_OUT, hal->axis[i].fb,  "%d.position-fb", i);
        PARAM(float, HAL_RW, hal->axis[i].scale, "%d.scale", i);
        PARAM(float, HAL_RW, hal->axis[i].stop_accel, "%d.stop-accel", i);
    }
    for (int i = 0; i < IO_PINS; i++)
    {
        PIN(bit, HAL_IN,  hal->out[i],    "out-%d", i + 1);
        PIN(bit, HAL_OUT, hal->in[i],     "in-%d", i + 1);
        PIN(bit, HAL_OUT, hal->in_not[i], "in-%d-not", i + 1);
    }
    PIN(bit, HAL_IN,  hal->enable,        "enable");
    PIN(bit, HAL_OUT, hal->ready,         "ready");
    PIN(bit, HAL_OUT, hal->ok,            "ok");
    PIN(bit, HAL_OUT, hal->connected,     "connected");
    PIN(bit, HAL_OUT, hal->position_lost, "position-lost");
    PIN(float, HAL_IN, hal->pwm,          "pwm");
    PIN(s32, HAL_OUT, hal->state,         "state");
    PIN(s32, HAL_OUT, hal->fault,         "last-fault");
    PIN(s32, HAL_OUT, hal->buffer_level,  "buffer-level");
    PIN(s32, HAL_OUT, hal->buffer_count,  "buffer-count");
    PIN(s32, HAL_OUT, hal->underruns,     "underruns");
    PIN(s32, HAL_OUT, hal->skipped,       "frames-skipped");
    PIN(s32, HAL_OUT, hal->status_gap,    "status-gap");
    PARAM(s32, HAL_RW, hal->status_gap_max, "status-gap-max");
    PARAM(s32, HAL_RW, hal->delay_max[D_SERVO],  "servo-pause-max-us");
    PARAM(s32, HAL_RW, hal->delay_max[D_SENDER], "sending-pause-max-us");
    PARAM(s32, HAL_RW, hal->delay_max[D_USB],    "usb-pause-max-us");
    PIN(s32, HAL_OUT, hal->usb_errors,    "usb-errors");
    PIN(s32, HAL_OUT, hal->usb_errors_out, "usb-errors-to-card");
    PIN(s32, HAL_OUT, hal->usb_row_max,   "usb-errors-in-a-row");
    PIN(s32, HAL_OUT, hal->usb_last_error, "usb-last-error");
    PARAM(float, HAL_RW, hal->pwm_scale,  "pwm-scale");
    PARAM(u32, HAL_RW, hal->buffer_ms,    "buffer-ms");
    PARAM(u32, HAL_RW, hal->grace_ms,     "coast-ms");
    PARAM(u32, HAL_RW, hal->step_high_us, "step-high-us");
    PARAM(u32, HAL_RW, hal->step_low_us,  "step-low-us");
    PARAM(u32, HAL_RW, hal->dir_setup_us, "dir-setup-us");
    PARAM(u32, HAL_RW, hal->dir_hold_us,  "dir-hold-us");
    PARAM(u32, HAL_RW, hal->max_rate,     "max-rate");
    PARAM(u32, HAL_RW, hal->pwm_hz,       "pwm-hz");
    PARAM(u32, HAL_RW, hal->disconnect_pulse_outputs, "disconnect-pulse-outputs");
    PARAM(u32, HAL_RW, hal->disconnect_pulse_ms,      "disconnect-pulse-ms");
    r |= hal_export_funct(NAME ".read",  motioncard_read,  NULL, 1, 0, comp_id);
    r |= hal_export_funct(NAME ".write", motioncard_write, NULL, 1, 0, comp_id);
    return r;
}

static void stop_threads(void)
{
    /* the sender first: its last frames need the reader */
    __atomic_store_n(&quit_sender, 1, __ATOMIC_RELEASE);
    sem_post(&new_frame);
    if (sender_started) pthread_join(sender_thread, NULL);
    __atomic_store_n(&quit_reader, 1, __ATOMIC_RELEASE);
    if (reader_started) pthread_join(reader_thread, NULL);
}

int rtapi_app_main(void)
{
    comp_id = hal_init(NAME);
    if (comp_id < 0) return comp_id;

    hal = hal_malloc(sizeof(hal_t));
    if (!hal) { hal_exit(comp_id); return -ENOMEM; }
    memset(hal, 0, sizeof(hal_t));
    if (make_pins()) { hal_exit(comp_id); return -EINVAL; }

    for (int i = 0; i < MC_AXES; i++)
    {
        hal->axis[i].scale      = 1;
        hal->axis[i].stop_accel = 400;
    }
    hal->pwm_scale = 1;
    hal->buffer_ms = 20;
    hal->grace_ms  = 5;
    hal->step_high_us = hal->step_low_us = hal->dir_setup_us = hal->dir_hold_us = 20;
    hal->max_rate = 20000;
    hal->pwm_hz   = 1000;
    *hal->state   = -1;

    sem_init(&new_frame, 0, 0);
    sem_init(&out_done, 0, 0);
    reader_started = start_thread(&reader_thread, reader, "reader") == 0;
    sender_started = start_thread(&sender_thread, sender, "sender") == 0;
    if (!reader_started || !sender_started)
    {
        stop_threads();
        hal_exit(comp_id);
        return -EAGAIN;
    }
    hal_ready(comp_id);
    return 0;
}

void rtapi_app_exit(void)
{
    stop_threads();
    hal_exit(comp_id);
}
