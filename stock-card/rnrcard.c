/*
 * rnrcard.c : LinuxCNC (HAL) driver for the STOCK "RNR ECO MOTION 2.0" USB card (a720:f803)
 *
 * EXPERIMENTAL. Only ever run against a simulated card. Never on a real one.
 *
 * Protocol facts come from two published descriptions, no code was taken from either:
 *   github.com/fikretpalas/rnr-eco-motion-2.0  (Fikret Palas, CC BY 4.0)
 *   github.com/manuprendlair/GRBL2MACH         (docs/PROTOCOL.md)
 *
 * The card takes whole steps per slice of 5 ms and queues the slices. A slice really takes about 5.02 ms,
 * so LinuxCNC would slowly run ahead of it. Here each slice covers a bit more or less of LinuxCNC's path,
 * so that the queue keeps its length. No step is ever added or dropped by that.
 *
 *   addf rnrcard.read  servo-thread   (first)
 *   addf rnrcard.write servo-thread   (last)
 *
 * While enabled, pos-fb is the commanded position: the card reports only every 50 ms and runs behind by
 * the length of the queue. The driver itself checks that the card's step counters follow what was sent.
 * Probing and homing to a switch are therefore NOT supported yet: the contact would be seen too late.
 */
#include "rtapi.h"
#include "rtapi_app.h"
#include "hal.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <linux/usb/ch9.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#define NAME "rnrcard"
#define USB_VENDOR  0xa720
#define USB_PRODUCT 0xf803
#define EP_IN  0x81
#define EP_OUT 0x01
#define AXES 4
#define IO_PINS 4
#define IN_LEN 49
#define SHORT_LEN 9
#define LONG_LEN 27
#define MAX_STEPS 500           /* per slice: 100 kHz x 5 ms */
#define STATUS_LOST_MS 250      /* one comes every 50 ms */
#define STILL_SLICES 200        /* standing still this long: end the run, so the queue is known to be empty */

enum { OP_ESTOP = 1, OP_CLEAR = 2, OP_OUTPUTS = 3, OP_SLICE = 4, OP_END = 6, OP_PRERESET = 7, OP_CANCEL = 8,
       OP_POSITIONS = 9, OP_PWM = 14, OP_CONFIG = 15 };
enum { ST_ESTOP = 0, ST_READY = 1, ST_PROGRAM = 6, ST_ENDING = 7 };

MODULE_AUTHOR("Eitan Tal");
MODULE_DESCRIPTION("Stock RNR ECO MOTION 2.0 USB card");
MODULE_LICENSE("GPL");
static char *device = "";
RTAPI_MP_STRING(device, "sim:/path for the simulated card. Empty: the real one");
static int priority = 80;
RTAPI_MP_INT(priority, "real-time priority of the USB thread");

typedef struct {
    struct { hal_float_t *cmd, *fb; hal_float_t scale; } axis[AXES];
    hal_bit_t *enable, *ready, *ok, *connected, *position_lost, *out[IO_PINS], *in[IO_PINS], *in_not[IO_PINS];
    hal_float_t *pwm, *queue_ms;
    hal_s32_t *state, *underruns, *usb_errors, *faults, *gap;
    hal_u32_t lead_ms, slice_us, estop_input, estop_active_low, step_invert, dir_invert;
} hal_t;
static hal_t *hal;
static int comp_id = -1;

/* ---------- between the servo thread and the USB thread ---------- */

typedef struct { uint8_t b[LONG_LEN]; int len; uint32_t gen; } frame_t;
#define FIFO 1024
static frame_t fifo[FIFO];
static uint32_t fifo_in, fifo_out, fifo_gen;    /* frames of an older generation are thrown away */
static int fifo_full;

typedef struct { uint8_t b[IN_LEN]; int64_t t; uint32_t session; } report_t;
static report_t report[8];
static uint32_t report_number;
static int32_t errors, lost_frames, last_error, gap_max;     /* gap_max: longest time without a report, ms */
static int quit, wake = -1;
static pthread_t usb_thread;
static int thread_started;

static int64_t now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000LL + t.tv_nsec / 1000;
}

static void put32(uint8_t *p, int32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint32_t)v >> (8 * i); }
static int32_t get32(const uint8_t *p) { return (int32_t)(p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24); }

static frame_t *new_frame(int op)
{
    static frame_t spare;
    uint32_t n = fifo_in;
    frame_t *f = &fifo[n % FIFO];
    if (n - __atomic_load_n(&fifo_out, __ATOMIC_ACQUIRE) >= FIFO) { fifo_full = 1; f = &spare; }
    memset(f, 0, sizeof(*f));
    int lng = op == OP_SLICE || op == OP_POSITIONS || op == OP_CONFIG;
    f->b[0] = lng ? 3 : 2;
    f->b[1] = op;
    f->len = lng ? LONG_LEN : SHORT_LEN;
    f->gen = fifo_gen;
    return f;
}
static void push(void)
{
    uint64_t one = 1;
    if (!fifo_full) __atomic_store_n(&fifo_in, fifo_in + 1, __ATOMIC_RELEASE);
    if (write(wake, &one, sizeof(one)) < 0) {}      /* never blocks */
}
static void send_short(int op, int value) { frame_t *f = new_frame(op); f->b[5] = value; push(); }
static void send_pwm(int duty)
{
    frame_t *f = new_frame(OP_PWM);
    f->b[5] = duty; f->b[6] = duty >> 8; f->b[7] = 1000 & 255; f->b[8] = 1000 >> 8;
    push();
}

/* ---------- USB thread ---------- */

typedef struct { struct usbdevfs_urb urb; uint8_t data[64]; int busy; } urb_t;
static urb_t in_urb[2], out_urb[2];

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

static int submit(int fd, urb_t *u, int ep, int len)
{
    memset(&u->urb, 0, sizeof(u->urb));
    u->urb.type = USBDEVFS_URB_TYPE_INTERRUPT;
    u->urb.endpoint = ep;
    u->urb.buffer = u->data;
    u->urb.buffer_length = len;
    return ioctl(fd, USBDEVFS_SUBMITURB, &u->urb) == 0;
}

static int open_card(void)
{
    static int complained;
    if (strncmp(device, "sim:", 4) == 0)
    {
        struct sockaddr_un a = {.sun_family = AF_UNIX};
        int fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        snprintf(a.sun_path, sizeof(a.sun_path), "%s", device + 4);
        if (fd >= 0 && connect(fd, (struct sockaddr *)&a, sizeof(a)) == 0) return fd;
        if (fd >= 0) close(fd);
        return -1;
    }
    char path[64] = "";
    struct dirent *e;
    DIR *d = opendir("/sys/bus/usb/devices");
    while (d && (e = readdir(d)))
        if (sysfs_number(e->d_name, "idVendor", 16) == USB_VENDOR && sysfs_number(e->d_name, "idProduct", 16) == USB_PRODUCT)
            snprintf(path, sizeof(path), "/dev/bus/usb/%03d/%03d", sysfs_number(e->d_name, "busnum", 10), sysfs_number(e->d_name, "devnum", 10));
    if (d) closedir(d);
    if (!path[0]) { complained = 0; return -1; }
    int fd = open(path, O_RDWR | O_CLOEXEC);
    struct usbdevfs_disconnect_claim claim = {.interface = 0};
    if (fd >= 0 && ioctl(fd, USBDEVFS_DISCONNECT_CLAIM, &claim) == 0 &&
        submit(fd, &in_urb[0], EP_IN, 64) && submit(fd, &in_urb[1], EP_IN, 64)) { complained = 0; return fd; }
    int why = errno;
    if (fd >= 0) close(fd);
    if (++complained == 5) rtapi_print_msg(RTAPI_MSG_ERR, NAME ": can't open the card at %s: %s\n", path, strerror(why));
    return -1;
}

static void came_in(const uint8_t *b, int len, uint32_t session)
{
    if (len != IN_LEN || b[0] != 1) return;
    uint32_t n = report_number + 1;
    report_t *r = &report[n % 8];
    memcpy(r->b, b, IN_LEN);
    r->t = now_us();
    r->session = session;
    __atomic_store_n(&report_number, n, __ATOMIC_RELEASE);
}

static void *usb_main(void *arg)
{
    uint32_t session = 0;
    int sim = device[0] != 0;
    uint64_t junk;
    while (!__atomic_load_n(&quit, __ATOMIC_ACQUIRE))
    {
        int fd = open_card();
        if (fd < 0) { usleep(200000); continue; }
        session++;
        uint16_t seq = 0;
        int alive = 1;
        const char *why = "it was closed";
        int64_t quit_at = 0, last_in = now_us();
        out_urb[0].busy = out_urb[1].busy = 0;
        while (alive)
        {
            struct pollfd p[2] = {{.fd = fd, .events = sim ? POLLIN : POLLOUT}, {.fd = wake, .events = POLLIN}};
            poll(p, 2, 20);
            if (p[1].revents && read(wake, &junk, sizeof(junk)) < 0) {}
            if (sim)
            {
                uint8_t b[64];
                ssize_t n;
                while ((n = recv(fd, b, sizeof(b), 0)) > 0) came_in(b, n, session);
                if (n == 0 || (errno != EAGAIN && errno != EINTR)) { alive = 0; why = "the simulated card is gone"; }
            }
            else
            {
                struct usbdevfs_urb *u;
                int r;
                while ((r = ioctl(fd, USBDEVFS_REAPURBNDELAY, &u)) == 0)
                {
                    urb_t *t = (urb_t *)u;
                    int out = t == &out_urb[0] || t == &out_urb[1];
                    if (u->status) { last_error = u->status; __atomic_add_fetch(&errors, 1, __ATOMIC_RELAXED); }
                    if (u->status == -ENODEV || u->status == -ESHUTDOWN) { alive = 0; why = "unplugged"; break; }
                    if (out)
                    {   /* a slice that may be missing: never go on as if nothing happened */
                        t->busy = 0;
                        if (u->status) __atomic_add_fetch(&lost_frames, 1, __ATOMIC_RELEASE);
                        continue;
                    }
                    if (u->status == 0)
                    {
                        int64_t t_in = now_us();
                        if ((t_in - last_in) / 1000 > gap_max) gap_max = (t_in - last_in) / 1000;
                        last_in = t_in;
                        came_in(t->data, u->actual_length, session);
                    }
                    if (u->status == -EPIPE) { unsigned ep = EP_IN; ioctl(fd, USBDEVFS_CLEAR_HALT, &ep); }
                    if (!submit(fd, t, EP_IN, 64)) { last_error = -errno; why = "can't ask for reports"; alive = 0; break; }
                }
                if (r < 0 && errno != EAGAIN && errno != EINTR) { last_error = -errno; why = "USB error"; alive = 0; }
            }
            while (alive)
            {
                uint32_t n = fifo_out;
                if (n == __atomic_load_n(&fifo_in, __ATOMIC_ACQUIRE)) break;
                frame_t *f = &fifo[n % FIFO];
                if (f->gen == __atomic_load_n(&fifo_gen, __ATOMIC_ACQUIRE))
                {
                    urb_t *t = !out_urb[0].busy ? &out_urb[0] : !out_urb[1].busy ? &out_urb[1] : NULL;
                    if (!sim && !t) break;
                    if (f->b[1] == OP_PRERESET) seq = 0;
                    f->b[3] = seq; f->b[4] = seq >> 8;
                    if (sim)
                    {
                        if (send(fd, f->b, f->len, MSG_NOSIGNAL) < 0)
                        {
                            if (errno == EAGAIN) break;
                            alive = 0;
                        }
                    }
                    else
                    {
                        memcpy(t->data, f->b, f->len);
                        t->busy = 1;
                        if (!submit(fd, t, EP_OUT, f->len)) { last_error = -errno; why = "can't send"; t->busy = 0; alive = 0; }
                    }
                    seq++;
                }
                __atomic_store_n(&fifo_out, n + 1, __ATOMIC_RELEASE);
            }
            if (__atomic_load_n(&quit, __ATOMIC_ACQUIRE))
            {   /* the last frames get out first, the stop is one of them */
                if (!quit_at) quit_at = now_us();
                int empty = fifo_out == __atomic_load_n(&fifo_in, __ATOMIC_ACQUIRE) && (sim || (!out_urb[0].busy && !out_urb[1].busy));
                if (empty || now_us() - quit_at > 500000) alive = 0;
            }
        }
        if (!quit_at) rtapi_print_msg(RTAPI_MSG_ERR, NAME ": lost the connection: %s (error %d)\n", why, last_error);
        if (!sim)
        {
            unsigned i = 0;
            struct usbdevfs_ioctl again = {.ifno = 0, .ioctl_code = USBDEVFS_CONNECT};
            ioctl(fd, USBDEVFS_RELEASEINTERFACE, &i);
            ioctl(fd, USBDEVFS_IOCTL, &again);
        }
        close(fd);
    }
    return NULL;
}

/* ---------- servo thread ---------- */

typedef enum { NONE, ARMING, SETTLE, READY, PARKED, RUNNING, ENDING, FAULT } mode_t_;
static mode_t_ mode = NONE;
static uint32_t mode_ms;                /* how long in this mode */
static report_t st;
static uint32_t st_number, st_session;
static int fresh;                       /* a new report this time */
static int32_t count[AXES], settle_count[AXES];
static int settled;
static double offset[AXES];             /* position = count / scale + offset */
static int had_session;

#define HIST 8192                       /* LinuxCNC's path, one sample per servo period */
static double path[HIST][AXES];
static int64_t now;
static double cursor;                   /* the path up to here is in slices */

#define SLICES 4096
static int32_t sent_pos[SLICES][AXES];  /* the counters after slice n of this run */
static int64_t sent;                    /* slices sent in this run */
static double done;                     /* slices the card has run, estimated */
static int still, misses, dry, lost_seen, out_now, pwm_now;
static double ms;                       /* servo period */

static void go(mode_t_ m) { mode = m; mode_ms = 0; settled = 0; }

static void stop_card(void)
{
    __atomic_store_n(&fifo_gen, fifo_gen + 1, __ATOMIC_RELEASE);
    fifo_full = 0;
    send_short(OP_CANCEL, 0);
    send_short(OP_OUTPUTS, 0);
    send_pwm(0);
    out_now = pwm_now = 0;
}

static int moving(void)                 /* is there still a step in the card's queue? */
{
    for (int64_t k = (int64_t)done; k < sent; k++)
        if (memcmp(sent_pos[k % SLICES], sent_pos[(k + 1) % SLICES], sizeof(sent_pos[0]))) return 1;
    return 0;
}

static void fault(const char *why)
{
    rtapi_print_msg(RTAPI_MSG_ERR, NAME ": STOPPED: %s\n", why);
    ++*hal->faults;
    *hal->position_lost = 1;
    stop_card();
    go(FAULT);
}

static void arm(void)
{
    send_short(OP_PRERESET, 0);
    send_short(OP_CLEAR, 0);
    frame_t *f = new_frame(OP_POSITIONS);       /* what they are already */
    for (int i = 0; i < AXES; i++) put32(f->b + 5 + 4 * i, count[i]);
    f->b[21] = 15;
    push();
    f = new_frame(OP_CONFIG);
    f->b[13] = (hal->estop_input & 15) << 4;
    f->b[14] = hal->estop_active_low ? 0x20 : 0;
    f->b[15] = (hal->step_invert & 15) | (hal->dir_invert & 15) << 4;
    f->b[16] = 100;
    f->b[17] = 5;
    push();
}

/* Where in the queue is the card? Its counters tell, as long as something moves */
static void locate(double age)
{
    double best = 1e9, at = done - age;
    int64_t from = (int64_t)at - 60;
    if (from < 0) from = 0;
    if (from < sent - SLICES + 2) from = sent - SLICES + 2;
    if (at < 0) at = 0;
    for (int64_t k = from; k < sent; k++)
    {
        const int32_t *a = sent_pos[k % SLICES], *b = sent_pos[(k + 1) % SLICES];
        int big = 0, fits = 1;
        for (int i = 0; i < AXES; i++)
        {
            int32_t whole = b[i] - a[i], part = count[i] - a[i];
            if (whole >= 0 ? (part < 0 || part > whole) : (part > 0 || part < whole)) fits = 0;
            if (abs(whole) > abs(b[big] - a[big])) big = i;
        }
        if (!fits) continue;
        double m = b[big] != a[big] ? k + (double)(count[big] - a[big]) / (b[big] - a[big])
                                    : at < k ? k : at > k + 1 ? k + 1 : at;
        if (fabs(m - at) < fabs(best)) best = m - at;
    }
    if (best > 1e8) { misses++; return; }
    misses = 0;
    done += best * (sent < 40 ? 0.5 : 0.2);
}

static int32_t target(int i, double when)
{
    int64_t k = (int64_t)floor(when);
    double f = when - k, a = path[k % HIST][i], b = path[(k + 1) % HIST][i];
    if (k >= now) { b = a = path[now % HIST][i]; }
    return (int32_t)(int64_t)llrint((a + (b - a) * f - offset[i]) * hal->axis[i].scale);
}

static void add_slice(const int32_t *to, int outputs)
{
    const int32_t *from = sent_pos[sent % SLICES];
    int32_t *next = sent_pos[(sent + 1) % SLICES];
    frame_t *f = new_frame(OP_SLICE);
    int any = 0;
    for (int i = 0; i < AXES; i++)
    {
        int32_t d = to[i] - from[i];
        if (d > MAX_STEPS) d = MAX_STEPS;
        if (d < -MAX_STEPS) d = -MAX_STEPS;
        if (d) any = 1;
        next[i] = from[i] + d;
        put32(f->b + 9 + 4 * i, d);
    }
    f->b[25] = outputs;
    push();
    sent++;
    still = any ? 0 : still + 1;
}

static void rnr_read(void *arg, long period)
{
    ms = period / 1e6;
    if (mode_ms < 1000000) mode_ms += period / 1000000 ? period / 1000000 : 1;
    fresh = 0;
    uint32_t n = __atomic_load_n(&report_number, __ATOMIC_ACQUIRE);
    if (n != st_number)
    {
        report_t r = report[n % 8];
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&report_number, __ATOMIC_RELAXED) - n < 7) { st = r; st_number = n; fresh = 1; }
    }
    double age = st_number ? (now_us() - st.t) / 1000.0 : 1e9;
    int connected = age < STATUS_LOST_MS;
    if (fresh) for (int i = 0; i < AXES; i++) count[i] = get32(st.b + 9 + 8 * i);

    if (mode != NONE && (!connected || (fresh && st.session != st_session)))
    {
        if (mode == PARKED || mode == RUNNING || mode == ENDING) fault(connected ? "the USB connection had to be opened again" : "no report from the card for 250 ms");
        go(NONE);
        *hal->position_lost = 1;
    }
    if (mode == NONE && fresh)
    {   /* found it. The position stays what it was, but after a new start it may not be true */
        st_session = st.session;
        for (int i = 0; i < AXES; i++) offset[i] = *hal->axis[i].fb - count[i] / hal->axis[i].scale;
        if (had_session) *hal->position_lost = 1;
        had_session = 1;
        stop_card();
        arm();
        go(ARMING);
    }
    int s = st.b[1];
    switch (mode)
    {
        case ARMING:
            if (fresh && mode_ms > 60 && s == ST_READY) go(SETTLE);
            else if (mode_ms > 500) { arm(); mode_ms = 0; }
            break;
        case SETTLE:        /* until the counters stand still */
            if (!fresh || mode_ms < 60) break;
            if (s == ST_ESTOP) { go(ARMING); break; }
            settled = settled && s == ST_READY && !memcmp(count, settle_count, sizeof(count)) ? settled + 1 : 1;
            memcpy(settle_count, count, sizeof(count));
            if (settled >= 3 && !*hal->enable) go(READY);
            break;
        case READY:
            if (s == ST_ESTOP) go(ARMING);
            break;
        case FAULT:
            if (mode_ms > 500 && !*hal->enable) go(SETTLE);
            break;
        case PARKED: case RUNNING: case ENDING:
            if (__atomic_load_n(&lost_frames, __ATOMIC_ACQUIRE) != lost_seen) fault("a USB message to the card failed");
            else if (fifo_full) fault("the USB thread doesn't keep up");
            else if (fresh && s == ST_ESTOP) fault("the card's e-stop input is on, or it stopped by itself");
            else if (mode == RUNNING)
            {
                if (fresh) locate(age / 5.0);
                if (misses > 4) fault("the card's step counters don't match what was sent");
                else if (fresh && mode_ms > 400 && s != ST_PROGRAM) fault("the card isn't following");
            }
            else if (mode == ENDING && fresh && s == ST_READY && mode_ms > 60)
            {
                if (memcmp(count, sent_pos[sent % SLICES], sizeof(count))) fault("the card stopped at another position than it was sent to");
                else go(PARKED);
            }
            else if (mode == ENDING && mode_ms > 3000) fault("the card didn't finish its queue");
            break;
        default: break;
    }
    int following = mode == PARKED || mode == RUNNING || mode == ENDING;
    if (!following && mode != NONE)
        for (int i = 0; i < AXES; i++) *hal->axis[i].fb = count[i] / hal->axis[i].scale + offset[i];
    *hal->connected = mode != NONE;
    *hal->ok = mode == READY || mode == SETTLE || following;
    *hal->ready = mode == READY || following;
    *hal->state = st_number ? s : -1;
    *hal->gap = __atomic_load_n(&gap_max, __ATOMIC_RELAXED);
    *hal->usb_errors = __atomic_load_n(&errors, __ATOMIC_RELAXED);
    for (int i = 0; i < IO_PINS; i++)
    {
        *hal->in[i] = connected && (st.b[42] >> i & 1);
        *hal->in_not[i] = !*hal->in[i];
    }
}

static void rnr_write(void *arg, long period)
{
    now++;
    for (int i = 0; i < AXES; i++) path[now % HIST][i] = *hal->axis[i].cmd;

    int following = mode == PARKED || mode == RUNNING || mode == ENDING;
    if (following && !*hal->enable)
    {   /* the card stops at once, without a ramp. If it was moving, steps may be lost */
        if (mode != PARKED && moving())
        {
            *hal->position_lost = 1;
            rtapi_print_msg(RTAPI_MSG_ERR, NAME ": stopped while moving. Check the position, home again\n");
        }
        stop_card();
        go(SETTLE);
        return;
    }
    if (mode == READY && *hal->enable)
    {
        memcpy(sent_pos[0], count, sizeof(count));
        sent = 0; done = 0; misses = 0; out_now = -1;
        lost_seen = __atomic_load_n(&lost_frames, __ATOMIC_ACQUIRE);
        cursor = now;
        *hal->position_lost = 0;
        go(PARKED);
    }
    if (mode != PARKED && mode != RUNNING && mode != ENDING) { *hal->queue_ms = 0; return; }

    int32_t to[AXES];
    int outputs = 0, duty = (int)lrint(fmin(fmax(*hal->pwm, 0), 1) * 1000);
    double slice = hal->slice_us / 1000.0;      /* what a slice really takes, ms */
    for (int i = 0; i < IO_PINS; i++) if (*hal->out[i]) outputs |= 1 << i;
    if (duty != pwm_now && (duty == 0 || now % 20 == 0)) { send_pwm(duty); pwm_now = duty; }
    for (int i = 0; i < AXES; i++) *hal->axis[i].fb = *hal->axis[i].cmd;

    if (mode == PARKED)
    {
        const int32_t *at = sent_pos[sent % SLICES];
        int same = 1;
        for (int i = 0; i < AXES; i++) { to[i] = target(i, now); if (to[i] != at[i]) same = 0; }
        if (same)
        {
            cursor = now;
            if (outputs != out_now) { send_short(OP_OUTPUTS, outputs); out_now = outputs; }
            *hal->queue_ms = 0;
            return;
        }
        /* a new run: first fill the queue with standing still, less what is waiting already */
        int32_t start[AXES];
        memcpy(start, at, sizeof(start));
        memcpy(sent_pos[0], start, sizeof(start));
        sent = 0; done = 0; misses = 0; dry = 0;
        double wait = hal->lead_ms - (now - cursor) * ms;
        for (; wait > 0; wait -= slice) add_slice(start, outputs);
        still = 0;
        go(RUNNING);
    }
    if (mode == RUNNING)
    {
        done += ms / slice;
        if (done >= sent)
        {
            done = sent;
            if (!dry && still == 0) ++*hal->underruns;
            dry = 1;
        }
        else dry = 0;
        double queue = (sent - done) * slice, trim = (queue - hal->lead_ms) * 0.0002;
        *hal->queue_ms = queue;
        if (trim > 0.01) trim = 0.01;
        if (trim < -0.01) trim = -0.01;
        double step = slice * (1 + trim) / ms;
        for (int tries = 0; cursor + step <= now && tries < 4; tries++)
        {
            cursor += step;
            for (int i = 0; i < AXES; i++) to[i] = target(i, cursor);
            add_slice(to, outputs);
            const int32_t *at = sent_pos[sent % SLICES];
            for (int i = 0; i < AXES; i++)
                if (abs(to[i] - at[i]) > MAX_STEPS) { fault("too fast for this card (100000 steps/s)"); return; }
        }
        out_now = outputs;
        if (still >= STILL_SLICES) { send_short(OP_END, outputs); go(ENDING); }
    }
}

/* ---------- start and stop ---------- */

static int make_pins(void)
{
    int r = 0;
#define PIN(type, dir, where, ...)   r |= hal_pin_##type##_newf(dir, &(where), comp_id, NAME "." __VA_ARGS__)
#define PARAM(type, where, ...)      r |= hal_param_##type##_newf(HAL_RW, &(where), comp_id, NAME "." __VA_ARGS__)
    for (int i = 0; i < AXES; i++)
    {
        PIN(float, HAL_IN, hal->axis[i].cmd, "%d.pos-cmd", i);
        PIN(float, HAL_OUT, hal->axis[i].fb, "%d.pos-fb", i);
        PARAM(float, hal->axis[i].scale, "%d.scale", i);
        hal->axis[i].scale = 320;
    }
    for (int i = 0; i < IO_PINS; i++)
    {
        PIN(bit, HAL_IN, hal->out[i], "out-%d", i + 1);
        PIN(bit, HAL_OUT, hal->in[i], "in-%d", i + 1);
        PIN(bit, HAL_OUT, hal->in_not[i], "in-%d-not", i + 1);
    }
    PIN(bit, HAL_IN, hal->enable, "enable");
    PIN(bit, HAL_OUT, hal->ready, "ready");
    PIN(bit, HAL_OUT, hal->ok, "ok");
    PIN(bit, HAL_OUT, hal->connected, "connected");
    PIN(bit, HAL_OUT, hal->position_lost, "position-lost");
    PIN(float, HAL_IN, hal->pwm, "pwm");
    PIN(float, HAL_OUT, hal->queue_ms, "queue-ms");
    PIN(s32, HAL_OUT, hal->state, "state");
    PIN(s32, HAL_OUT, hal->underruns, "underruns");
    PIN(s32, HAL_OUT, hal->usb_errors, "usb-errors");
    PIN(s32, HAL_OUT, hal->faults, "faults");
    PIN(s32, HAL_OUT, hal->gap, "report-gap-max-ms");
    PARAM(u32, hal->lead_ms, "lead-ms");
    PARAM(u32, hal->slice_us, "slice-us");
    PARAM(u32, hal->estop_input, "estop-input");
    PARAM(u32, hal->estop_active_low, "estop-active-low");
    PARAM(u32, hal->step_invert, "step-invert");
    PARAM(u32, hal->dir_invert, "dir-invert");
    hal->lead_ms = 100;
    hal->slice_us = 5020;
    return r;
}

int rtapi_app_main(void)
{
    comp_id = hal_init(NAME);
    if (comp_id < 0) return comp_id;
    hal = hal_malloc(sizeof(*hal));
    if (!hal) goto bad;
    memset(hal, 0, sizeof(*hal));
    if (make_pins() || hal_export_funct(NAME ".read", rnr_read, NULL, 1, 0, comp_id) ||
        hal_export_funct(NAME ".write", rnr_write, NULL, 1, 0, comp_id)) goto bad;
    wake = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (wake < 0) goto bad;

    pthread_attr_t a;
    struct sched_param p = {.sched_priority = priority};
    pthread_attr_init(&a);
    pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&a, SCHED_FIFO);
    pthread_attr_setschedparam(&a, &p);
    if (pthread_create(&usb_thread, &a, usb_main, NULL) && pthread_create(&usb_thread, NULL, usb_main, NULL)) goto bad;
    pthread_setname_np(usb_thread, "rnr-usb");
    thread_started = 1;
    hal_ready(comp_id);
    return 0;
bad:
    hal_exit(comp_id);
    return -1;
}

static void shut_down(void)
{
    if (!thread_started) return;
    if (mode != NONE) { stop_card(); send_short(OP_ESTOP, 0); }
    __atomic_store_n(&quit, 1, __ATOMIC_RELEASE);
    pthread_join(usb_thread, NULL);
    thread_started = 0;
}

void rtapi_app_exit(void)
{
    shut_down();
    hal_exit(comp_id);
}

/* LinuxCNC only calls rtapi_app_exit when the driver was loaded by its plain name. The card has no
   watchdog, so it must be told to stop in the other case too: when the program ends */
__attribute__((destructor)) static void program_ends(void) { shut_down(); }
