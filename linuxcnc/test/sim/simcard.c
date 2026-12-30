/*
 * simcard.c : a simulated motion card. It runs the card's real motion.c and stepgen.c.
 *
 *   simcard /path/to/socket        then in HAL: loadrt motioncard device=sim:/path/to/socket
 *
 * Commands, one per line on stdin:
 *   deaf N      frames from the PC go missing for N ms
 *   mute N      no status frames for N ms
 *   reboot      restarts the card, the USB link stays
 *   unplug N    pulls the cable for N ms (which restarts the card too)
 *   version N   pretends to speak another protocol version
 *   inputs N    bit 0 = IN1 ...
 *   print       one line with what the pins have been doing
 */
#define _GNU_SOURCE
#include "motion.h"
#include "stepgen.h"
#include "board.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

static uint32_t tick, uptime;
static int plan_wanted, pin_dir[MC_AXES], pulses[MC_AXES];
static uint32_t last_pulse[MC_AXES], shortest[MC_AXES] = {~0u, ~0u, ~0u, ~0u};
static uint8_t inputs, outputs;
static uint16_t pwm;

void board_step_pin(int i, int high)
{
    if (!high) return;
    pulses[i] += pin_dir[i] ? -1 : 1;
    if (last_pulse[i] && tick - last_pulse[i] < shortest[i]) shortest[i] = tick - last_pulse[i];
    last_pulse[i] = tick;
}
void     board_dir_pin(int i, int negative) { pin_dir[i] = negative; }
uint8_t  board_inputs(void)               { return inputs; }
void     board_set_outputs(uint8_t bits)  { outputs = bits & 0xF; }
uint8_t  board_read_outputs(void)         { return outputs; }
uint32_t board_cycles(void)               { return tick * CYCLES_PER_TICK; }
void     board_request_plan(void)         { plan_wanted = 1; }
void     board_set_pwm_hz(uint32_t hz)    { pwm = 0; }
void     board_set_pwm(uint16_t duty)     { pwm = duty; }
uint32_t board_uptime_ms(void)            { return uptime; }

static int64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000000LL + t.tv_nsec;
}

int main(int argc, char **argv)
{
    int client = argc > 2 ? atoi(argv[2]) : -1;     /* after a reboot: the link we already had */
    int absent = argc > 3 ? atoi(argv[3]) : 0;      /* and how long the cable stays out */
    int deaf = 0, mute = 0, version = MC_VERSION, listener;
    uint32_t sent = 0;
    char in[256];
    size_t in_len = 0;

    if (argc < 2) return 1;
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (absent) usleep(absent * 1000);

    struct sockaddr_un a = {.sun_family = AF_UNIX};
    snprintf(a.sun_path, sizeof(a.sun_path), "%s", argv[1]);
    unlink(a.sun_path);
    listener = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (listener < 0 || bind(listener, (struct sockaddr *)&a, sizeof(a)) || listen(listener, 1)) { perror("socket"); return 1; }
    fcntl(0, F_SETFL, O_NONBLOCK);
    motion_init();

    int64_t due = now_ns();
    for (;;)
    {
        due += 1000000;
        int64_t wait = due - now_ns();
        if (wait > 0) { struct timespec t = {0, wait}; nanosleep(&t, NULL); }
        uptime++;

        if (client < 0) client = accept4(listener, NULL, NULL, SOCK_NONBLOCK);
        if (client >= 0)
        {
            uint8_t raw[64];
            ssize_t n;
            while ((n = recv(client, raw, sizeof(raw), 0)) > 0)
                if (!deaf && n == 1 + MC_FRAME_SIZE && raw[0] == 0) motion_frame_received(raw + 1);
            if (n == 0) { close(client); client = -1; }
        }
        if (deaf) deaf--;

        for (int i = 0; i < TICKS_PER_SLOT; i++)
        {
            tick++;
            stepgen_tick();
            if (plan_wanted) { plan_wanted = 0; motion_plan(); }
        }

        mc_card_frame_t f;
        uint32_t number = motion_get_status(&f);
        f.status.version = version;
        if (mute) mute--;
        else if (client >= 0 && number != sent) send(client, f.raw, sizeof(f.raw), MSG_NOSIGNAL);
        sent = number;

        ssize_t got = read(0, in + in_len, sizeof(in) - 1 - in_len);
        if (got == 0) return 0;                     /* the test has gone */
        if (got > 0) in_len += got;
        in[in_len] = 0;
        char *end = strchr(in, '\n');
        if (!end) continue;
        *end = 0;
        int v = 0;
        char word[32] = "";
        sscanf(in, "%31s %d", word, &v);
        if      (!strcmp(word, "deaf"))    deaf = v;
        else if (!strcmp(word, "mute"))    mute = v;
        else if (!strcmp(word, "version")) version = v;
        else if (!strcmp(word, "inputs"))  inputs = v;
        else if (!strcmp(word, "print"))
            printf("%d %d %d %d %u %u %d %d\n", pulses[0], pulses[1], pulses[2], pulses[3],
                   shortest[0], outputs, pwm, f.status.state);
        else if (!strcmp(word, "reboot") || !strcmp(word, "unplug"))
        {
            char fd[16], ms[16];
            if (word[0] == 'u' && client >= 0) { close(client); client = -1; }
            unlink(argv[1]);
            snprintf(fd, sizeof(fd), "%d", client);
            snprintf(ms, sizeof(ms), "%d", v);
            execl("/proc/self/exe", argv[0], argv[1], fd, ms, NULL);
            perror("exec");
            return 1;
        }
        in_len -= end + 1 - in;
        memmove(in, end + 1, in_len);
    }
}
