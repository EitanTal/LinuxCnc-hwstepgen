"""Talks to the motion card over USB. The frames are described in protocol/motion-card-protocol.h

Linux only, needs nothing but Python 3. Positions are in motor steps.
"""
import glob
import os
import select
import struct
import sys
import threading
import time

VERSION = 1
FRAME_MOTION, FRAME_CONFIG = 1, 2
STATES = ['UNCONFIGURED', 'IDLE', 'ARMING', 'RUNNING', 'UNDERRUN', 'STOPPING', 'FAULT']
FAULTS = ['NONE', 'DISCONNECTED', 'OVERSPEED', 'START_MISMATCH', 'BAD_CONFIG', 'INTERNAL']
ONE = 65536  # one step in position units

MOTION = struct.Struct('<BBH4iBBH8x')
CONFIG = struct.Struct('<BBH4I8BHH')
STATUS = struct.Struct('<BBH4iBBBBIBBH')
assert MOTION.size == CONFIG.size == STATUS.size == 32

DEFAULTS = dict(stop_decel=(128000, 128000, 128000, 1333), buffer_ms=20, grace_ms=5,
                disconnect_pulse_outputs=0, disconnect_pulse_10ms=0,
                step_high_us=20, step_low_us=20, dir_setup_us=20, dir_hold_us=20,
                max_rate=20000, pwm_hz=1000)


def signed(x):
    return (x + 2**31) % 2**32 - 2**31


class Status:
    def __init__(self, raw, when):
        f = STATUS.unpack(raw)
        self.when = when
        self.version, self.state_number, self.seq = f[0:3]
        self.position = f[3:7]
        (self.inputs, self.outputs, self.buffer_level, self.fault_number, self.uptime_ms,
         self.underrun_count, self.buffer_count, self.firmware) = f[7:]
        self.state = STATES[self.state_number] if self.state_number < len(STATES) else str(self.state_number)
        self.fault = FAULTS[self.fault_number] if self.fault_number < len(FAULTS) else str(self.fault_number)


def find_card():
    for d in sorted(glob.glob('/sys/class/hidraw/hidraw*')):
        try:
            with open(d + '/device/uevent') as f:
                if 'HID_ID=0003:00000483:0000575A' in f.read().upper():
                    return '/dev/' + os.path.basename(d)
        except OSError:
            pass
    sys.exit("Can't find the card. Is its USB cable plugged in?")


class Card:
    def __init__(self, path=None):
        if 'MOTION_CARD_FD' in os.environ:  # the simulated card
            self.path, self.fd = 'simulated card', int(os.environ['MOTION_CARD_FD'])
        else:
            self.path = path or find_card()
            try:
                self.fd = os.open(self.path, os.O_RDWR)
            except PermissionError:
                sys.exit(f'No permission to open {self.path}')
        self.seq = int(time.time() * 1000) & 0xffff
        self.sent = {}        # seq -> targets as sent
        self.sent_at = {}     # seq -> time
        self.log = []         # every status frame since the last clear_log()
        self.keep_log = True  # turn off for long runs
        self.longest_gap = 0  # ms between two frames that we sent, inside one run()
        self.status = None
        self.error = None
        self.outputs = 0
        self.pwm = 0
        self._stop = False
        self._new = threading.Condition()
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()
        self.wait_for(lambda s: True, 1, 'any status frame. Is the new firmware flashed?')
        if self.status.version != VERSION:
            sys.exit(f'The card speaks protocol version {self.status.version}, this script {VERSION}')

    def _read(self):
        first = True
        try:
            while not self._stop:
                if not select.select([self.fd], [], [], 0.1)[0]:
                    continue
                raw = os.read(self.fd, 64)
                if len(raw) != 32:
                    raise OSError(f'got {len(raw)} bytes')
                if first:   # may have been waiting in the card since before we opened it
                    first = False
                    continue
                with self._new:
                    self.status = Status(raw, time.monotonic())
                    if self.keep_log:
                        self.log.append(self.status)
                    self._new.notify_all()
        except OSError as e:
            self.error = e

    def close(self):
        self._stop = True
        self._thread.join()

    def clear_log(self):
        with self._new:
            self.log = []

    def wait_for(self, test, seconds, what):
        with self._new:
            if not self._new.wait_for(lambda: self.error or (self.status and test(self.status)), seconds):
                raise TimeoutError(f'Waited {seconds} s for {what}')
        if self.error:
            raise OSError(f'Lost the card: {self.error}')

    def _write(self, frame):
        if os.write(self.fd, b'\0' + frame) != 33:
            raise OSError('USB write failed')

    def configure(self, **changes):
        c = dict(DEFAULTS, **changes)
        self.seq = (self.seq + 1) & 0xffff
        self._write(CONFIG.pack(VERSION, FRAME_CONFIG, self.seq, *c['stop_decel'], c['buffer_ms'], c['grace_ms'],
                                c['disconnect_pulse_outputs'], c['disconnect_pulse_10ms'], c['step_high_us'],
                                c['step_low_us'], c['dir_setup_us'], c['dir_hold_us'], c['max_rate'], c['pwm_hz']))

    def run(self, ms, targets=None, enable=True, quiet=None):
        """Sends one motion frame per millisecond.

        targets(k): the four positions, in steps, k ms from now. None: stay where the card is.
        quiet(k):   True to not send this one, as if it went missing.
        """
        start = time.monotonic()
        here = [p / ONE for p in self.status.position]
        first = self.seq + 1
        k = 0
        last_sent = None
        while k < ms:
            now = time.monotonic()
            due = start + k / 1000
            if now < due:
                time.sleep(due - now)
            else:
                k = min(ms - 1, max(k, int((now - start) * 1000)))  # late: only the newest one counts
            self.seq = (first + k) & 0xffff
            if not (quiet and quiet(k)):
                t = [signed(round(x * ONE)) for x in (targets(k) if targets else here)]
                self.sent[self.seq] = t
                sent = self.sent_at[self.seq] = time.monotonic()
                if last_sent and not quiet:
                    self.longest_gap = max(self.longest_gap, (sent - last_sent) * 1000)
                last_sent = sent
                self._write(MOTION.pack(VERSION, FRAME_MOTION, self.seq, *t, int(enable), self.outputs, self.pwm))
            else:
                self.sent.pop(self.seq, None)
            if self.error:
                raise OSError(f'Lost the card: {self.error}')
            k += 1

    def switch_off(self):
        """Enable off, long enough to stop and to clear any fault"""
        for _ in range(100):
            self.run(20, enable=False)
            if self.status.state in ('IDLE', 'UNCONFIGURED'):
                return
        raise TimeoutError(f'Still {self.status.state} after 2 s of enable off')

    def here(self):
        return [p / ONE for p in self.status.position]
