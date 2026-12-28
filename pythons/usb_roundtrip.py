#!/usr/bin/env python3
"""USB round-trip test for the card. Safe with nothing (or anything) connected: the
firmware only answers, it doesn't move any pins.

  sudo python3 usb_roundtrip.py              10 seconds, one frame every 1ms
  sudo python3 usb_roundtrip.py --seconds 600

To run it without sudo, create /etc/udev/rules.d/99-motion-card.rules containing:
  SUBSYSTEM=="hidraw", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="575a", MODE="0666"
and replug the card.
"""
import argparse, glob, os, random, select, struct, sys, threading, time

HID_ID = 'HID_ID=0003:00000483:0000575A'
FRAME = 32
REPLY = struct.Struct('<7IBBH')   # S_LINK_TEST_REPLY in Core/Inc/usb-link.h


def find_device():
    for d in sorted(glob.glob('/sys/class/hidraw/hidraw*')):
        try:
            with open(d + '/device/uevent') as f:
                if HID_ID in f.read().upper():
                    return '/dev/' + os.path.basename(d)
        except OSError:
            pass
    sys.exit("Card not found. Check lsusb for 0483:575a. If it's listed there, replug it "
             "(usbtest.py detaches the driver this script needs).")


class Sender(threading.Thread):
    """Separate thread, because each write blocks until the frame is on the wire"""
    def __init__(self, fd, seconds, rate):
        super().__init__(daemon=True)
        self.fd, self.seconds, self.period = fd, seconds, 1.0 / rate
        self.sent = {}            # sequence -> (time, checksum)
        self.skipped = 0          # frames not sent because the previous write was still blocked
        self.elapsed = 0.0
        self.error = None

    def run(self):
        seq = self.first = random.getrandbits(32)
        start = due = time.monotonic()
        try:
            while due - start < self.seconds:
                now = time.monotonic()
                if now < due:
                    time.sleep(due - now)
                elif now - due > self.period:
                    late = int((now - due) / self.period)
                    self.skipped += late
                    due += late * self.period
                payload = os.urandom(FRAME - 4)
                self.sent[seq] = (time.monotonic(), sum(payload))
                os.write(self.fd, b'\0' + struct.pack('<I', seq) + payload)  # leading 0: HID report number
                seq = (seq + 1) & 0xFFFFFFFF
                due += self.period
        except OSError as e:
            self.error = e
        self.elapsed = time.monotonic() - start


def clock_error_ppm(points, hz):
    """Slope of card cycles against PC time (least squares), relative to the nominal clock"""
    n = len(points)
    mt = sum(t for t, _ in points) / n
    mc = sum(c for _, c in points) / n
    num = sum((t - mt) * (c - mc) for t, c in points)
    den = sum((t - mt) ** 2 for t, _ in points)
    return (num / den / hz - 1) * 1e6


def run(fd, seconds, rate):
    while select.select([fd], [], [], 0.05)[0]:   # throw away replies left from an earlier run
        os.read(fd, 64)
    tx = Sender(fd, seconds, rate)
    tx.start()

    rtt, points, corrupt, drops, last = {}, [], 0, [], None
    cycles_hi = cycles_prev = 0
    while True:
        alive = tx.is_alive()
        if not select.select([fd], [], [], 0.25)[0]:
            if alive:
                continue
            break
        data = os.read(fd, 64)
        now = time.monotonic()
        if len(data) != FRAME:
            corrupt += 1
            continue
        r = REPLY.unpack(data)
        if r[0] not in tx.sent:
            continue
        sent_at, checksum = tx.sent[r[0]]
        if checksum != r[1]:
            corrupt += 1
        rtt[r[0]] = (now - sent_at) * 1000
        if r[2] < cycles_prev:
            cycles_hi += 1 << 32
        cycles_prev = r[2]
        points.append((sent_at, cycles_hi + r[2]))
        drops.append(r[4])
        last = r

    if tx.error:
        print('USB write failed:', tx.error)
    if not rtt:
        sys.exit(f'Sent {len(tx.sent)} frames, no replies. Is the new firmware flashed?')

    ms = sorted(rtt.values())
    lost = len(tx.sent) - len(rtt)
    dropped = drops[-1] - drops[0]
    hz, locked = last[5], last[7]
    print(f'Frames:      {len(tx.sent)} sent, {lost} unanswered, {corrupt} corrupt, {dropped} dropped by the card')
    print(f'Rate:        {len(tx.sent) / tx.elapsed:.0f} per second (asked for {rate}, {tx.skipped} time slots skipped)')
    print(f'Round trip:  min {ms[0]:.2f}  median {ms[len(ms) // 2]:.2f}  99.9% {ms[int(len(ms) * .999)]:.2f}  max {ms[-1]:.2f} ms')
    print(f'Card:        CPU {hz / 1e6:g} MHz, last reply was ready after {last[6] / hz * 1e6:.0f} us')
    print(f'USB clock:   {"locked to the PC" if locked else "NOT LOCKED"}')
    if len(points) > 100:
        # arrival times are only known to about 1ms, so short runs give a rough figure
        print(f'Clock drift: card runs {clock_error_ppm(points, hz):+.0f} ppm against this PC '
              f'(+/-{1500 / tx.elapsed:.0f}, longer runs are more precise)')
    ok = not (tx.error or lost or corrupt or dropped) and locked
    print('RESULT:     ', 'OK' if ok else 'PROBLEM, see above')
    return ok


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=10)
    ap.add_argument('--rate', type=int, default=1000, help='frames per second')
    ap.add_argument('--device', help='for example /dev/hidraw3 (default: find it)')
    a = ap.parse_args()
    path = a.device or find_device()
    try:
        fd = os.open(path, os.O_RDWR)
    except PermissionError:
        sys.exit(f'No permission to open {path}. Use sudo, or see the udev rule at the top of this file.')
    print('Using', path)
    sys.exit(0 if run(fd, a.seconds, a.rate) else 1)
