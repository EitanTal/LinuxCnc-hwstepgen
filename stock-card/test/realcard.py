#!/usr/bin/env python3
"""First tests with a REAL stock card, nothing connected to its motor side. Always ends with a stop."""
import os, select, struct, sys, time
fd = os.open(sys.argv[1], os.O_RDWR | os.O_NONBLOCK); seq = 0; last = None; t0 = time.monotonic(); log = []
def rd(t):
    global last
    end = time.monotonic() + t
    while True:
        left = end - time.monotonic()
        if left <= 0: return
        if select.select([fd], [], [], left)[0]:
            b = os.read(fd, 64); last = dict(t=time.monotonic(), st=b[1], fl=b[2], ack=b[3] | b[4] << 8, x=struct.unpack('<i', b[9:13])[0], pos=struct.unpack('<iiiiiiii', b[9:41])[::2], out=b[41], inp=b[42] | b[43] << 8); log.append(last)
def tx(op, data=b'', long=False):
    global seq
    if op == 7: seq = 0
    n = 26 if long else 8
    b = bytes([3 if long else 2, op, 0, seq & 255, seq >> 8 & 255]) + data; b += bytes(n + 1 - len(b)); os.write(fd, b); seq = seq + 1 & 0xffff
def show(what): print('%-34s state %d flags 0x%02x ack %d (sent %d) pos %s inputs 0x%04x' % (what, last['st'], last['fl'], last['ack'], seq - 1, last['pos'], last['inp']))
def slices(n, x, gap):
    for _ in range(n): tx(4, bytes(4) + struct.pack('<4i', x, 0, 0, 0), True); rd(gap)
def until(st, t):
    end = time.monotonic() + t
    while time.monotonic() < end and last['st'] != st: rd(0.03)
    return last['st'] == st
try:
    rd(0.2); show('before')
    tx(7); tx(2); tx(9, struct.pack('<4i', 0, 0, 0, 0) + bytes([15]), True); tx(15, bytes(11) + bytes([100, 5]), True); rd(0.3); show('1. armed')
    tx(1); rd(0.2); show('   disarmed')
    tx(7); tx(2); tx(9, struct.pack('<4i', 0, 0, 0, 0) + bytes([15]), True); tx(15, bytes(11) + bytes([100, 5]), True); rd(0.3); show('   armed again')
    if last['st'] != 1: raise SystemExit('not armed, no steps sent')
    slices(100, 10, 0.0045); show('2. while running'); tx(6); print('   finished', until(1, 3)); rd(0.15); show('   1000 steps asked')
    slices(100, -10, 0.0045); tx(6); print('   finished', until(1, 3)); rd(0.15); show('   and 1000 back')
    for n in (100, 200, 400):
        start = last['x']; log.clear(); a = time.monotonic(); slices(n, 10, 0.001); b = time.monotonic(); rd(0.06); show('3. %d windows in %.0f ms' % (n, (b - a) * 1000)); tx(6); ok = until(1, n * 0.006 + 2); rd(0.15)
        m = [l for l in log if l['st'] in (6, 7) and start < l['x'] < start + 10 * n]
        per = (m[-1]['t'] - m[0]['t']) * 1000 / ((m[-1]['x'] - m[0]['x']) / 10) if len(m) > 2 else 0
        show('   finished %s, %.3f ms each, got %d of %d' % (ok, per, last['x'] - start, 10 * n))
finally:
    tx(8); tx(1); rd(0.2); show('stopped')
