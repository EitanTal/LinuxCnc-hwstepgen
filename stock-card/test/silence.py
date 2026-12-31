#!/usr/bin/env python3
"""Real stock card, nothing connected. Streams windows like a job does and waits for the card to go silent.
Does it go on running during the silence? Its position and its own ms counter afterwards tell."""
import os, select, struct, sys, time
fd = os.open('/dev/hidraw0', os.O_RDWR | os.O_NONBLOCK); seq = 0; slow = []; T = float(sys.argv[1]); t0 = time.monotonic()
def tx(op, data=b'', lng=False):
    global seq
    if op == 7: seq = 0
    b = bytes([3 if lng else 2, op, 0, seq & 255, seq >> 8 & 255]) + data; a = time.monotonic(); os.write(fd, b + bytes((27 if lng else 9) - len(b))); d = time.monotonic() - a; slow.append((round(a - t0, 2), op, round(d, 3))) if d > 0.05 else None; seq = seq + 1 & 0xffff
def parse(b): return dict(t=time.monotonic(), st=b[1], ack=b[3] | b[4] << 8, x=struct.unpack('<i', b[9:13])[0], ms=b[44] | b[45] << 8)
try:
    tx(7); tx(2); tx(9, bytes(16) + bytes([15]), True); tx(15, bytes(11) + bytes([100, 5]), True); time.sleep(0.2)
    while select.select([fd], [], [], 0)[0]: last = parse(os.read(fd, 64))
    print('state', last['st']); start = time.monotonic(); n = 0; found = 0; big = 0
    while time.monotonic() - t0 < T:
        if n < (time.monotonic() - start) / 0.005015 + 80:
            tx(4, bytes(4) + struct.pack('<4i', 10, 0, 0, 0), True); n += 1
        while select.select([fd], [], [], 0 if n < (time.monotonic() - start) / 0.005015 + 80 else 0.001)[0]:
            r = parse(os.read(fd, 64)); gap = max(r['t'] - last['t'], ((r['ms'] - last['ms']) & 65535) / 1000.0); big = max(big, gap)
            if gap > 0.15:
                found += 1; print('%.1f s: silent for %.3f s. Card clock ran %d ms, X ran %d steps = %.0f windows (expected %.0f), state %d, ack %d of %d' % (r['t'] - start, gap, (r['ms'] - last['ms']) & 65535, r['x'] - last['x'], (r['x'] - last['x']) / 10, gap / 0.005015, r['st'], r['ack'], seq - 1))
            last = r
    tx(6); time.sleep(0.5)
    while select.select([fd], [], [], 0)[0]: last = parse(os.read(fd, 64))
    print('silences', found, 'windows sent', n, 'steps', last['x'], 'of', 10 * n, 'state', last['st'], 'longest gap %.3f' % big)
except KeyboardInterrupt: print('interrupted at %.1f s, windows sent %d, last report %.1f s ago' % (time.monotonic() - t0, n, time.monotonic() - last['t']))
finally: print('sends that took over 50 ms (when, message, s):', slow[:12], len(slow)); tx(8); tx(1)
