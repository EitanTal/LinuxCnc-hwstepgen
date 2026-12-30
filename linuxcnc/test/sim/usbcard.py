#!/usr/bin/env python3
"""Plugs the simulated card into this computer as a pretend USB device, to test the driver's real USB code.

  sudo modprobe vhci-hcd
  sudo python3 usbcard.py /path/to/simcard/socket

It looks like the real card: 0483:575a, one HID interface, interrupt endpoints 81 and 01, 32 bytes, every 1 ms.
Between Linux and this program it's the USB/IP protocol. Between this program and simcard, the same frames as always.

Commands on stdin:
  stuck N     frames to the card aren't accepted for N ms (LinuxCNC to card)
  errors N    the next N transfers of status frames fail with a USB error (-71)
  held N      no status frames for N ms
The end of stdin pulls the cable. It also goes when simcard goes, and comes back with it.
"""
import collections
import glob
import os
import select
import socket
import struct
import sys
import time

DEVICE = bytes([18, 1, 0, 2, 0, 0, 0, 64, 0x83, 0x04, 0x5A, 0x57, 0, 2, 1, 2, 3, 1])
REPORT = bytes([0x06, 0x00, 0xFF, 0x09, 0x01, 0xA1, 0x01, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x20,
                0x09, 0x01, 0x81, 0x02, 0x95, 0x20, 0x09, 0x01, 0x91, 0x02, 0xC0])
HID = bytes([9, 0x21, 0x11, 1, 0, 1, 0x22, len(REPORT), 0])
CONFIG = (bytes([9, 2, 41, 0, 1, 1, 0, 0xC0, 50]) + bytes([9, 4, 0, 0, 2, 3, 0, 0, 0]) + HID +
          bytes([7, 5, 0x81, 3, 32, 0, 1]) + bytes([7, 5, 0x01, 3, 32, 0, 1]))
STRINGS = {1: 'STMicroelectronics', 2: 'Simulated motion card', 3: 'SIM'}
EPIPE, EPROTO, ECONNRESET = 32, 71, 104


def control(setup):
    """The answer to a control transfer, or None to refuse it"""
    kind, request, value, _, length = struct.unpack('<BBHHH', setup)
    if request == 6 and kind in (0x80, 0x81):
        d = {1: DEVICE, 2: CONFIG, 0x21: HID, 0x22: REPORT}.get(value >> 8)
        if value >> 8 == 3:
            n = value & 255
            body = b'\x09\x04' if n == 0 else STRINGS.get(n, '').encode('utf-16-le')
            d = bytes([len(body) + 2, 3]) + body
        return None if d is None else d[:length]
    if kind & 0x80:
        return bytes(length)
    return b''                          # set configuration, set idle and so on


def attach():
    """A free port of the pretend USB controller. Returns our end of the connection"""
    ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
    base = glob.glob('/sys/devices/platform/vhci_hcd.0')
    if not base:
        sys.exit('First: sudo modprobe vhci-hcd')
    with open(base[0] + '/status') as f:
        for line in f:
            w = line.split()
            if w[0] == 'hs' and int(w[2]) == 4:         # 4 = free
                with open(base[0] + '/attach', 'w') as a:
                    a.write('%d %d %d %d' % (int(w[1]), theirs.fileno(), 0x10002, 2))      # 2 = full speed
                theirs.close()
                return ours
    sys.exit('No free port')


def session(card, commands):
    """From plugging in to pulling out. False when stdin has ended"""
    usb = attach()
    usb.setblocking(False)
    inbox, waiting, frames, out = b'', collections.OrderedDict(), collections.deque(maxlen=2), collections.deque()
    stuck = held = errors = 0
    next_out = 0

    def done(seq, status, data=b'', length=None):
        usb.setblocking(True)
        usb.sendall(struct.pack('>IIIII iiiii 8x', 3, seq, 0, 0, 0, status, len(data) if length is None else length, 0, 0, 0) + data)
        usb.setblocking(False)

    while True:
        now = time.monotonic()
        while out and now >= stuck and now >= next_out:     # one frame per ms, like the real bus
            seq, data = out.popleft()
            next_out = max(next_out + 0.001, now - 0.0005)
            try:
                card.send(b'\0' + data)
            except OSError:             # the cable is out
                usb.close()
                return True
            done(seq, 0, length=len(data))
        while waiting and now >= held and (errors or frames):
            seq, _ = waiting.popitem(last=False)
            if errors:
                errors -= 1
                done(seq, -EPROTO)
            else:
                done(seq, 0, frames.popleft())
        r, _, _ = select.select([usb, card, commands], [], [], 0.0003 if out or waiting else 0.05)
        if commands in r:
            line = commands.readline()
            if not line:
                usb.close()
                return False
            word, n = line.split()
            if word == 'stuck':
                stuck = time.monotonic() + int(n) / 1000
            elif word == 'held':
                held = time.monotonic() + int(n) / 1000
            elif word == 'errors':
                errors = int(n)
        if card in r:
            try:
                f = card.recv(64)
            except OSError:
                f = b''
            if not f:
                usb.close()
                return True
            frames.append(f)
        if usb in r:
            got = usb.recv(65536)
            if not got:
                return True
            inbox += got
            while len(inbox) >= 48:
                # for a cancel, 'target' is the transfer to cancel. Otherwise it's flags
                command, seq, _, is_in, ep, target, length = struct.unpack('>IIIII II', inbox[:28])
                size = 48 + (length if command == 1 and not is_in else 0)
                if len(inbox) < size:
                    break
                setup, data, inbox = inbox[40:48], inbox[48:size], inbox[size:]
                if command == 2:                            # cancel a transfer
                    found = waiting.pop(target, None) is not None
                    for o in [o for o in out if o[0] == target]:
                        out.remove(o)
                        found = True
                    usb.setblocking(True)
                    usb.sendall(struct.pack('>IIIII i 24x', 4, seq, 0, 0, 0, -ECONNRESET if found else 0))
                    usb.setblocking(False)
                    continue
                if ep == 0:
                    answer = control(setup)
                    done(seq, -EPIPE) if answer is None else done(seq, 0, answer if is_in else b'', None if is_in else length)
                elif is_in:
                    waiting[seq] = length
                else:
                    out.append((seq, data))


def main():
    while True:
        card = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        try:
            card.connect(sys.argv[1])
        except OSError:
            card.close()
            r, _, _ = select.select([sys.stdin], [], [], 0.05)
            if r and not sys.stdin.readline():
                return
            continue
        if not session(card, sys.stdin):
            return
        card.close()


main()
