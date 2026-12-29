#!/usr/bin/env python3
"""Tests the motion card's step generator over USB. In VSCode: Terminal > Run Task > Test USB link.

The step, direction and output pins really switch, so the card must not be connected to the
machine. After the tests it can keep making signals to look at with a scope (--scope: only that).
"""
import argparse
import gc
import math
import sys
import time

from motion_card import Card, ONE, signed

results = []


def check(ok, text):
    results.append(ok)
    print(('   ok    ' if ok else '   FAIL  ') + text)
    return ok


def worst_path_error(card):
    """Compares every reported position with the target that was sent for that moment. In steps"""
    worst, compared, before = 0, 0, 0
    for s in card.log:
        before = before + 1 if s.state == 'RUNNING' else 0
        if before > 3 and s.seq in card.sent:
            compared += 1
            worst = max(worst, *(abs(signed(p - t)) for p, t in zip(s.position, card.sent[s.seq])))
    return worst / ONE, compared


def trapezoid(distance, speed, accel):
    """Position after k ms, for a move that starts and ends standing still. Also returns its length in ms"""
    d = abs(distance)
    ramp = min(speed / accel, math.sqrt(d / accel))
    top = ramp * accel
    cruise = (d - top * ramp) / top
    total = 2 * ramp + cruise

    def at(k):
        t = min(k / 1000, total)
        if t < ramp:
            x = accel * t * t / 2
        elif t < ramp + cruise:
            x = top * ramp / 2 + top * (t - ramp)
        else:
            x = d - accel * (total - t) ** 2 / 2
        return math.copysign(x, distance)
    return at, math.ceil(total * 1000) + 1


def enable(card):
    card.switch_off()
    base = card.here()
    for _ in range(10):
        card.run(20, lambda k: base)
        if card.status.state == 'RUNNING':
            break
    else:
        raise RuntimeError(f'Card is {card.status.state} ({card.status.fault}) after switching on')
    return base


def move(card, base, distances, speeds, accels, quiet=None):
    """Moves all axes, waits for them to arrive, returns the new position"""
    parts = [trapezoid(d, v, a) if d else (lambda k: 0.0, 0) for d, v, a in zip(distances, speeds, accels)]
    length = max(ms for _, ms in parts)
    card.run(length + 60, lambda k: [b + at(k) for b, (at, _) in zip(base, parts)],
             quiet=(lambda k: k < length and quiet(k)) if quiet else None)
    return [b + d for b, d in zip(base, distances)]


def arrived(card, target):
    return max(abs(signed(p - signed(round(t * ONE)))) for p, t in zip(card.status.position, target)) <= 2


FAST = (7680, 7680, 7680, 400)          # steps/s: 24 mm/s, and 360 deg/s on A
ACCEL = (128000, 128000, 128000, 1333)  # steps/s^2


def test_link(card):
    print('1. USB link, 3 seconds')
    card.switch_off()
    card.clear_log()
    first = card.seq
    card.run(3000, enable=False)
    seen = {}
    for s in card.log:
        seen.setdefault(s.seq, s.when)
    trips = sorted((seen[q] - t) * 1000 for q, t in card.sent_at.items()
                   if q in seen and 0 < ((q - first) & 0xffff) <= 3000)
    check(len(card.log) > 2900, f'{len(card.log)} status frames in 3 seconds')
    check(len(trips) > 2500, f'round trip: median {trips[len(trips) // 2]:.2f}, max {trips[-1]:.2f} ms')


def test_moves(card):
    print('2. Counting steps')
    base = start = enable(card)
    u = card.status.underrun_count
    card.clear_log()
    pos = move(card, base, (6400, -3200, 1600, 400), FAST, ACCEL)
    check(arrived(card, pos), 'X +6400, Y -3200, Z +1600, A +400 steps at full speed: all arrived exactly')
    pos = move(card, pos, (-6400.5, 3200.25, -1600, -400), FAST, ACCEL)
    check(arrived(card, pos), 'and back, with half and quarter steps')
    for i in range(20):
        pos = move(card, pos, [(37, -91, 13, 5)[a] * (-1) ** i for a in range(4)], FAST, ACCEL)
    check(arrived(card, pos), '20 short moves back and forth')
    pos = move(card, pos, [s - p for s, p in zip(start, pos)], FAST, ACCEL)
    check(arrived(card, start), 'back at the start')
    worst, n = worst_path_error(card)
    check(n > 2000 and worst < 0.001, f'{n} positions on the way compared with what was asked: worst {worst:.5f} step off')
    levels = [s.buffer_level for s in card.log if s.state == 'RUNNING']
    check(card.status.underrun_count == u, f'no underruns, buffer level between {min(levels)} and {max(levels)} ms')


def test_missing(card):
    print('3. Frames that go missing')
    base = enable(card)
    u = card.status.underrun_count
    card.clear_log()
    pos = move(card, base, (6400, 3200, 0, 100), FAST, ACCEL, quiet=lambda k: k % 3 != 0)
    worst, n = worst_path_error(card)
    check(arrived(card, pos) and worst < 0.001, f'2 of every 3 missing: arrived exactly, worst {worst:.5f} step off')
    card.clear_log()
    pos = move(card, pos, (-6400, -3200, 0, -100), FAST, ACCEL, quiet=lambda k: k % 200 >= 188)
    low = min(s.buffer_level for s in card.log if s.state == 'RUNNING')
    check(arrived(card, pos), f'12 ms gaps: arrived exactly, buffer went down to {low} ms')
    check(card.status.underrun_count == u, 'no underruns')


def test_underrun(card):
    print('4. Underrun')
    card.switch_off()
    card.configure(grace_ms=10)
    base = enable(card)
    u = card.status.underrun_count
    card.clear_log()
    pos = move(card, base, (5000, 0, 0, 0), FAST, ACCEL, quiet=lambda k: 200 <= k < 225)
    check('UNDERRUN' in [s.state for s in card.log], '25 ms without frames at full speed: UNDERRUN, it coasts')
    check(card.status.state == 'RUNNING' and (card.status.underrun_count - u) & 255 == 1, 'recovers by itself, counted once')
    check(arrived(card, pos), 'and still arrives exactly')


def test_disconnect(card):
    print('5. LinuxCNC goes quiet')
    card.switch_off()
    card.configure(disconnect_pulse_outputs=0b0100, disconnect_pulse_10ms=20)
    base = enable(card)
    card.outputs, card.pwm = 0b0001, 16384
    at, _ = trapezoid(1e6, FAST[0], ACCEL[0])
    card.run(300, lambda k: [base[0] + at(k), base[1] - at(k) / 2, base[2], base[3]])
    last = base[0] + at(299)
    check(card.status.outputs == 0b0001, 'OUT1 is on')
    card.clear_log()
    quiet_from = time.monotonic()
    time.sleep(0.6)
    states = [s.state for s in card.log]
    s = card.status
    check(s.state == 'FAULT' and s.fault == 'DISCONNECTED', f'ends in {s.state}, {s.fault}')
    stopping = [x for x in card.log if x.state == 'STOPPING']
    if stopping:
        standing = next((x.when for x in card.log if x.state == 'FAULT'), quiet_from)
        check(20 <= (stopping[0].when - quiet_from) * 1000 <= 32,
              f'starts to stop after {(stopping[0].when - quiet_from) * 1000:.0f} ms, stands still after {(standing - quiet_from) * 1000:.0f} ms')
        check(not any(x.outputs & 1 for x in stopping[1:]), 'OUT1 goes off when it starts to stop')
    else:
        check(False, 'never saw STOPPING')
    past = signed(s.position[0] - signed(round(last * ONE))) / ONE
    check(230 < past < 310, f'went {past:.0f} steps past the last target (expected about 270)')
    x, y = (signed(s.position[i] - round(base[i] * ONE)) for i in (0, 1))
    check(abs(x + 2 * y) / ONE < 0.1, 'X and Y stayed on their line while stopping')
    pulse = sum(1 for x in card.log if x.outputs & 4)
    check(180 <= pulse <= 205, f'OUT3 pulse by itself afterwards: {pulse} ms (asked for 200)')
    here = card.here()
    card.run(100, lambda k: here)
    check(card.status.state == 'FAULT' and card.status.outputs == 0, 'does not restart by itself, outputs stay off')
    card.outputs, card.pwm = 0, 0
    card.switch_off()
    check(card.status.state == 'IDLE', 'enable off clears it')
    check(card.here() == here, 'and the position is still known')


def test_off(card):
    print('6. Switching off at full speed')
    card.configure()
    base = enable(card)
    at, _ = trapezoid(1e6, FAST[0], ACCEL[0])
    card.run(300, lambda k: [base[0] + at(k)] + base[1:])
    card.clear_log()
    off_at = time.monotonic()
    before = card.here()[0]
    card.outputs = 0b0100
    card.run(150, enable=False)
    stopped = next((s for s in card.log if s.state == 'IDLE'), None)
    check(stopped is not None and card.status.fault == 'NONE', 'ends in IDLE, no fault')
    if stopped:
        ms = (stopped.when - off_at) * 1000
        check(55 <= ms <= 75, f'stood still after {ms:.0f} ms and {signed(stopped.position[0] - round(before * ONE)) / ONE:.0f} steps')
    check(any(s.state == 'STOPPING' and s.outputs == 0b0100 for s in card.log), 'OUT3 works while it is stopping')
    card.outputs = 0
    card.run(20, enable=False)


def test_refusals(card):
    print('7. Things it must refuse')
    card.switch_off()
    card.configure(stop_decel=(0, 1, 1, 1))
    card.run(10, enable=False)
    check(card.status.fault == 'BAD_CONFIG', 'a bad setting')
    card.configure()
    card.switch_off()
    base = card.here()
    card.run(60, lambda k: [base[0] + 3] + base[1:])
    check(card.status.state == 'FAULT' and card.status.fault == 'START_MISMATCH' and card.here() == base,
          'starting 3 steps away from where it is')
    base = enable(card)
    card.run(60, lambda k: [base[0] + 5000] + base[1:])
    check(card.status.state == 'FAULT' and card.status.fault == 'OVERSPEED' and card.here() == base,
          'a jump of 5000 steps in 1 ms')
    card.switch_off()


def scope(card):
    print("""
Signals for the scope. Ctrl+C stops them. Ground is the SWD header's GND.
              step        dir         speed
   X          pin 27      pin 26      5000 steps/s
   Y          pin 25      pin 24      1000 steps/s
   Z          pin 23      pin 22      1000 steps/s
   A          pin 21      pin 17       100 steps/s
   Every axis turns around every half second.
   Step pulses should be high for 21.9 us. After a direction change, the next step comes 21.9 us later.

   Spindle PWM  pin 41    1 kHz, high for 250 us
   OUT1..OUT4   pins 37 to 40, on one after the other, 1 second each
""")
    card.keep_log = False   # this can run for hours
    card.clear_log()
    card.switch_off()
    card.configure()
    base = enable(card)
    card.pwm = 16384
    card.longest_gap = 0
    speeds = (5000, 1000, 1000, 100)

    def targets(k):
        t = k % 1000
        up = min(t, 1000 - t) / 1000
        return [b + v * up for b, v in zip(base, speeds)]
    try:
        n = 0
        while True:
            card.outputs = 1 << (n % 4)
            card.run(1000, targets)
            s = card.status
            if s.state not in ('RUNNING', 'UNDERRUN'):
                print(f'{time.strftime("%H:%M:%S")}  The card stopped: {s.state}, {s.fault}. '
                      f'Longest time this PC sent nothing: {card.longest_gap:.0f} ms')
                if s.fault != 'DISCONNECTED':
                    sys.exit(1)
                print('          Starting the signals again')
                card.longest_gap = 0
                base = enable(card)
            n += 1
    except KeyboardInterrupt:
        print()
    finally:
        card.outputs, card.pwm = 0, 0
        card.switch_off()
        print(f'Signals are off. Longest time this PC sent nothing: {card.longest_gap:.0f} ms')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scope', action='store_true', help='only make signals for the scope')
    ap.add_argument('--yes', action='store_true', help="don't ask questions")
    ap.add_argument('--device', help='for example /dev/hidraw3 (default: find it)')
    a = ap.parse_args()

    if not a.yes:
        print('This switches the step, direction and output pins.')
        if input('Is the card disconnected from the control box and motors? (y/n) ').strip().lower() not in ('y', 'yes'):
            sys.exit('Disconnect it first, then run this again.')
    # Python's garbage collector stops everything while it works, and the card needs a frame every
    # millisecond. Nothing here needs it.
    gc.disable()
    card = Card(a.device)
    s = card.status
    print(f'\nUsing {card.path}. Firmware build {s.firmware}, protocol version {s.version}, up for {s.uptime_ms / 1000:.0f} s')
    print(f'State {s.state}. Inputs that are on: '
          + (', '.join(f'IN{i + 1}' for i in range(4) if s.inputs >> i & 1) or 'none') + '\n')
    if a.scope:
        scope(card)
        return
    try:
        card.switch_off()
        card.configure()
        for test in (test_link, test_moves, test_missing, test_underrun, test_disconnect, test_off, test_refusals):
            test(card)
    except (RuntimeError, TimeoutError, OSError) as e:
        check(False, f'gave up: {e}')
    finally:
        if not card.error:
            card.outputs, card.pwm = 0, 0
            card.switch_off()
    good = all(results)
    print(f'\nRESULT: {"ALL OK" if good else "PROBLEM, see FAIL above"} ({sum(results)} of {len(results)})')
    if good and not a.yes and input('\nMake signals for the scope now? (y/n) ').strip().lower() in ('y', 'yes'):
        scope(card)
    card.close()
    sys.exit(0 if good else 1)


if __name__ == '__main__':
    main()
