#!/usr/bin/env python3
"""Tests motioncard.so inside LinuxCNC's own HAL, without the rest of LinuxCNC.

  test_driver.py           with the simulated card, everything
  test_driver.py moves     only part of it: moves, faults or refusals
  test_driver.py usb       the simulated card as a pretend USB device, for the driver's USB code. Uses sudo
                           (first: sudo modprobe vhci-hcd). 'usb moves' or 'usb faults' for one part
  test_driver.py real      with the real card. Its step, direction and output pins will switch!
  test_driver.py long 300 buffer-ms=8
                           the real card, moving back and forth for 300 seconds, with other settings
"""
import os
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, '..', 'build')
PART = sys.argv[1] if len(sys.argv) > 1 else 'all'
REAL = PART in ('real', 'long')
# loadrt only looks in LinuxCNC's own rtlib folder. We don't want to change that folder, so walk there from it
RTLIB = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(shutil.which('halcmd') or sys.exit('Run test.sh')))), 'rtlib')
DRIVER = os.path.join(os.path.relpath(os.path.realpath(BUILD), RTLIB), 'motioncard')
SCALE = [320, -320, 320, 1.11111111111]
IDLE, RUNNING, STOPPING, FAULT = 1, 3, 5, 6
failed = 0


def check(ok, text):
    global failed
    failed += not ok
    print(('   ok    ' if ok else '   FAIL  ') + text, flush=True)


class Sim:
    def __init__(self):
        self.path = os.path.join(tempfile.mkdtemp(prefix='simcard-'), 'card')
        self.p = subprocess.Popen([BUILD + '/simcard', self.path], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, universal_newlines=True, bufsize=1)

    def do(self, command):
        self.p.stdin.write(command + '\n')

    def pins(self):
        self.do('print')
        f = [int(x) for x in self.p.stdout.readline().split()]
        return dict(pulses=f[:4], shortest=f[4], outputs=f[5], pwm=f[6], state=f[7])

    def close(self):
        self.p.stdin.close()
        self.p.wait(5)


class UsbSim(Sim):
    """Plugged into Linux as a USB device"""
    def __init__(self):
        super().__init__()
        self.usb = subprocess.Popen(['sudo', 'python3', HERE + '/sim/usbcard.py', self.path],
                                    stdin=subprocess.PIPE, universal_newlines=True, bufsize=1)

    def usb_do(self, command):
        self.usb.stdin.write(command + '\n')

    def close(self):
        self.usb.stdin.close()
        self.usb.wait(5)
        super().close()


class Hal:
    """One run of the real-time system with the driver in it"""

    def __init__(self, sim, period=1000000, settings=()):
        self.log = tempfile.TemporaryFile('w+')
        self.halcmd = None
        subprocess.check_call(['realtime', 'start'], stdout=self.log, stderr=self.log)
        self.halcmd = subprocess.Popen(['stdbuf', '-oL', 'halcmd', '-s', '-k', '-f'], stdin=subprocess.PIPE,
                                       stdout=subprocess.PIPE, stderr=self.log, universal_newlines=True, bufsize=1)
        self.do('loadrt threads name1=servo-thread period1=%d' % period)
        self.do('loadrt %s %s' % (DRIVER, 'device=sim:' + sim.path if sim and not isinstance(sim, UsbSim) else ''))
        self.do('loadrt limit3 count=4', 'loadrt mux2 count=4', 'loadrt not count=2', 'loadrt flipflop count=1',
                'loadrt sampler depth=8000 cfg=ffffffffss')
        for i, s in enumerate(SCALE):
            self.do('setp motioncard.%d.scale %r' % (i, s),
                    'setp motioncard.%d.stop-accel %d' % (i, 1200 if i == 3 else 400),
                    'setp limit3.%d.maxv %d' % (i, 360 if i == 3 else 24),
                    'setp limit3.%d.maxa %d' % (i, 1200 if i == 3 else 400),
                    # like LinuxCNC: while the machine is off, the command follows the feedback
                    'net fb%d motioncard.%d.position-fb => mux2.%d.in0 sampler.0.pin.%d' % (i, i, i, 2 * i + 1),
                    'net goal%d mux2.%d.out => limit3.%d.in' % (i, i, i),
                    'net cmd%d limit3.%d.out => motioncard.%d.position-cmd sampler.0.pin.%d' % (i, i, i, 2 * i),
                    'net enabled mux2.%d.sel' % i, 'net disabled limit3.%d.load' % i)
        # like LinuxCNC: 'ready' going away switches the machine off, and only the user switches it on
        self.do('net ready motioncard.ready => not.0.in', 'net not-ready not.0.out => flipflop.0.reset',
                'net enabled flipflop.0.out => motioncard.enable not.1.in', 'net disabled not.1.out',
                'net state motioncard.state => sampler.0.pin.8', 'net level motioncard.buffer-level => sampler.0.pin.9',
                'setp motioncard.pwm-scale 24000')
        self.do(*settings)
        self.do(*['addf %s servo-thread' % f for f in
                  ['motioncard.read', 'not.0', 'flipflop.0', 'not.1'] +
                  ['mux2.%d' % i for i in range(4)] + ['limit3.%d' % i for i in range(4)] +
                  ['motioncard.write', 'sampler.0']])
        self.do('start')

    def do(self, *commands):
        for c in commands:
            self.halcmd.stdin.write(c + '\n')

    def get(self, pin):
        self.do('getp motioncard.' + pin)
        if not select.select([self.halcmd.stdout], [], [], 5)[0]:
            raise RuntimeError('halcmd does not answer')
        v = self.halcmd.stdout.readline().strip()
        return {'TRUE': True, 'FALSE': False}[v] if v in ('TRUE', 'FALSE') else float(v)

    def wait(self, pin, value, seconds=3):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.get(pin) == value:
                return True
            time.sleep(0.005)
        return False

    def fb(self):
        return [self.get('%d.position-fb' % i) for i in range(4)]

    def switch(self, on):
        if on:
            self.goal(self.fb())
            self.do('setp flipflop.0.set 1')
            time.sleep(0.02)
            self.do('setp flipflop.0.set 0')
            return self.wait('state', RUNNING, 0.5)
        self.do('unlinkp flipflop.0.reset', 'setp flipflop.0.reset 1')
        time.sleep(0.01)
        self.do('net not-ready flipflop.0.reset')
        return True

    def goal(self, position):
        for i, p in enumerate(position):
            self.do('setp mux2.%d.in1 %r' % (i, p))

    def arrive(self, position, seconds):
        self.goal(position)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.at(position):
                return True
            time.sleep(0.01)
        return False

    def at(self, position):
        """within a hundredth of a step"""
        return all(abs(a - b) * abs(s) < 0.01 for a, b, s in zip(self.fb(), position, SCALE))

    def record(self):
        f = tempfile.TemporaryFile('w+')
        return subprocess.Popen(['halsampler'], stdout=f), f

    def samples(self, recording):
        p, f = recording
        time.sleep(0.05)
        p.send_signal(signal.SIGINT)
        p.wait(5)
        f.seek(0)
        return [[float(x) for x in line.split()] for line in f if len(line.split()) == 10]

    def messages(self):
        self.log.flush()
        with open('/proc/self/fd/%d' % self.log.fileno()) as f:
            return f.read()

    def close(self):
        try:
            self.do('stop')
            time.sleep(0.005)
            # halcmd can't unload it, because of the path in its name
            self.unloaded = subprocess.call(['rtapi_app', 'unload', DRIVER], stdout=self.log, stderr=self.log) == 0
            self.do('unload all')
            self.halcmd.stdin.close()
            self.halcmd.wait(10)
        finally:
            subprocess.call(['realtime', 'stop'], stdout=self.log, stderr=self.log)


def path_error(samples):
    """How far, in steps, the card was from the nearest place it was told to be in the last 80 ms.
    Returns that, and the usual delay in ms"""
    worst, delays = 0, []
    for k in range(80, len(samples)):
        if samples[k][8] != RUNNING:
            continue
        fb = samples[k][1]
        d, back = min((abs(samples[k - b][0] - fb), b) for b in range(80))
        worst = max(worst, d * abs(SCALE[0]))
        if abs(samples[k][0] - samples[k - 1][0]) > 0.02:
            delays.append(back)
    delays.sort()
    return worst, delays[len(delays) // 2] if delays else -1


def expect_off(h, what):
    check(h.wait('ready', False, 1) and h.wait('enable', False, 1), what + ': the machine goes off')
    ok = h.wait('ready', True, 4)
    time.sleep(0.3)
    check(ok and not h.get('enable'), 'the driver recovers, but the machine stays off')


def test_start(h, sim):
    print('1. Starting')
    check(h.wait('ready', True, 5), 'finds the card, sends the settings, ready')
    check(h.fb() == [0, 0, 0, 0], 'position starts at 0')
    check(h.get('ok') and h.get('connected') and not h.get('position-lost'), 'ok and connected')
    check(h.switch(True), 'switches on')


def test_moves(h, sim):
    print('2. Moves')
    r = h.record()
    a = h.arrive([20, -10, 5, 180], 4)
    b = h.arrive([0, 0, 0, 0], 4)
    s = h.samples(r)
    check(a and b, 'X20 Y-10 Z5 A180 and back at full speed, arrived')
    worst, delay = path_error(s)
    # On real USB a few frames get skipped. The spec allows 0.013 mm for that, which is 4.2 steps
    check(len(s) > 1500 and worst < (0.01 if sim and not isinstance(sim, UsbSim) else 4.2), '%d positions on the way: worst %.5f step off, usually %d ms behind' % (len(s), worst, delay))
    h.arrive([20, -10, 5, 180], 4)
    if sim:
        time.sleep(0.05)
        p = sim.pins()
        check(p['pulses'] == [6400, 3200, 1600, 200], 'pulses on the pins: %s' % p['pulses'])
    for i in range(3):
        h.do('setp limit3.%d.maxv 58' % i)
    ok = h.arrive([240, 230, -230, 0], 9) and h.arrive([0, 0, 0, 0], 9)
    check(ok, '240 mm and back: past the point where the 32-bit position wraps')
    if sim:
        time.sleep(0.05)
        p = sim.pins()
        check(p['pulses'] == [0, 0, 0, 0] and p['shortest'] >= 13, 'pulses add up to 0, shortest time between two: %.1f us' % (p['shortest'] * 3.125))
    for i in range(3):
        h.do('setp limit3.%d.maxv 24' % i)
    check(h.get('underruns') == 0, 'no underruns')


def test_io(h, sim):
    print('3. Inputs and outputs')
    h.do('setp motioncard.out-1 1', 'setp motioncard.out-3 1', 'setp motioncard.pwm 12000')
    if sim:
        sim.do('inputs 5')
        time.sleep(0.1)
        p = sim.pins()
        check(p['outputs'] == 5 and abs(p['pwm'] - 32768) < 2, 'OUT1, OUT3 and half PWM reach the pins')
        check([h.get('in-%d' % i) for i in (1, 2, 3, 4)] == [True, False, True, False] and h.get('in-2-not'), 'inputs')
        h.do('setp motioncard.pwm 99999')
        time.sleep(0.05)
        top = sim.pins()['pwm']
        h.do('setp motioncard.pwm -5')
        time.sleep(0.05)
        check(top == 65535 and sim.pins()['pwm'] == 0, 'PWM is limited to 0 .. 100%')
    else:
        time.sleep(0.1)
        print('         inputs now: %s' % [int(h.get('in-%d' % i)) for i in (1, 2, 3, 4)])
    h.do('setp motioncard.out-1 0', 'setp motioncard.out-3 0', 'setp motioncard.pwm 0')


def test_off(h, sim):
    print('4. Switching off at full speed')
    h.goal([40, 20, 0, 0])
    time.sleep(0.6)
    h.do('setp motioncard.out-3 1')
    h.switch(False)
    check(h.wait('state', IDLE, 1), 'the card slows down and stands still')
    time.sleep(0.05)
    fb = h.fb()
    if sim:
        p = sim.pins()
        check(all(abs(a * s - n) <= 0.51 for a, s, n in zip(fb, SCALE, p['pulses'])), 'the position agrees with the pulses')
        check(p['outputs'] == 4, 'outputs keep working')
    h.do('setp motioncard.out-3 0')
    check(h.get('ok') and h.get('last-fault') == 0, 'not a fault')
    check(h.switch(True) and h.arrive([0, 0, 0, 0], 4), 'on again, and back to 0')


def test_gaps(h, sim):
    print('5. Frames that go missing')
    u = h.get('underruns')
    r = h.record()
    h.goal([40, 0, 0, 0])
    for _ in range(12):
        time.sleep(0.11)
        sim.do('deaf 16')
    ok = h.arrive([40, 0, 0, 0], 3)
    worst, _ = path_error(h.samples(r))
    check(ok and h.get('underruns') == u, '12 gaps of 16 ms while moving: arrived, no underruns')
    check(worst * 1000 / 320 < 13.5, 'worst %.1f um off the path (the spec allows 13)' % (worst * 1000 / 320))
    h.goal([0, 0, 0, 0])
    time.sleep(0.5)
    sim.do('deaf 22')     # 25 is the limit
    check(h.arrive([0, 0, 0, 0], 4) and h.get('underruns') == u + 1, 'a gap of 22 ms: one underrun, and it carries on')


def lost_and_back(h, sim, command, name, position_good):
    check(h.get('state') == RUNNING, 'running')
    h.goal([40, 20, 0, 0])
    time.sleep(0.6)
    r = h.record()
    sim.do(command)
    expect_off(h, name)
    s = h.samples(r)
    jump = max(abs(b[1] - a[1]) for a, b in zip(s, s[1:]))
    check(jump < 2.5, 'the shown position moves on by at most %.2f mm at once' % jump)
    check(h.get('position-lost') == (not position_good), 'position is %s' % ('still good' if position_good else 'reported as lost'))
    if position_good:
        p = sim.pins()['pulses']
        check(all(abs(a * k - n) <= 0.51 for a, k, n in zip(h.fb(), SCALE, p)), 'and it agrees with the pulses')
    check(h.switch(True) and h.arrive([0, 0, 0, 0], 4), 'switched on again: works')


def test_faults(h, sim):
    print('6. LinuxCNC to card is lost for 100 ms')
    lost_and_back(h, sim, 'deaf 100', 'DISCONNECTED', True)
    print('7. Card to LinuxCNC is lost for 100 ms')
    lost_and_back(h, sim, 'mute 100', 'no status', True)
    print('8. The card restarts, link stays')
    lost_and_back(h, sim, 'reboot', 'restart', False)
    print('9. Cable out for half a second')
    lost_and_back(h, sim, 'unplug 500', 'unplugged', False)
    text = h.messages()
    check('Zero the axes again' in text and 'DISCONNECTED' in text and 'no answer' in text, 'the messages say what happened')


def test_usb_errors(h, sim):
    print('10. USB errors')
    h.do('setp motioncard.status-gap-max 0')
    u = h.get('underruns')
    h.goal([40, 0, 0, 0])
    for _ in range(5):
        time.sleep(0.2)
        sim.usb_do('errors 3')
    ok = h.arrive([40, 0, 0, 0], 4)
    check(ok and h.get('underruns') == u and h.get('ok'), '5 times 3 errors in a row: carries on, longest time without status %d ms' % h.get('status-gap-max'))
    h.goal([0, 0, 0, 0])
    time.sleep(0.6)
    sim.usb_do('stuck 60')
    expect_off(h, 'USB takes nothing for 60 ms')
    last = [l for l in h.messages().splitlines() if 'longest pause' in l][-1]
    usb = int(last.split('USB ')[1].split()[0])
    check(20 <= usb <= 75, 'the message blames USB: ' + last.split('(')[1].split(')')[0])
    check(h.switch(True) and h.arrive([0, 0, 0, 0], 4), 'switched on again: works')
    sim.usb_do('errors 1000')
    expect_off(h, 'only errors for a second')
    check(h.switch(True) and h.arrive([5, 0, 0, 0], 4), 'opened again and works')


def test_freeze(h, sim):
    """Real card: stop the whole driver, as if the PC hung"""
    print('5. LinuxCNC hangs for 200 ms while moving')
    pid = int(subprocess.check_output(['pidof', 'rtapi_app']).split()[0])
    h.goal([40, 20, 0, 0])
    time.sleep(0.6)
    os.kill(pid, signal.SIGSTOP)
    time.sleep(0.2)
    os.kill(pid, signal.SIGCONT)
    expect_off(h, 'hang')
    check(h.get('last-fault') == 1 and not h.get('position-lost'), 'the card says DISCONNECTED, position still good')
    check(h.switch(True) and h.arrive([0, 0, 0, 0], 4), 'switched on again: works')


def test_long(h, sim, seconds=20):
    print('6. %d seconds of moving back and forth' % seconds)
    u, k = h.get('underruns'), h.get('frames-skipped')
    h.do('setp motioncard.status-gap-max 0')
    end = time.monotonic() + seconds
    ok, there = True, True
    while ok and time.monotonic() < end:
        ok = h.arrive([15, 15, 15, 90] if there else [0, 0, 0, 0], 4)
        there = not there
    ok = ok and h.arrive([0, 0, 0, 0], 4)
    check(ok, 'arrived every time')
    print('         underruns %d, frames replaced by a newer one %d, longest time without status %d ms' %
          (h.get('underruns') - u, h.get('frames-skipped') - k, h.get('status-gap-max')))


def test_close(h, sim):
    print('%d. Closing' % (10 if sim else 7))
    h.do('setp motioncard.out-1 1', 'setp motioncard.pwm 24000')
    time.sleep(0.1)
    if sim:
        before = sim.pins()
    h.close()
    check(h.unloaded, 'the driver unloads')
    if sim:
        p = sim.pins()
        check(before['outputs'] == 1 and p['outputs'] == 0 and p['pwm'] == 0, 'all outputs off')
        time.sleep(0.2)
        check(sim.pins()['state'] == IDLE, 'and the driver switched the card off properly, no fault')


def test_refusals():
    print('11. Things it must refuse')
    for name, command, period, settings, message in [
            ('another protocol version', 'version 2', 1000000, (), 'version 2, this driver 1'),
            ('a servo period of 2 ms', '', 2000000, (), 'must be 1000000'),
            ('a setting that is out of range', '', 1000000, ('setp motioncard.buffer-ms 51',), 'refused the settings'),
            ('a setting that does not fit', '', 1000000, ('setp motioncard.step-high-us 276',), 'refused the settings')]:
        sim = Sim()
        if command:
            sim.do(command)
        h = Hal(sim, period, settings)
        try:
            time.sleep(1)
            check(not h.get('ready') and not h.get('ok') and message in h.messages(), name)
        finally:
            h.close()
            sim.close()


def run(sim, tests, settings=()):
    h = Hal(sim, settings=settings)
    closed = False
    try:
        for test in tests:
            test(h, sim)
        closed = True
        test_close(h, sim)
    finally:
        if not closed:
            h.close()
        if failed or not closed:
            print('---- messages ----\n' + h.messages())
        if sim:
            sim.close()


def main():
    if subprocess.call(['pidof', 'rtapi_app', 'linuxcncsvr', 'milltask'], stdout=subprocess.DEVNULL) == 0:
        sys.exit('LinuxCNC is already running. Close it first.')
    if PART == 'real':
        run(None, [test_start, test_moves, test_io, test_off, test_freeze, test_long])
    if PART == 'usb':
        part = sys.argv[2] if len(sys.argv) > 2 else 'all'
        if part in ('all', 'moves'):
            run(UsbSim(), [test_start, test_moves, test_io, test_off])
        if part in ('all', 'faults'):
            # not test_gaps: the pretend device has delays of its own
            run(UsbSim(), [test_start, test_faults, test_usb_errors])
    if PART == 'long':
        run(None, [test_start, lambda h, sim: test_long(h, sim, int(sys.argv[2]))],
            ['setp motioncard.' + a.replace('=', ' ') for a in sys.argv[3:]])
    if PART in ('all', 'moves'):
        run(Sim(), [test_start, test_moves, test_io, test_off])
    if PART in ('all', 'faults'):
        run(Sim(), [test_start, test_gaps, test_faults])
    if PART in ('all', 'refusals'):
        test_refusals()
    print('All good' if not failed else '%d FAILED' % failed)
    sys.exit(failed > 0)


main()
