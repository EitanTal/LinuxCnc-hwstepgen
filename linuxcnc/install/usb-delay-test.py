#!/usr/bin/env python3
"""Measures the delays between LinuxCNC's real-time system and the motion card.

  python3 usb-delay-test.py [seconds]     normally 600

The card is told to stand still the whole time: no steps, all outputs off.
Uses LinuxCNC's real-time system and the real driver, but not the rest of LinuxCNC.
"""
import collections
import datetime
import os
import subprocess
import sys
import time

BUFFER, GRACE = 20, 5
RESULT = os.path.expanduser('~/claude-mill-usb-test.txt')
DROPBOX = 'dropbox:/Apps/GCode sender/claude-mill-results'
RUNNING = 3
lines = []


def say(text=''):
    print(text, flush=True)
    lines.append(text)


def read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return '?'


def halcmd(*a):
    return subprocess.run(['halcmd', '-s'] + list(a), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          universal_newlines=True).stdout.strip()


def until(test, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if test():
            return True
        time.sleep(0.05)
    return False


def threads():
    """The real-time priority of every thread in LinuxCNC's real-time process"""
    out = []
    for pid in subprocess.run(['pidof', 'rtapi_app'], stdout=subprocess.PIPE, universal_newlines=True).stdout.split():
        for t in os.listdir('/proc/%s/task' % pid):
            try:
                if os.sched_getscheduler(int(t)) in (os.SCHED_FIFO, os.SCHED_RR):
                    out.append(os.sched_getparam(int(t)).sched_priority)
            except OSError:
                pass
    return sorted(out, reverse=True)


def measure(seconds, log):
    load = os.environ.get('MOTIONCARD_LOAD', 'loadrt motioncard')
    hal = subprocess.Popen(['halrun', '-s'], stdin=subprocess.PIPE, stdout=log, stderr=log, universal_newlines=True)
    sampler = None

    def do(*commands):
        for c in commands:
            hal.stdin.write(c + '\n')
        hal.stdin.flush()

    try:
        do('loadrt threads name1=servo-thread period1=1000000', load, 'loadrt sampler depth=16000 cfg=ssss',
           'net a motioncard.status-gap sampler.0.pin.0', 'net b motioncard.buffer-level sampler.0.pin.1',
           'net c motioncard.state sampler.0.pin.2', 'net d motioncard.frames-skipped sampler.0.pin.3',
           'setp motioncard.buffer-ms %d' % BUFFER, 'setp motioncard.grace-ms %d' % GRACE,
           'addf motioncard.read servo-thread', 'addf motioncard.write servo-thread', 'addf sampler.0 servo-thread', 'start')
        if not until(lambda: halcmd('getp', 'motioncard.ready') == 'TRUE', 10):
            say('PROBLEM: the card is not ready. Is its USB cable plugged in?')
            return False
        do('setp motioncard.enable 1')
        if not until(lambda: halcmd('getp', 'motioncard.state') == str(RUNNING), 2):
            say('PROBLEM: the card did not start following.')
            return False
        rt = threads()
        say('Real-time priorities: %s' % (', '.join(map(str, rt)) or 'NONE'))
        if len(rt) < 3:
            say('NOTE: LinuxCNC and both USB threads should have one. This makes the result worse.')
        halcmd('setp', 'motioncard.read.tmax', '0')
        halcmd('setp', 'motioncard.write.tmax', '0')

        say('Measuring for %d seconds. Use the Pi meanwhile: move windows, open files.' % seconds)
        # its own process, so that a slow screen can't hold it up
        data = '/tmp/claude-mill-usb-%d.txt' % os.getpid()
        with open(data, 'w') as f:
            sampler = subprocess.Popen(['halsampler'], stdout=f, stderr=log)
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                time.sleep(min(10, max(0.1, end - time.monotonic())))
                print('  %3d seconds to go ' % max(0, end - time.monotonic()), end='\r', flush=True)
                if halcmd('getp', 'motioncard.enable') and halcmd('getp', 'motioncard.state') != str(RUNNING):
                    time.sleep(0.2)
                    break
            print(' ' * 30, end='\r')
            sampler.terminate()
            sampler.wait()
        last_fault = halcmd('getp', 'motioncard.last-fault')
        underruns = halcmd('getp', 'motioncard.underruns')
        errors = halcmd('getp', 'motioncard.usb-errors')
        pauses = [int(halcmd('getp', 'motioncard.%s-pause-max-us' % w) or 0) / 1000 for w in ('servo', 'sending', 'usb')]
        cost = [halcmd('getp', 'motioncard.%s.tmax' % f) for f in ('read', 'write')]
        report(data, last_fault, underruns, cost, seconds)
        say('LONGEST PAUSES     LinuxCNC %.1f ms, sending %.1f ms, USB %.1f ms. USB errors: %s' % (*pauses, errors))
        log.flush()
        for line in read(log.name).splitlines():
            if 'motioncard' in line:
                say('  ' + line)
        kernel = subprocess.run('dmesg | grep -iE "usb|xhci|thrott|voltage" | tail -8', shell=True, stdout=subprocess.PIPE,
                                stderr=subprocess.DEVNULL, universal_newlines=True).stdout
        say('Last USB messages from Linux:\n' + (kernel or '  none, or not allowed to look'))
        os.remove(data)
        return True
    finally:
        if sampler and sampler.poll() is None:
            sampler.kill()
        try:
            do('setp motioncard.enable 0')
            time.sleep(0.2)
            hal.stdin.close()
            hal.wait(15)
        except (OSError, subprocess.TimeoutExpired):
            subprocess.call(['halrun', '-U'], stdout=log, stderr=log)


def report(path, last_fault, underruns, cost, wanted):
    gaps, levels = collections.Counter(), collections.Counter()
    n = running = overruns = 0
    before = skipped0 = skipped = 0
    with open(path) as f:
        for line in f:
            w = line.split()
            if len(w) != 4 or w[0] == 'overrun':
                overruns += 1
                continue
            try:
                gap, level, state, skipped = map(int, w)
            except ValueError:
                overruns += 1
                continue
            if not n:
                if state != RUNNING:    # from before the card had started
                    continue
                skipped0 = skipped
            n += 1
            if gap < before:            # a gap ended
                gaps[before] += 1
            before = gap
            if state == RUNNING:
                running += 1
                if gap == 0:            # a fresh one
                    levels[level] += 1
    if not n:
        say('PROBLEM: nothing was measured.')
        return

    def longer(c, limit):
        return sum(v for k, v in c.items() if k >= limit)

    say()
    say('Measured %.0f seconds%s' % (n / 1000, ', some samples were lost' if overruns else ''))
    say()
    say('CARD TO LINUXCNC   longest time without a status: %d ms (limit 50)' % max(list(gaps) + [before]))
    say('                   5 ms or more: %d    10: %d    15: %d    20: %d    30: %d' %
        tuple(longer(gaps, x) for x in (5, 10, 15, 20, 30)))
    lowest = min(levels) if levels else -1
    say('LINUXCNC TO CARD   lowest buffer: %d ms of %d' % (lowest, BUFFER))
    say('                   times below 15 ms: %d    below 10: %d    below 5: %d' %
        tuple(sum(v for k, v in levels.items() if k < x) for x in (15, 10, 5)))
    say('                   underruns: %s    targets replaced by a newer one: %d (%.2f%%)' %
        (underruns, skipped - skipped0, 100.0 * (skipped - skipped0) / n))
    say('DRIVER             longest read %s, write %s (nanoseconds or CPU cycles)' % tuple(cost))
    say()
    if running < n * 0.999 or n < wanted * 900:
        say('RESULT: STOPPED EARLY. The card was lost or stopped following (fault %s).' % last_fault)
    elif underruns != '0' or lowest < 5:
        say('RESULT: it held, but the margin is thin.')
    else:
        say('RESULT: good.')


def main():
    args = [a for a in sys.argv[1:] if a != '--wait']
    seconds = int(args[0]) if args else 600
    if subprocess.call(['pidof', 'rtapi_app', 'milltask'], stdout=subprocess.DEVNULL) == 0:
        print('LinuxCNC is running. Close it first.')
        return
    say('Motion card USB test, %s' % datetime.datetime.now().strftime('%Y-%m-%d %H:%M'))
    u = os.uname()
    say('Kernel %s %s, real-time: %s, isolated CPUs: %s, speed: %s' %
        (u.release, u.machine, {'1': 'yes'}.get(read('/sys/kernel/realtime'), 'no'),
         read('/sys/devices/system/cpu/isolated') or 'none', read('/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor')))
    log_path = RESULT + '.log'
    with open(log_path, 'w') as log:
        ok = measure(seconds, log)
    if not ok:
        say('--- what LinuxCNC said ---')
        say(read(log_path)[-2000:])
    with open(RESULT, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\nSaved in ' + RESULT)
    if '--wait' in sys.argv:
        if input('Send this result to your Dropbox, so Claude can read it? Type y and Enter: ').strip() == 'y':
            r = subprocess.call(['rclone', 'copy', RESULT, DROPBOX])
            print('Sent.' if r == 0 else 'That did not work. A photo of the screen is fine too.')


try:
    main()
except KeyboardInterrupt:
    print('\nStopped.')
finally:
    if '--wait' in sys.argv:
        input('Press Enter to close this window.')
