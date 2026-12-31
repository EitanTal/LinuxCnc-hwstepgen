#!/usr/bin/env python2
# Takes the place of the screen: runs G-code, writes what happened to result.json
import json, linuxcnc, os, subprocess, time
c, s, e = linuxcnc.command(), linuxcnc.stat(), linuxcnc.error_channel()
kind = os.environ.get('CASE', 'path'); R = dict(errors=[], queue=[])
def pin(n):
    v = subprocess.check_output(['halcmd', '-s', 'show', 'pin', 'rnrcard.' + n]).split()[3]
    return v == 'TRUE' if v in ('TRUE', 'FALSE') else float(v)
def until(f, t):
    end = time.time() + t
    while time.time() < end:
        if f(): return True
        time.sleep(0.02)
    return False
def errs():
    while True:
        m = e.poll()
        if not m: return
        R['errors'].append(m[1])
R['ready'] = until(lambda: pin('ready'), 8)
subprocess.call(['sudo', '-n', '/bin/true']) if False else None
c.state(linuxcnc.STATE_ESTOP_RESET); c.wait_complete(2); c.state(linuxcnc.STATE_ON); c.wait_complete(2)
R['on'] = until(lambda: (s.poll(), s.task_state == linuxcnc.STATE_ON)[1], 3)
for j in range(4): c.home(j); time.sleep(0.1)
until(lambda: (s.poll(), all(s.homed[:4]))[1], 3)
c.mode(linuxcnc.MODE_MDI); c.wait_complete(2)
def mdi(g, t=40):
    c.mdi(g); end = time.time() + t
    while time.time() < end:
        r = c.wait_complete(0.2); R['queue'].append(round(pin('queue-ms'), 1)); s.poll()
        if s.task_state != linuxcnc.STATE_ON: return False
        if r != -1: return r == 1
    return False
if kind == 'path':
    R['moves'] = [mdi(g) for g in ('M3 S1000', 'G0 X40', 'G2 X40 Y0 I-40 J0 F2286', 'G64 P0.01', 'G0 X0 Z-20 A90', 'M5', 'G4 P2.5', 'G0 X10 Y-10 Z5 A0', 'G1 X0 Y0 Z0 F1524')]
    time.sleep(2)
elif kind == 'long':        # a few minutes without standing still: does the queue keep its length?
    R['moves'] = [mdi('G2 X0 Y0 I-20 J0 P%d F2400' % n, 100) for n in (16,)]
    time.sleep(2)
elif kind == 'abort':       # machine off in the middle of a move, then on again and back
    c.mdi('G1 X100 F2400'); time.sleep(1.5); c.state(linuxcnc.STATE_OFF); time.sleep(1.5); s.poll()
    R['lost_shown'] = pin('position-lost'); R['stopped_at'] = s.joint_actual_position[0]
    c.state(linuxcnc.STATE_ON); c.wait_complete(2); c.mode(linuxcnc.MODE_MDI); c.wait_complete(2)
    R['moves'] = [mdi('G53 G0 X0')]; time.sleep(2)
else:                       # a fault is expected
    R['moves'] = [mdi('G1 X100 F2400', 8)]; time.sleep(2.5)
errs(); s.poll()
R.update(on_at_end=s.task_state == linuxcnc.STATE_ON, pos=list(s.joint_actual_position[:4]), lost=pin('position-lost'), faults=pin('faults'), underruns=pin('underruns'), gap=pin('report-gap-max-ms'), usb_errors=pin('usb-errors'), state=pin('state'))
json.dump(R, open(os.environ['RESULT'], 'w'))
