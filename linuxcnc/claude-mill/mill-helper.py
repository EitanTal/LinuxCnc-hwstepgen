#!/usr/bin/env python2
"""The panel's buttons "Home Z at...", "Probe Z", and the four cubes that find the center of the board.

Homing here means: the place where an axis stands now is number X. Nothing moves, and there are no work offsets.
LinuxCNC takes the number from ini.N.home and ini.N.home_offset, which are 0 except while we use them.
Both must always be the same: if not, the axis moves after homing.

The center: the cube stands on the board, flush with its edge, and the bit touches it from the inside. Then the
same at the other three edges, in any order. The middle between opposite touches becomes 0. The cube's width and the bit's diameter
don't matter. We remember the touches in motor positions, which homing doesn't change.
"""
import os
import time
import Tkinter
import tkMessageBox
import tkSimpleDialog
import hal
import linuxcnc

AXES = 'xyz'
X, Y, Z = 0, 1, 2
SIDES = ('minus', 'plus')
ini = linuxcnc.ini(os.environ['INI_FILE_NAME'])
PLATE = float(ini.find('PROBE', 'PLATE_THICKNESS'))
LIMITS = [[float(ini.find('JOINT_%d' % j, k)) for k in ('MIN_LIMIT', 'MAX_LIMIT')] for j in (X, Y, Z)]
c, s = linuxcnc.command(), linuxcnc.stat()

h = hal.component('mill-helper')
h.newpin('ask-home-z', hal.HAL_BIT, hal.HAL_IN)     # button
h.newpin('probe', hal.HAL_BIT, hal.HAL_IN)          # button
h.newpin('done', hal.HAL_BIT, hal.HAL_IN)           # from the macro: it touched
h.newpin('height', hal.HAL_FLOAT, hal.HAL_IN)       # from the macro: where we are now, seen from the touch
h.newpin('listen', hal.HAL_BIT, hal.HAL_OUT)        # LinuxCNC ignores the probe except while this is on
for a in AXES:
    h.newpin('home-' + a, hal.HAL_FLOAT, hal.HAL_OUT)
for a in 'xy':
    h.newpin('motor-' + a, hal.HAL_FLOAT, hal.HAL_IN)           # position of the motor, whatever it's called
    for side in SIDES:
        h.newpin('probe-%s-%s' % (a, side), hal.HAL_BIT, hal.HAL_IN)        # button, stays pressed
        h.newpin('release-%s-%s' % (a, side), hal.HAL_BIT, hal.HAL_OUT)     # lets it out again
h.newpin('result', hal.HAL_S32, hal.HAL_OUT)        # counts up when we homed. For the tests

root = Tkinter.Tk(className='mill-helper')
root.withdraw()


def say(text):
    print(text)
    tkMessageBox.showwarning('Claude Mill', text, parent=root)


def until(test, seconds):
    end = time.time() + seconds
    while time.time() < end:
        s.poll()
        if test():
            return True
        time.sleep(0.02)
    return False


def mode(m):
    c.mode(m)
    c.wait_complete(2)
    return until(lambda: s.task_mode == m, 1)


def mdi(code, seconds=5):
    if not mode(linuxcnc.MODE_MDI):
        return False
    c.mdi(code)
    end = time.time() + seconds
    while time.time() < end:
        r = c.wait_complete(1)
        if r != -1:
            return r == linuxcnc.RCS_DONE
    c.abort()
    return False


def ready():
    s.poll()
    if s.task_state != linuxcnc.STATE_ON:
        say('Switch the machine on first.')
    elif s.interp_state != linuxcnc.INTERP_IDLE or not s.inpos:
        say('Wait until the machine stands still.')
    else:
        return True
    return False


def home(numbers):
    """Calls the place where we are now numbers[axis], for each axis in it"""
    for j, number in numbers.items():
        if not LIMITS[j][0] < number < LIMITS[j][1]:
            return say('%s has to be between %g and %g. Nothing changed.' % (AXES[j].upper(), LIMITS[j][0], LIMITS[j][1]))
    try:
        for j in numbers:
            h['home-' + AXES[j]] = numbers[j]
        time.sleep(0.05)            # LinuxCNC looks every 10 ms
        good = mode(linuxcnc.MODE_MANUAL)
        c.teleop_enable(0)
        c.wait_complete(2)
        for j in numbers:
            c.home(j)
            c.wait_complete(2)
        time.sleep(0.05)
        good = good and until(lambda: all(s.homed[j] and not s.joint[j]['homing'] and
                                          abs(s.joint_position[j] - numbers[j]) < 0.001 for j in numbers), 3)
    finally:
        for j in numbers:
            h['home-' + AXES[j]] = 0
    if not good:
        names = ' and '.join(AXES[j].upper() for j in sorted(numbers))
        return say('Homing %s did not work. Check %s before you go on!' % (names, names))
    s.poll()
    if any(s.g5x_offset[j] or s.g92_offset[j] for j in numbers):    # left by a touch-off. We only use machine coordinates
        mdi('G10 L2 P0 ' + ' '.join(AXES[j].upper() + '0' for j in numbers))
        mdi('G92.1')
        mode(linuxcnc.MODE_MANUAL)
        s.poll()
    if all(s.homed[:s.joints]):
        c.teleop_enable(1)
    h['result'] += 1


def ask_home_z():
    if not ready():
        return
    number = tkSimpleDialog.askfloat('Home Z', 'Z stays where it is.\nWhat should this height be called?', parent=root)
    if number is not None and ready():
        home({Z: number})


def touch(macro):
    """Runs a probing macro. Returns where we are now, seen from the touch, or None"""
    if not ready():
        return
    if s.spindle[0]['enabled']:
        return say('Switch the spindle off first.')
    if not mdi('M65 P1') or not until(lambda: not h['done'], 1):
        return say('Could not start. Nothing changed.')
    h['listen'] = True
    try:
        touched = mdi(macro, 120) and h['done']
    finally:
        h['listen'] = False
    distance = h['height']
    s.poll()
    if s.task_state == linuxcnc.STATE_ON:
        if not touched:
            mdi('G90')          # the macro stopped halfway, in relative moves
        mode(linuxcnc.MODE_MANUAL)
    if not touched:
        return say('The probe did not finish. All numbers stay as they were.')
    return distance


def probe_z():
    height = touch('o<probe_z> call')
    if height is not None:
        home({Z: PLATE + height})


sides = {}          # (axis, side): motor position of the touch
SIDE_BUTTONS = [(j, side) for j in (X, Y) for side in SIDES]


def side_pin(what, j, side):
    return '%s-%s-%s' % (what, AXES[j], side)


def release(*which):
    """Forgets these sides, and their buttons come out again"""
    for b in which:
        sides.pop(b, None)
    which = [b for b in which if h[side_pin('probe', *b)]]
    for b in which:
        h[side_pin('release', *b)] = True
    until(lambda: not any(h[side_pin('probe', *b)] for b in which), 1)
    for b in which:
        h[side_pin('release', *b)] = False
    if which:
        time.sleep(0.25)        # the panel looks every 0.1 s


def probe_side(j, side):
    """The cube is found, and the button stays pressed. After the fourth one, the middle becomes 0"""
    way = 1 if side == 'plus' else -1
    distance = touch('o<probe_side> call [%d] [%d]' % (way * (j == X), way * (j == Y)))
    if distance is not None:
        sides[j, side] = h['motor-' + AXES[j]] - distance
    # the failed one, and whatever was pressed meanwhile: nobody put the cube there yet
    release(*[b for b in SIDE_BUTTONS if b not in sides])
    if len(sides) < 4:
        return
    low, high = [[sides[j, side] for j in (X, Y)] for side in SIDES]
    for j in (X, Y):
        if low[j] >= high[j]:
            release(*[b for b in SIDE_BUTTONS if b[0] == j])
            return say('The two %s sides are the wrong way around. Nothing changed. Do both again.' % AXES[j].upper())
    home(dict((j, h['motor-' + AXES[j]] - (low[j] + high[j]) / 2) for j in (X, Y)))
    release(*SIDE_BUTTONS)


def look_at_sides():
    if sides and s.task_state != linuxcnc.STATE_ON:     # the motors have no power: they could have moved
        release(*SIDE_BUTTONS)
    for b in SIDE_BUTTONS:
        on = h[side_pin('probe', *b)]
        if on and b not in sides:
            return probe_side(*b)
        if not on:
            sides.pop(b, None)      # he let it out again: forget this side


buttons = [('ask-home-z', ask_home_z), ('probe', probe_z)]
before = {}


def pressed(pin):
    was, before[pin] = before.get(pin, True), h[pin]
    return h[pin] and not was


def look():
    try:
        s.poll()
        for pin, action in buttons:
            if pressed(pin):
                action()
        look_at_sides()
    except linuxcnc.error as e:
        print(e)
    root.after(50, look)


h.ready()
root.after(50, look)
try:
    root.mainloop()
except KeyboardInterrupt:
    pass
