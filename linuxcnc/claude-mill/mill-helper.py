#!/usr/bin/env python2
"""The panel's buttons "Home Z at...", "Probe Z", and the eight cubes that find the center of the board.

Homing here means: the place where an axis stands now is number X. Nothing moves, and there are no work offsets.
LinuxCNC takes the number from ini.N.home and ini.N.home_offset, which are 0 except while we use them.
Both must always be the same: if not, the axis moves after homing.

The center: the cube stands on the board, flush with its edge, and the bit touches it from the inside. Then the
same at the other edges, in any order. In a corner it's flush with two edges, and the bit touches both sides. The middle between opposite touches becomes 0. The cube's width and the bit's diameter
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
CUBE = float(ini.find('PROBE', 'CUBE_WIDTH'))
CORNERS, FIND_Z_AFTER = [int(ini.find('PROBE', k) or 0) for k in ('CORNERS', 'FIND_Z_AFTER')]
LIMITS = [[float(ini.find('JOINT_%d' % j, k)) for k in ('MIN_LIMIT', 'MAX_LIMIT')] for j in (X, Y, Z)]
c, s = linuxcnc.command(), linuxcnc.stat()

h = hal.component('mill-helper')
h.newpin('ask-home-z', hal.HAL_BIT, hal.HAL_IN)     # button
h.newpin('probe', hal.HAL_BIT, hal.HAL_IN)          # button
h.newpin('done', hal.HAL_BIT, hal.HAL_IN)           # from the macro: it touched
h.newpin('height', hal.HAL_FLOAT, hal.HAL_IN)       # from the macro: where we are now, seen from the touch
h.newpin('height-y', hal.HAL_FLOAT, hal.HAL_IN)     # the same for Y, when the macro is about X and Y
h.newpin('then-z', hal.HAL_BIT, hal.HAL_IN)         # checkbox: find Z right after the center
h.newpin('then-z-flip', hal.HAL_BIT, hal.HAL_OUT)   # clicks on it
h.newpin('listen', hal.HAL_BIT, hal.HAL_OUT)        # LinuxCNC ignores the probe except while this is on
for a in AXES:
    h.newpin('home-' + a, hal.HAL_FLOAT, hal.HAL_OUT)
for a in 'xy':
    h.newpin('motor-' + a, hal.HAL_FLOAT, hal.HAL_IN)           # position of the motor, whatever it's called
h.newpin('result', hal.HAL_S32, hal.HAL_OUT)        # counts up when we homed. For the tests

# Each button finds one edge of the board, or two in a corner: (axis, side)
BUTTONS = {}
for side in SIDES:
    BUTTONS['x-' + side] = [(X, side)]
    BUTTONS['y-' + side] = [(Y, side)]
    for other in SIDES:
        BUTTONS['x-%s-y-%s' % (side, other)] = [(X, side), (Y, other)]
for n in BUTTONS:
    h.newpin('probe-' + n, hal.HAL_BIT, hal.HAL_IN)         # button, stays pressed
    h.newpin('release-' + n, hal.HAL_BIT, hal.HAL_OUT)      # lets it out again

root = Tkinter.Tk(className='mill-helper')
root.withdraw()


def say(text):
    print(text)
    color(0)            # nothing moves while the message waits
    tkMessageBox.showwarning('Claude Mill', text, parent=root)


BUSY_COLOR = '#e8aaa2'          # a polite red


def color(on):
    """Colors the Center box in LinuxCNC's window"""
    script = """
        proc mill_all {w} { set r [list $w]; foreach c [winfo children $w] { set r [concat $r [mill_all $c]] }; return $r }
        proc mill_color {on} {
            global mill_old
            if {![info exists mill_old]} {
                foreach w [mill_all .] {
                    if {[winfo class $w] eq "Labelframe" && [$w cget -text] eq "Center"} {
                        foreach c [mill_all $w] { set mill_old($c) [$c cget -background] }
                    }
                }
            }
            foreach c [array names mill_old] { $c configure -background [expr {$on ? "%s" : $mill_old($c)}] }
            update idletasks
        }
        mill_color %d""" % (BUSY_COLOR, on)
    try:
        root.tk.call('send', 'axis', script)
    except Tkinter.TclError as e:       # only a color: go on without it
        print('color: %s' % e)


def moves(f):
    """The Center box is red while f works: the machine moves by itself, don't touch the cube"""
    def run(*a):
        color(1)
        try:
            return f(*a)
        finally:
            color(0)
    return run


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
    return True


def ask_home_z():
    if not ready():
        return
    number = tkSimpleDialog.askfloat('Home Z', 'Z stays where it is.\nWhat should this height be called?', parent=root)
    if number is not None and ready():
        home({Z: number})


def touch(macro, failed='The probe did not finish. All numbers stay as they were.'):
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
        return say(failed)
    return distance


@moves
def probe_z():
    height = touch('o<probe_z> call')
    if height is not None:
        home({Z: PLATE + height})


OVER = CUBE / 2 + 1.5           # mm from the touch to about the middle of the cube
found = []          # the pressed buttons that are done, oldest first: (button, {(axis, side): motor position})


def release(names):
    """Forgets what these buttons found, and they come out again"""
    found[:] = [f for f in found if f[0] not in names]
    names = [n for n in names if h['probe-' + n]]
    for n in names:
        h['release-' + n] = True
    until(lambda: not any(h['probe-' + n] for n in names), 1)
    for n in names:
        h['release-' + n] = False
    if names:
        time.sleep(0.25)        # the panel looks every 0.1 s


@moves
def probe_edges(name):
    """Finds the button's edges, and it stays pressed. When all four edges are known, the center becomes 0"""
    way = dict((j, 1 if side == 'plus' else -1) for j, side in BUTTONS[name])
    macro = 'probe_corner' if len(way) == 2 else 'probe_side'
    if touch('o<%s> call [%d] [%d] [%.3f]' % (macro, way.get(X, 0), way.get(Y, 0), CUBE)) is not None:
        away = {X: h['height'], Y: h['height-y']}
        over = [way[j] * OVER - away[j] if j in way else 0 for j in (X, Y)]     # from here to the middle of the cube
        found.append((name, dict(((j, side), h['motor-' + AXES[j]] - away[j]) for j, side in BUTTONS[name])))
    edges, useful = {}, []
    for n, e in reversed(found):        # an edge that was found twice: the last one counts
        if any(k not in edges for k in e):
            useful.append(n)
        for k in e:
            edges.setdefault(k, e[k])
    # out again: the failed one, those that only know what newer ones know too, and whatever was pressed
    # meanwhile: nobody put the cube there yet
    release([n for n in BUTTONS if n not in useful])
    if len(edges) < 4:
        return
    low, high = [[edges[j, side] for j in (X, Y)] for side in SIDES]
    for j in (X, Y):
        # The bit touches the cube's inner sides. On a board narrower than two cubes these are past each other, by
        # up to a cube and a bit when the board is as narrow as the cube. Only more than that is a mistake
        if low[j] - high[j] > CUBE * 1.5:
            release([n for n in BUTTONS if j in dict(BUTTONS[n])])
            return say('The two %s sides are the wrong way around. Nothing changed. Do both again.' % AXES[j].upper())
    centered = home(dict((j, h['motor-' + AXES[j]] - (low[j] + high[j]) / 2) for j in (X, Y)))
    if centered and h['then-z']:
        height = touch('o<probe_over> call [%.4f] [%.4f]' % tuple(over), 'The center is found, but Z is not. Z keeps its old numbers.')
        if height is not None:
            home({Z: PLATE + height})
    release(list(BUTTONS))


def look_at_edges():
    if found and s.task_state != linuxcnc.STATE_ON:     # the motors have no power: they could have moved
        release(list(BUTTONS))
    found[:] = [f for f in found if h['probe-' + f[0]]]     # he let some out again: forget those
    for n in BUTTONS:
        if h['probe-' + n] and n not in dict(found):
            return probe_edges(n)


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
        refuse_extras()
        look_at_edges()
    except linuxcnc.error as e:
        print(e)
    root.after(50, look)


def set_then_z(on):
    if h['then-z'] != on:
        h['then-z-flip'] = True
        until(lambda: h['then-z'] == on, 5)
        h['then-z-flip'] = False
        time.sleep(0.25)        # the panel looks every 0.1 s


def start():
    set_then_z(bool(FIND_Z_AFTER))
    look()


def refuse_extras():
    """The extras that are off in the ini"""
    corners = [n for n in BUTTONS if len(BUTTONS[n]) == 2 and h['probe-' + n]]
    if corners and not CORNERS:
        release(corners)
        say('The corner buttons are off.\n\nThe bit would search for the cube by itself, also past the edge of the board, '
            'and go around it.\nRead about CORNERS in claude-mill.ini before you switch them on.')
    if h['then-z'] and not FIND_Z_AFTER:
        set_then_z(False)
        say('This is off.\n\nAfter the last edge, the machine would go on by itself: up, over the cube, and down until it '
            'touches.\nRead about FIND_Z_AFTER in claude-mill.ini before you switch it on.')


h.ready()
root.after(500, start)
try:
    root.mainloop()
except KeyboardInterrupt:
    pass
