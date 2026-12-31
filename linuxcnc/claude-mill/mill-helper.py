#!/usr/bin/env python2
"""The panel's buttons that home Z: "Home Z at..." and "Probe Z".

Homing here means: the place where Z stands now is number X. Nothing moves, and there are no work offsets.
LinuxCNC takes the number from ini.2.home and ini.2.home_offset, which are 0 except while we use them.
Both must always be the same: if not, Z moves after homing.
"""
import os
import time
import Tkinter
import tkMessageBox
import tkSimpleDialog
import hal
import linuxcnc

Z = 2
ini = linuxcnc.ini(os.environ['INI_FILE_NAME'])
PLATE = float(ini.find('PROBE', 'PLATE_THICKNESS'))
LOWEST, HIGHEST = [float(ini.find('JOINT_2', k)) for k in ('MIN_LIMIT', 'MAX_LIMIT')]
c, s = linuxcnc.command(), linuxcnc.stat()

h = hal.component('mill-helper')
h.newpin('ask-home-z', hal.HAL_BIT, hal.HAL_IN)     # button
h.newpin('probe', hal.HAL_BIT, hal.HAL_IN)          # button
h.newpin('done', hal.HAL_BIT, hal.HAL_IN)           # from probe_z.ngc: it touched
h.newpin('height', hal.HAL_FLOAT, hal.HAL_IN)       # from probe_z.ngc: how far Z is above the touch now
h.newpin('listen', hal.HAL_BIT, hal.HAL_OUT)        # LinuxCNC ignores the probe except while this is on
h.newpin('home-z', hal.HAL_FLOAT, hal.HAL_OUT)
h.newpin('result', hal.HAL_S32, hal.HAL_OUT)        # counts up when Z was homed. For the tests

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


def home_z(number):
    """Calls the place where Z is now 'number'"""
    if not LOWEST < number < HIGHEST:
        return say('Z has to be between %g and %g. Nothing changed.' % (LOWEST, HIGHEST))
    h['home-z'] = number
    time.sleep(0.3)             # LinuxCNC looks every 10 ms
    try:
        good = mode(linuxcnc.MODE_MANUAL)
        c.teleop_enable(0)
        c.wait_complete(2)
        c.home(Z)
        time.sleep(0.3)
        good = good and until(lambda: s.homed[Z] and not s.joint[Z]['homing'], 5)
        good = good and abs(s.joint_position[Z] - number) < 0.001
    finally:
        h['home-z'] = 0
    if not good:
        return say('Homing Z did not work. Check Z before you go on!')
    if s.g5x_offset[Z] or s.g92_offset[Z]:      # left by a touch-off. We only use machine coordinates
        mdi('G10 L2 P0 Z0')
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
        home_z(number)


def probe():
    if not ready():
        return
    if not mdi('M65 P1') or not until(lambda: not h['done'], 1):
        return say('Could not start. Nothing changed.')
    h['listen'] = True
    try:
        touched = mdi('o<probe_z> call', 120) and h['done']
    finally:
        h['listen'] = False
    height = h['height']
    s.poll()
    if s.task_state == linuxcnc.STATE_ON:       # also after Esc: back to normal, and no relative moves
        for code in ('M65 P0', 'M65 P1', 'G90'):
            mdi(code)
        mode(linuxcnc.MODE_MANUAL)
    if not touched:
        return say('The probe did not finish. Z keeps its old numbers.')
    home_z(PLATE + height)


before = {}


def pressed(pin):
    was, before[pin] = before.get(pin, True), h[pin]
    return h[pin] and not was


def look():
    try:
        for pin, action in (('ask-home-z', ask_home_z), ('probe', probe)):
            if pressed(pin):
                action()
    except linuxcnc.error as e:
        print(e)
    root.after(50, look)


h.ready()
root.after(50, look)
try:
    root.mainloop()
except KeyboardInterrupt:
    pass
