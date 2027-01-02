#!/usr/bin/env python2
"""Runs the whole of LinuxCNC with the mill's configuration. A window opens on the screen.

  test_mill.py         with the simulated card
  test_mill.py real    with the real card. No motors and no relays!
  test_mill.py extras-off  the corner buttons and "Find the Z right after" refuse, as they come from git
  test_mill.py center  only the four cubes that find the center, with the simulated card

It uses a temporary copy of claude-mill/, with a pretend e-stop button and a pretend touch plate.
"""
from __future__ import print_function
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import linuxcnc

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.realpath(HERE + '/../build')
RTLIB = os.path.realpath(os.path.dirname(subprocess.check_output(['which', 'halcmd']).decode()) + '/../rtlib')
REAL = sys.argv[1:] == ['real']
CENTER = sys.argv[1:] == ['center']
EXTRAS_OFF = sys.argv[1:] == ['extras-off']
TOUCH_AT = -7.5
failed = []

TEST_HAL = """
# pretend e-stop button and touch plate
unlinkp motioncard.in-1-not
sets estop-released 1
unlinkp motioncard.in-2-not
loadrt comp count=4
net zpos-fb => comp.0.in1
setp comp.0.in0 %s
net probe-open comp.0.out
addf comp.0 servo-thread 3
# noise on the probe wire: 50 Hz, touching a third of the time
loadrt siggen names=siggen.0,bounce
setp siggen.0.frequency 50
net noise siggen.0.sine => comp.1.in1
setp comp.1.in0 -0.5
addf siggen.0.update servo-thread 3
addf comp.1 servo-thread 4
# pretend cube at the edges of a board: it touches outside of 4..12 in X and -9..-3 in Y, in motor positions
loadrt wcomp count=2
net xpos-fb => wcomp.0.in
net ypos-fb => wcomp.1.in
setp wcomp.0.min 4
setp wcomp.0.max 12
setp wcomp.1.min -9
setp wcomp.1.max -3
addf wcomp.0 servo-thread 3
addf wcomp.1 servo-thread 3
# the cube bounces: while it's pushed, the contact comes and goes
setp bounce.frequency 150
loadrt lut5 count=4
net bounce bounce.sine => comp.2.in1
net bounce-open comp.2.out => lut5.0.in-1 lut5.1.in-1 lut5.2.in-2 lut5.3.in-2
net board-x wcomp.0.out => lut5.0.in-0
net board-y wcomp.1.out => lut5.1.in-0
setp lut5.0.function 0xffff000e
setp lut5.1.function 0xffff000e
addf bounce.update servo-thread 3
addf comp.2 servo-thread 4
addf lut5.0 servo-thread 7
addf lut5.1 servo-thread 7
# the cube in the corner X- Y+, and in the corner X+ Y-
net left wcomp.0.under => lut5.2.in-0
net top wcomp.1.over => lut5.2.in-1
net right wcomp.0.over => lut5.3.in-0
net bottom wcomp.1.under => lut5.3.in-1
setp lut5.2.function 0xffff00f7
setp lut5.3.function 0xffff00f7
# above the cube's top nothing touches
net zpos-fb => comp.3.in1
setp comp.3.in0 1000
net above comp.3.out => lut5.0.in-4 lut5.1.in-4 lut5.2.in-4 lut5.3.in-4
addf comp.3 servo-thread 3
addf lut5.2 servo-thread 7
addf lut5.3 servo-thread 7
""" % TOUCH_AT


def check(ok, text):
    print(('   ok    ' if ok else '   FAIL  ') + text)
    sys.stdout.flush()
    if not ok:
        failed.append(text)


def halcmd(*a):
    return subprocess.check_output(['halcmd', '-s'] + list(a), stderr=open(os.devnull, 'w')).decode().strip()


def pin(name):
    v = halcmd('getp', name)
    return {'TRUE': True, 'FALSE': False}[v] if v in ('TRUE', 'FALSE') else float(v)


def dialog(number=None):
    """Answers the helper's question with a number, or closes its message. False if there is none"""
    find = """
        proc all {w} { set r [list $w]; foreach c [winfo children $w] { set r [concat $r [all $c]] }; return $r }
        set found 0
        foreach w [all .] {
            if {$w ne "." && [winfo ismapped $w]} {
                if {{%s} ne {} && [winfo class $w] eq "Entry"} { $w insert 0 {%s}; set found 1; after 50 [list event generate $w <Return>]; focus -force $w }
                if {{%s} eq {} && [string match "*.ok" $w]} { set found 1; after 50 [list $w invoke] }
            }
        }
        set found""" % ((number or '',) * 3)
    import Tkinter
    root = Tkinter.Tk()
    root.withdraw()
    try:
        return str(root.tk.call('send', 'mill-helper', find)) == '1'
    finally:
        root.destroy()


def until(test, seconds):
    end = time.time() + seconds
    while time.time() < end:
        if test():
            return True
        time.sleep(0.01)
    return False


def make_copy(sim_path):
    d = tempfile.mkdtemp(prefix='mill-test-')
    config = d + '/config'
    shutil.copytree(HERE + '/../claude-mill', config)
    hal = open(config + '/claude-mill.hal').read()
    # loadrt only looks in LinuxCNC's own folder. rtapi_app does the same job and takes a path
    load = 'loadusr -w rtapi_app load %s/motioncard' % os.path.relpath(BUILD, RTLIB)
    hal, n = re.subn(r'^loadrt motioncard$', load + (' device=sim:' + sim_path if sim_path else ''), hal, flags=re.M)
    assert n == 1
    open(config + '/claude-mill.hal', 'w').write(hal)
    open(config + '/test.hal', 'w').write(TEST_HAL)
    ini = open(config + '/claude-mill.ini').read()
    ini = ini.replace('HALFILE = claude-mill.hal\n', 'HALFILE = claude-mill.hal\nHALFILE = test.hal\n', 1)
    ini = ini.replace('INTRO_TIME = 5', 'INTRO_TIME = 0')
    for extra in ('CORNERS', 'FIND_Z_AFTER'):       # off in git, for those who didn't read about them
        assert extra + ' = 0\n' in ini
        if not EXTRAS_OFF:
            ini = ini.replace(extra + ' = 0\n', extra + ' = 1\n')
    open(config + '/claude-mill.ini', 'w').write(ini)
    return d


class Mill:
    def __init__(self):
        self.c, self.s, self.e = linuxcnc.command(), linuxcnc.stat(), linuxcnc.error_channel()

    def poll(self):
        self.s.poll()
        return self.s

    def on(self):
        self.c.state(linuxcnc.STATE_ESTOP_RESET)
        self.c.wait_complete(2)
        self.c.state(linuxcnc.STATE_ON)
        self.c.wait_complete(2)
        return until(lambda: self.poll().task_state == linuxcnc.STATE_ON, 1)

    def off_within(self, seconds):
        return until(lambda: not pin('motion.motion-enabled') and self.poll().task_state != linuxcnc.STATE_ON, seconds)

    def start(self, code):
        self.c.mode(linuxcnc.MODE_MDI)
        self.c.wait_complete(2)
        if not until(lambda: self.poll().task_mode == linuxcnc.MODE_MDI, 1):
            print('         LinuxCNC is not in MDI mode, for: ' + code)
        self.c.mdi(code)

    def mdi(self, code, seconds=15):
        self.start(code)
        done = self.c.wait_complete(seconds) == linuxcnc.RCS_DONE
        message = self.e.poll()
        if message:
            print('         LinuxCNC says: %s (after %s)' % (message[1], code))
        return done

    def at(self, *position):
        return until(lambda: all(abs(a - b) < 0.002 for a, b in zip(self.poll().joint_actual_position, position)), 0.5)


CUBES = ['x-minus-y-plus', 'y-plus', 'x-plus-y-plus', 'x-minus', 'x-plus', 'x-minus-y-minus', 'y-minus', 'x-plus-y-minus', 'then-z']


def click(name):
    """Clicks on a cube in the real panel"""
    script = """
        proc all {w} { set r [list $w]; foreach c [winfo children $w] { set r [concat $r [all $c]] }; return $r }
        set r {}
        foreach w [all .] { if {[winfo class $w] eq "Checkbutton" && ([$w cget -image] eq "cube" || [$w cget -text] eq "Find the Z right after (!)")} { lappend r $w } }
        [lindex $r %d] invoke
        llength $r""" % CUBES.index(name)
    import Tkinter
    root = Tkinter.Tk()
    root.withdraw()
    try:
        assert str(root.tk.call('send', 'axis', script)) == '9'
    finally:
        root.destroy()
    time.sleep(0.25)


def messages():
    """The errors that LinuxCNC's window shows"""
    script = """
        proc all {w} { set r [list $w]; foreach c [winfo children $w] { set r [concat $r [all $c]] }; return $r }
        set r {}
        foreach w [all .] { if {![catch {$w cget -text} t] && [string match -nocase "*probe*trip*" $t]} { lappend r $t } }
        join $r " / " """
    import Tkinter
    root = Tkinter.Tk()
    root.withdraw()
    try:
        return str(root.tk.call('send', 'axis', script))
    finally:
        root.destroy()


def extras_off(m):
    print('   Extras that are off')
    position = lambda: [pin('motioncard.%d.position-cmd' % j) for j in range(3)]
    at = position()
    check(not pin('pyvcp.then-z'), 'find the Z right after: off at the start')
    for name in ('then-z', 'x-minus-y-plus', 'x-plus-y-minus'):
        click(name)
        time.sleep(1)
        shown = dialog()
        time.sleep(0.5)
        p = 'pyvcp.' + ('' if name == 'then-z' else 'probe-') + name
        check(shown and not pin(p) and position() == at, name + ': comes out again, says why, and nothing moves')


def box_color():
    import Tkinter
    root = Tkinter.Tk()
    root.withdraw()
    try:
        return str(root.tk.call('send', 'axis', """
            proc all {w} { set r [list $w]; foreach c [winfo children $w] { set r [concat $r [all $c]] }; return $r }
            foreach w [all .] { if {[winfo class $w] eq "Labelframe" && [$w cget -text] eq "Center"} { set r [$w cget -background] } }
            set r"""))
    finally:
        root.destroy()


def center(m):
    print('   Center of the board')
    motor = lambda j: pin('motioncard.%d.position-cmd' % j)
    def limit():
        # At 500 mm/min a touch that is seen 1 ms late moves the middle by 0.0042 mm. The pretend cube bounces, which
        # takes a few ms, and this computer isn't real-time: the card's messages can come late
        return 0.0042 * (7 + pin('motioncard.status-gap-max'))
    halcmd('setp', 'motioncard.status-gap-max', '0')
    names = ['x-plus', 'y-minus', 'x-minus', 'y-plus']
    pressed = lambda: [n for n in names + [c for c in CUBES[:8] if c not in names] if pin('pyvcp.probe-' + n)]
    def cube(w):
        halcmd('unlinkp', cube.now)
        halcmd('net', 'probe-open', w)
        cube.now = w
    cube.now = 'comp.0.out'
    still = lambda: until(lambda: m.poll().interp_state == linuxcnc.INTERP_IDLE and m.s.task_mode == linuxcnc.MODE_MANUAL, 15)
    def find(name):
        cube('lut5.0.out' if name[0] == 'x' else 'lut5.1.out')
        j, n = 'xy'.index(name[0]), pin('mill-helper.result')
        t0 = time.time()
        click(name)
        last, moved, begin, t = motor(j), t0, None, t0
        while t < t0 + 15:
            time.sleep(0.005)
            now, t = motor(j), time.time()
            if now != last:
                begin, moved, last = begin or t, t, now
            m.poll()
            if begin and t > moved + 0.03 and m.s.task_mode == linuxcnc.MODE_MANUAL and not pin('mill-helper.listen') and len(pressed()) < 4:
                break
        times.append((begin - t0, t - moved))
        time.sleep(0.5)
    times = []
    m.mdi('G0 X6 Y-5')
    m.mdi('G10 L20 P1 X1 Y1')       # a leftover touch-off
    check(pin('pyvcp.then-z'), 'find the Z right after: on at the start, as the ini says')
    click('then-z')
    n = pin('mill-helper.result')
    find(names[0])
    find(names[1])
    check(pressed() == names[:2], 'two sides found: their buttons stay pressed')
    click(names[0])
    check(pressed() == names[1:2], 'a click lets one out again')
    find(names[0])
    m.c.teleop_enable(0)
    m.c.wait_complete(2)
    m.c.home(0)                     # homing in between doesn't matter
    time.sleep(0.5)
    find(names[2])
    check(pressed() == names[:3] and pin('mill-helper.result') == n, 'three sides: nothing homed yet')
    find(names[3])
    good = until(lambda: pin('mill-helper.result') == n + 1 and not pressed(), 8)
    time.sleep(0.5)
    off = [motor(j) - c - m.poll().joint_actual_position[j] for j, c in ((0, 8), (1, -6))]
    check(good and all(abs(o) < limit() for o in off), 'the fourth: 0 is in the center, X %.4f Y %.4f mm off, and all buttons come out' % tuple(off))
    print('         from the click to the move, and from the stop until he can go on: ' + ', '.join('%.2f %.2f' % t for t in times))
    said = messages()
    check(not said, 'a bouncing cube is no problem ' + repr(said))
    check(all(t < 0.35 for b, t in times[:-1]) and times[-1][1] < 1.5, 'he can go on soon after each touch')
    check(not any(pin('ini.%d.%s' % (j, k)) for j in (0, 1) for k in ('home', 'home_offset')), 'the normal Home is 0 again')
    check(not any(m.s.g5x_offset) and m.mdi('G0 X0 Y0') and abs(motor(0) - 8) < limit() and abs(motor(1) + 6) < limit(), 'no offsets, and G0 X0 Y0 goes to the center')
    print('   Corners')
    LEFT_TOP, RIGHT_BOTTOM = 'x-minus-y-plus', 'x-plus-y-minus'
    def corner(name, x, y):
        w = {LEFT_TOP: 'lut5.2.out', RIGHT_BOTTOM: 'lut5.3.out'}[name]
        m.mdi('G91 G0 X%.4f Y%.4f' % (x - motor(0), y - motor(1)))
        m.mdi('G90')
        cube(w)
        click(name)
        t0 = time.time()
        while time.time() < t0 + 60:
            # how deep the bit is in the cube. A touch stops it at once, so more than a little is a bump
            x, y = motor(0), motor(1)
            deep.append(min(4 - x, y + 3) if name == LEFT_TOP else min(x - 12, -9 - y))
            if time.time() > t0 + 0.5 and m.poll().task_mode == linuxcnc.MODE_MANUAL and not pin('mill-helper.listen'):
                break
        time.sleep(0.3)
    deep = []
    def centered(what):
        good = until(lambda: pin('mill-helper.result') == n + 1 and not pressed(), 8)
        time.sleep(0.3)
        off = [motor(j) - c - m.poll().joint_actual_position[j] for j, c in ((0, 8), (1, -6))]
        check(good and all(abs(o) < limit() for o in off), '%s: X %.4f Y %.4f mm off, and all buttons come out' % ((what,) + tuple(off)))
    n = pin('mill-helper.result')
    find('y-plus')
    find('x-minus')
    corner(LEFT_TOP, 9, -12)            # starts diagonally
    check(pressed() == [LEFT_TOP], 'two sides, then the corner between them: the sides come out')
    m.mdi('G91 G0 X%.4f Y%.4f' % (8 - motor(0), -6 - motor(1)))
    m.mdi('G90')
    find('y-plus')
    check(sorted(pressed()) == [LEFT_TOP, 'y-plus'], 'then one of its sides: both stay')
    find('x-minus')
    check(sorted(pressed()) == ['x-minus', 'y-plus'], 'and the other one: the corner comes out')
    click('y-plus')
    click('x-minus')
    corner(LEFT_TOP, 9, -12)
    check(pressed() == [LEFT_TOP] and pin('mill-helper.result') == n, 'one corner: its button stays pressed')
    corner(RIGHT_BOTTOM, 18, -5)        # starts at the side in Y
    centered('two corners find the center')
    n = pin('mill-helper.result')
    m.mdi('G0 X0 Y0')
    find('y-plus')
    find('x-minus')
    check(sorted(pressed()) == ['x-minus', 'y-plus'], 'two sides')
    corner(RIGHT_BOTTOM, 10, -12)       # starts at the side in X
    centered('two sides and a corner too')
    # starts beside the cube, 22 mm from its inner corner: it has to go back past the whole side
    for what, x, y in (('the side in X', 9, 19), ('the side in Y', -18, -9)):
        n = pin('mill-helper.result')
        corner(LEFT_TOP, x, y)
        check(pressed() == [LEFT_TOP], 'starts far along %s: finds the corner' % what)
        corner(RIGHT_BOTTOM, 18, -5)
        centered('and the center is right')
    check(-1 < max(deep) < 1.5, 'never drives into the cube: %.2f mm at most, in %d looks' % (max(deep), len(deep)))
    print('   Small boards')
    for low, high, what in ((20, -4, 'narrower than two cubes'), (32, -16, None)):
        halcmd('setp', 'wcomp.0.min', str(low))
        halcmd('setp', 'wcomp.0.max', str(high))
        n = pin('mill-helper.result')
        corner(LEFT_TOP, low + 5, -12)
        if what:
            corner(RIGHT_BOTTOM, high - 5, -4)
            centered(what)
        else:
            m.mdi('G91 G0 X%.4f Y%.4f' % (high - 5 - motor(0), -4 - motor(1)))
            m.mdi('G90')
            cube('lut5.3.out')
            click(RIGHT_BOTTOM)
            shown = until(dialog, 40)
            check(shown and until(lambda: not pressed(), 3) and pin('mill-helper.result') == n,
                  'left and right swapped: says so, and sets nothing')
    halcmd('setp', 'wcomp.0.min', '4')
    halcmd('setp', 'wcomp.0.max', '12')
    print('   Then find Z')
    click('then-z')
    motor_z = lambda: pin('motioncard.2.position-cmd')
    def then_z(what):
        good = until(lambda: pin('mill-helper.result') == n + 2 and not pressed(), 40)
        time.sleep(0.3)
        off = [motor(0) - 8 - m.poll().joint_actual_position[0], motor(1) + 6 - m.s.joint_actual_position[1],
               motor_z() - top + 15.15 - m.s.joint_actual_position[2]]
        check(good and all(abs(o) < limit() for o in off) and abs(motor_z() - top - 10) < 0.1,
              '%s: X %.4f Y %.4f Z %.4f mm off, %.2f mm above the cube' % ((what,) + tuple(off) + (motor_z() - top,)))
    for last in ('side', 'corner'):
        z, n = motor_z(), pin('mill-helper.result')
        top = z + 10                # the bit is 10 mm lower than the top of the cube
        halcmd('setp', 'comp.3.in0', repr(top))
        if last == 'side':
            corner(LEFT_TOP, 6, 0)
            m.mdi('G91 G0 X%.4f Y%.4f' % (8 - motor(0), -6 - motor(1)))
            m.mdi('G90')
            find('x-plus')
            find('y-minus')
        else:
            corner(LEFT_TOP, 9, -12)
            corner(RIGHT_BOTTOM, 18, -5)
        then_z('the last one was a ' + last)
        m.mdi('G91 G0 Z%.4f' % (z - motor_z()))
        m.mdi('G90')
    halcmd('setp', 'comp.3.in0', '1000')
    click('then-z')
    m.mdi('G0 Z0')
    print('         longest gap between the messages of the card: %d ms, so the limit is %.3f mm' % (pin('motioncard.status-gap-max'), limit()))
    check(not messages(), 'no errors ' + repr(messages()))
    m.mdi('G0 X0 Y0')
    cube('lut5.0.out')
    gray = box_color()
    click('x-minus')
    time.sleep(0.3)
    red = box_color()
    click('y-plus')                 # too early
    still()
    time.sleep(1.5)
    check(red == '#e8aaa2' and box_color() == gray != red, 'the box is red while it moves, and gray again after')
    check(pressed() == ['x-minus'] and abs(motor(1) + 6) < limit(), 'a second click during the move: comes out, and Y does not move')
    m.c.state(linuxcnc.STATE_OFF)
    check(until(lambda: not pressed(), 3), 'switched off: forgets, and the button comes out')
    m.on()
    m.mdi('M3 S12000')
    at = motor(0)
    click('x-minus')
    time.sleep(1)
    check(dialog() and until(lambda: not pressed(), 3) and motor(0) == at, 'spindle on: refuses, nothing moves, and the button comes out')
    m.mdi('M5')
    cube('comp.0.out')
    m.mdi('G0 X0 Y0')


def tests(m, sim, log):
    print('1. Starting')
    check(until(lambda: pin('motioncard.in-1-not'), 5), 'nothing on IN1 reads as e-stop not pressed')
    check(until(lambda: pin('motioncard.ready') and pin('iocontrol.0.emc-enable-in'), 5), 'card ready, e-stop chain closed')
    check(until(lambda: subprocess.call('halcmd -s show pin mill-helper.home-z | grep -q home-z', shell=True) == 0, 10), 'the panel is there')
    check(until(lambda: pin('pyvcp.card-ok-led') and pin('pyvcp.estop-released-led'), 2), 'panel: card and e-stop lights green')
    time.sleep(1)
    check(m.on(), 'machine on')
    check(pin('hal_pi_gpio.pin-11-out') and not pin('hal_pi_gpio.pin-12-out'), 'pulse on the power-on relay')
    time.sleep(0.5)
    check(not pin('hal_pi_gpio.pin-11-out'), 'and it ends')

    print('2. Moves')
    m.c.mode(linuxcnc.MODE_MANUAL)
    m.c.wait_complete(2)
    m.c.teleop_enable(0)
    m.c.wait_complete(2)
    for j in range(4):
        m.c.home(j)
        until(lambda: m.poll().homed[j], 2)
    check(all(m.poll().homed[:4]), 'homed where it stands')
    time.sleep(4)       # the AXIS window changes modes by itself when everything is homed. That cancels a move
    if EXTRAS_OFF:
        return extras_off(m)
    if CENTER:
        return center(m)
    check(m.mdi('G21 G90 G0 X30 Y-20 Z5 A180') and m.at(30, -20, 5, 180), 'G0 X30 Y-20 Z5 A180')
    check(m.mdi('G2 X30 Y-20 I-10 J0 F1400') and m.at(30, -20, 5, 180), 'a full circle at F1400')
    check(m.mdi('G0 X0 Y0 Z0 A0') and m.at(0, 0, 0, 0), 'and back')
    worst = [m.poll().joint[j]['ferror_highmark'] for j in range(4)]
    check(all(w < l * 0.5 for w, l in zip(worst, (4, 4, 4, 50))), 'largest following error: X %.2f Y %.2f Z %.2f mm, A %.1f deg' % tuple(worst))

    print('3. Spindle')
    m.mdi('M3 S12000')
    time.sleep(0.2)
    good = pin('motioncard.out-1') and pin('motioncard.pwm') == 12000
    if sim:
        good = good and abs(sim.pins()['pwm'] - 32768) < 2 and sim.pins()['outputs'] == 1
    check(good, 'M3 S12000: OUT1 on, PWM 50%')
    m.mdi('M5')
    time.sleep(0.2)
    check(not pin('motioncard.out-1') and pin('motioncard.pwm') == 0, 'M5: both off')

    print('4. Touch plate')
    halcmd('unlinkp', 'pyvcp.probe-z')         # we press them ourselves
    halcmd('unlinkp', 'pyvcp.home-z')
    counts = lambda: pin('motioncard.2.position-cmd')
    def press(name, seconds):
        n = pin('mill-helper.result')
        halcmd('sets', name, '1')
        time.sleep(0.2)
        halcmd('sets', name, '0')
        return until(lambda: pin('mill-helper.result') == n + 1, seconds)
    m.mdi('G10 L20 P1 Z3')      # a leftover touch-off
    done = press('probe-z', 40)
    time.sleep(1)
    z = m.poll().joint_actual_position[2]
    above = counts() - TOUCH_AT
    check(done and abs(above - 10) < 0.05, 'touched twice, and stands %.3f mm above the plate' % above)
    check(abs(z - above - 15.15) < 0.003, 'Z0 is under the plate, %.4f mm off' % (z - above - 15.15))
    check(not any(m.s.g5x_offset) and not any(m.s.g92_offset), 'machine coordinates only: no offsets')
    check(pin('ini.2.home') == 0 and pin('ini.2.home_offset') == 0, 'the normal Home is 0 again')
    check(m.mdi('G0 Z20') and m.at(0, 0, 20, 0), 'and moves are absolute')

    print('   Home Z at...')
    at = counts()
    halcmd('sets', 'ask-home-z', '1')
    time.sleep(1)
    halcmd('sets', 'ask-home-z', '0')
    check(dialog('12.7'), 'it asks for the number')
    until(lambda: abs(m.poll().joint_actual_position[2] - 12.7) < 0.001, 5)
    time.sleep(1)
    check(m.at(0, 0, 12.7, 0) and abs(counts() - at) < 0.001, 'Z is %.3f now, and it did not move' % m.poll().joint_actual_position[2])
    m.c.mode(linuxcnc.MODE_MANUAL)
    m.c.wait_complete(2)
    m.c.teleop_enable(0)
    m.c.wait_complete(2)
    m.c.home(2)
    time.sleep(2)
    check(m.at(0, 0, 0, 0) and abs(counts() - at) < 0.001, 'the normal Home makes it 0, and it did not move')

    print('   The probe never touches')
    halcmd('unlinkp', 'comp.0.out')
    halcmd('sets', 'probe-open', '1')
    halcmd('sets', 'probe-z', '1')
    time.sleep(0.2)
    halcmd('sets', 'probe-z', '0')
    time.sleep(1)
    m.c.abort()                 # Esc
    time.sleep(2.5)
    shown = dialog()
    time.sleep(0.5)
    check(shown, 'and it says so')
    check(m.poll().joint_actual_position[2] < 0 and 910 not in m.s.gcodes, 'Z keeps its numbers, and moves are absolute again')
    m.mdi('G90 G0 Z0')

    print('   Probe wire connected while not probing')
    halcmd('sets', 'probe-open', '0')
    check(until(lambda: pin('pyvcp.probe-led'), 1), 'touching: the light comes on')
    check(not pin('motion.probe-input') and m.mdi('G0 X5') and m.at(5, 0, 0, 0), 'and LinuxCNC ignores it: moves work')
    halcmd('net', 'probe-open', 'comp.1.out')
    time.sleep(1)
    raw, probe, light = [set(x) for x in zip(*[(pin('comp.1.out'), pin('motion.probe-input'), pin('pyvcp.probe-led')) for i in range(80)])]
    check(raw == {True, False} and light == {False}, 'noise on the wire: the light stays off')
    check(probe == {False}, 'and LinuxCNC never sees it')
    halcmd('unlinkp', 'comp.1.out')
    halcmd('net', 'probe-open', 'comp.0.out')
    check(m.mdi('G0 X0') and m.at(0, 0, 0, 0), 'back to 0')

    center(m)

    print('   Waiting for the spindle')
    m.start('M3 S12000')
    m.c.wait_complete(5)
    t = time.time()
    m.c.mdi('G1 X5 F1400')
    time.sleep(0.5)
    waiting = pin('pyvcp.spindle-waiting-led') and abs(m.poll().joint_actual_position[0]) < 0.001
    check(waiting and until(lambda: abs(m.poll().joint_actual_position[0]) > 0.01, 11) and 7 < time.time() - t < 9, 'the first cutting move starts after %.1f s' % (time.time() - t))
    m.c.wait_complete(5)
    check(not pin('pyvcp.spindle-waiting-led'), 'the light is off')
    t = time.time()
    m.mdi('G1 X0 F1400')
    check(time.time() - t < 2, 'the next one starts straight away')
    m.mdi('M5')

    print('5. E-stop button while moving')
    m.start('G0 X40 Y20')
    time.sleep(0.6)
    halcmd('sets', 'estop-released', '0')
    check(m.off_within(0.5), 'the machine goes off')
    check(pin('hal_pi_gpio.pin-12-out'), 'pulse on the power-off relay')
    check(until(lambda: m.poll().task_state == linuxcnc.STATE_ESTOP, 1), 'LinuxCNC shows e-stop')
    check(until(lambda: pin('motioncard.state') == 1, 1) and pin('motioncard.last-fault') == 0, 'the card slowed down and stands still')
    m.on()
    check(not pin('motion.motion-enabled'), "can't switch on while it is pressed")
    check(not pin('pyvcp.estop-released-led') and pin('pyvcp.card-ok-led'), 'panel: only the e-stop light is red')
    halcmd('sets', 'estop-released', '1')
    time.sleep(0.5)
    check(not pin('motion.motion-enabled'), 'released: stays off')
    check(m.on() and m.mdi('G0 X0 Y0') and m.at(0, 0, 0, 0), 'reset, on, and back to 0')

    print('   E-stop button with the spindle on, while LinuxCNC (milltask) hangs')
    m.mdi('M3 S12000')
    time.sleep(0.2)
    was_on = pin('motioncard.out-1')
    task = int(subprocess.check_output(['pidof', '-s', 'milltask']))
    os.kill(task, signal.SIGSTOP)
    try:
        halcmd('sets', 'estop-released', '0')
        time.sleep(0.1)
        check(was_on and not pin('motioncard.out-1') and pin('motioncard.pwm') == 0, 'OUT1 and PWM go off without its help')
        halcmd('sets', 'estop-released', '1')
        time.sleep(0.1)
        check(not pin('motioncard.out-1') and not pin('motion.motion-enabled'), 'and stay off after releasing the button')
    finally:
        os.kill(task, signal.SIGCONT)
    time.sleep(0.5)
    check(m.on() and not pin('motioncard.out-1'), 'on again: the spindle stays off')

    if sim:
        print('6. Card unplugged while moving')
        m.start('G0 X40 Y20')
        time.sleep(0.6)
        sim.do('unplug 1000')
        check(m.off_within(0.5), 'the machine goes off')
        check(until(lambda: m.poll().task_state == linuxcnc.STATE_ESTOP, 1), 'LinuxCNC shows e-stop')
        check(until(lambda: not pin('pyvcp.card-ok-led'), 0.5), 'panel: the card light is red')
        check(until(lambda: pin('motioncard.ready'), 5) and pin('motioncard.position-lost'), 'the card is back, and says that it lost its position')
        time.sleep(0.3)
        check(not pin('motion.motion-enabled'), 'stays off')
        check(m.on() and m.mdi('G0 X0 Y0') and m.at(0, 0, 0, 0), 'reset and on: works')

    print('7. Auto power-off (2 seconds instead of 5 minutes)')
    m.mdi('G4 P0.1')
    halcmd('setp', 'constant.1.value', '5')
    halcmd('setp', 'constant.0.value', '2')
    check(m.off_within(4) and until(lambda: pin('hal_pi_gpio.pin-12-out'), 0.3), 'the machine goes off, pulse on the power-off relay')


def main():
    if subprocess.call(['pidof', 'rtapi_app', 'milltask'], stdout=open(os.devnull, 'w')) == 0:
        sys.exit('LinuxCNC is already running. Close it first.')
    sim = None
    if not REAL:
        sim = Sim()
    d = make_copy(sim and sim.path)
    log = open(d + '/log', 'w+')
    env = dict(os.environ, DISPLAY=os.environ.get('DISPLAY', ':0'))
    p = subprocess.Popen(['linuxcnc', d + '/config/claude-mill.ini'], stdout=log, stderr=log, stdin=open(os.devnull), env=env)
    try:
        def up():
            if p.poll() is not None:
                raise RuntimeError('LinuxCNC did not start')
            try:
                linuxcnc.stat().poll()
                return pin('motioncard.connected')
            except (linuxcnc.error, subprocess.CalledProcessError, ValueError):
                return False
        if not until(up, 30):
            raise RuntimeError('LinuxCNC did not start')
        tests(Mill(), sim, log)
    except Exception as e:
        failed.append(repr(e))
        print('   FAIL  %r' % e)
    print('8. Closing')
    if p.poll() is None:
        subprocess.call(['axis-remote', '--quit'], stdout=log, stderr=log, env=env)
    check(until(lambda: p.poll() is not None, 20), 'LinuxCNC closes')
    if sim:
        x = sim.pins()
        check(x['outputs'] == 0 and x['pwm'] == 0 and x['state'] in (0, 1), 'outputs off, card at rest')
        sim.close()
    if failed:
        log.flush()
        print('---- LinuxCNC says ----\n' + open(d + '/log').read()[-5000:])
        print('files are in ' + d)
    else:
        shutil.rmtree(d)
    print('%d FAILED' % len(failed) if failed else 'All good')
    sys.exit(len(failed) > 0)


class Sim:
    def __init__(self):
        self.path = tempfile.mkdtemp(prefix='simcard-') + '/card'
        self.p = subprocess.Popen([BUILD + '/simcard', self.path], stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def do(self, command):
        self.p.stdin.write((command + '\n').encode())
        self.p.stdin.flush()

    def pins(self):
        self.do('print')
        f = [int(x) for x in self.p.stdout.readline().split()]
        return dict(pulses=f[:4], outputs=f[5], pwm=f[6], state=f[7])

    def close(self):
        self.p.stdin.close()
        self.p.wait()


main()
