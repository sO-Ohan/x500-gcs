"""Safety logic of the rig throttle, run against a FAKE board (no hardware, no serial port, nothing is sent anywhere).
Run it yourself:   cd backend && .venv/bin/python tests/test_rig.py
"""
import math
import sys
import threading
import time
import types

sys.path.insert(0, '.')
from gcs.rig import RigControl  # noqa: E402


class Rec:
    def __init__(self):
        self.sent = []
        self.mav = self

    def rc_channels_override_send(self, s, c, *ch):
        self.sent.append(('rc', ch[:4]))


class FakeLink:
    def __init__(self):
        self.connected = True
        self.lock = threading.RLock()
        self.m = Rec()
        self.sysid = 1
        self.compid = 1
        self.params = {'ATC_ANGLE_MAX': {'value': 30.0}, 'RC3_MIN': {'value': 1100.0}, 'RC3_MAX': {'value': 1900.0}, 'RC_OVERRIDE_TIME': {'value': 3.0}}
        self.msgs, self.msg_t, self.log = {}, {}, []
        self.volt, self.roll, self.pitch = 24.5, 0.0, 0.0
        self.tick()

    def tick(self):
        self.msgs['ATTITUDE'] = types.SimpleNamespace(roll=math.radians(self.roll), pitch=math.radians(self.pitch))
        self.msg_t['ATTITUDE'] = time.time()

    def snapshot(self):
        return {'vehicle': {'armed': False}, 'batt': {'voltage': self.volt}}

    def set_mode(self, m):
        self.log.append(('mode', m))

    def set_param(self, n, v):
        self.log.append(('param', n, v))
        self.params[n] = {'value': v}
        return True, v

    def arm(self, a):
        self.log.append(('arm', a))
        return 0

    def kill(self):
        self.log.append(('kill',))
        return 0


def run(name, fn):
    L = FakeLink()
    R = RigControl(L)
    fn(L, R)
    R.enabled = False
    print('PASS', name)


def pump(L, R, secs, thr=None, **kw):
    t0 = time.time()
    while time.time() - t0 < secs:
        L.tick()
        if thr is not None:
            R.command(thr, **kw)
        time.sleep(0.05)


def last(L, i):
    return [x for x in L.m.sent if x[0] == 'rc'][-1][1][i]


def t_ramp_and_cap(L, R):
    R.enable(cap=0.9, tilt_max=15)
    assert R.cap == 0.60, 'cap must clamp to the hard cap'
    R.arm()
    pump(L, R, 0.4, thr=0.6)
    assert 1000 < last(L, 2) < 1500, f'must ramp, got {last(L, 2)}'
    pump(L, R, 2.5, thr=0.6)
    assert abs(last(L, 2) - (1100 + 0.6 * 800)) <= 2, last(L, 2)
    R.command(0.0)
    time.sleep(0.2)
    L.tick()
    assert last(L, 2) == 1000, 'throttle must drop instantly'


def t_dead_man(L, R):
    R.enable(0.4, 15)
    R.arm()
    pump(L, R, 1.5, thr=0.4)
    assert last(L, 2) > 1100
    t0 = time.time()
    while time.time() - t0 < 0.6:     # keep attitude fresh but send no commands
        L.tick()
        time.sleep(0.05)
    assert last(L, 2) == 1000, 'silence must zero the throttle'


def t_silent_disarm(L, R):
    R.enable(0.4, 15)
    R.arm()
    pump(L, R, 0.3, thr=0.3)
    t0 = time.time()
    while time.time() - t0 < 3.0:
        L.tick()
        time.sleep(0.05)
    assert ('arm', False) in L.log and not R.enabled, 'long silence must disarm and end the session'


def t_tilt_trip(L, R):
    R.enable(0.4, 15)
    R.arm()
    pump(L, R, 0.5, thr=0.4)
    L.roll = 25.0
    pump(L, R, 0.4, thr=0.4)
    assert ('kill',) in L.log and not R.enabled and 'lean' in R.reason, R.reason


def t_stale_attitude(L, R):
    R.enable(0.4, 15)
    R.arm()
    t0 = time.time()
    while time.time() - t0 < 1.0:     # attitude is NOT refreshed
        R.command(0.4)
        time.sleep(0.05)
    assert ('kill',) in L.log and not R.enabled, 'stale attitude must trip'


def t_heartbeat(L, R):
    R.enable(0.4, 15)
    R.arm()
    pump(L, R, 0.3, thr=0.3)
    L.connected = False
    time.sleep(0.2)
    assert not R.enabled and 'heartbeat' in R.reason


def t_battery(L, R):
    R.enable(0.4, 15)
    R.arm()
    pump(L, R, 0.3, thr=0.3)
    L.volt = 18.0
    pump(L, R, 0.3, thr=0.3)
    assert ('kill',) in L.log and not R.enabled


def t_stick_limit(L, R):
    R.enable(0.4, 15)
    R.arm()
    pump(L, R, 0.3, thr=0.3, roll=1.0)          # a full roll command must stay inside the rig travel
    assert 1500 < last(L, 0) <= 1500 + 500 * 0.4 + 1, last(L, 0)


def t_enable_refuses_without_battery(L, R):
    L.volt = 5.0
    try:
        R.enable(0.4, 15)
    except RuntimeError:
        return
    raise AssertionError('must refuse without a battery')


def t_param_restore_and_release(L, R):
    R.enable(0.4, 15)
    assert ('param', 'RC_OVERRIDE_TIME', 0.5) in L.log
    R.disable('test')
    assert ('param', 'RC_OVERRIDE_TIME', 3.0) in L.log
    assert L.m.sent[-1] == ('rc', (0, 0, 0, 0)), 'override must be released'


for n, f in list(globals().items()):
    if n.startswith('t_'):
        run(n, f)
print('all rig safety checks passed')
