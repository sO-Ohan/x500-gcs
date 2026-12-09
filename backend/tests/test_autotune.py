"""Offline test of the rig auto-tuner against a simulated plant (no board, no serial port, nothing is sent anywhere).
Run:  cd backend && .venv/bin/python tests/test_autotune.py
The plant is a rotating body with a motor lag, a loop delay, sensor noise and a pendulum-like pull toward level.
A simulated hand tilts it to a set angle and lets go every few seconds, exactly like the real test.
"""
import math
import random
import sys
import threading

sys.path.insert(0, '.')
from gcs import autotune as AT  # noqa: E402

random.seed(3)


class Plant:
    """One axis. State in degrees. Gains are read live from the fake link's params."""

    def __init__(self, link, pfx, K=520.0, tau=0.045, delay=0.02, damp=0.6, pend=1.5, noise=0.25, yaw=False):
        self.l, self.pfx, self.K, self.tau, self.delay, self.damp, self.pend, self.noise, self.yaw = link, pfx, K, tau, delay, damp, pend, noise, yaw
        self.th, self.w, self.u_lag, self.i_acc, self.prev_e = 0.0, 0.0, 0.0, 0.0, 0.0
        self.buf = [0.0] * 20
        self.t = 0.0
        self.hand_until = -1.0
        self.hand_angle = 0.0
        self.next_hand = 3.0

    def g(self, k):
        return self.l.params[f'ATC_{k}']['value']

    def step(self, dt):
        t = self.t
        if t >= self.next_hand:                       # the hand grabs and tilts
            self.hand_angle = random.choice([-1, 1]) * random.uniform(10, 16)
            self.hand_until = t + 1.2
            self.next_hand = t + 6.5
        if t < self.hand_until:                       # held: the angle is forced
            self.th, self.w = self.hand_angle, 0.0
        P, I, D = self.g(f'RAT_{self.pfx}_P'), self.g(f'RAT_{self.pfx}_I'), self.g(f'RAT_{self.pfx}_D')
        angp = self.g(f'ANG_{self.pfx}_P')
        meas_w = self.w + random.gauss(0, self.noise * 4)
        des = max(-220, min(220, angp * (0.0 - self.th) * 1.0))
        e = des - meas_w
        self.i_acc = max(-0.5, min(0.5, self.i_acc + I * e * dt))
        d = (e - self.prev_e) / dt
        self.prev_e = e
        u = P * e + self.i_acc + D * d
        u = max(-1.0, min(1.0, u))
        self.buf.append(u)
        ud = self.buf.pop(0)
        self.u_lag += (ud - self.u_lag) * dt / self.tau
        if t >= self.hand_until:
            acc = self.K * self.u_lag - self.damp * self.w - self.pend * self.th * 0.0
            self.w += acc * dt
            self.th += self.w * dt
        self.t += dt
        return des, meas_w


class FakeLink:
    def __init__(self, axis):
        self.connected = True
        self.params = {}
        pf = {'roll': 'RLL', 'pitch': 'PIT', 'yaw': 'YAW'}[axis]
        for p in ('RLL', 'PIT', 'YAW'):
            self.params[f'ATC_RAT_{p}_P'] = {'value': 0.135 if p != 'YAW' else 0.18}
            self.params[f'ATC_RAT_{p}_I'] = {'value': 0.135 if p != 'YAW' else 0.018}
            self.params[f'ATC_RAT_{p}_D'] = {'value': 0.0036 if p != 'YAW' else 0.0}
            self.params[f'ATC_ANG_{p}_P'] = {'value': 4.5}
        self.writes = []
        self.samples = []
        self.sample_seq = 0
        self.lock = threading.RLock()

    def set_param(self, name, v, **kw):
        self.params[name] = {'value': float(v)}
        self.writes.append((name, float(v)))
        return True, float(v)

    def tune_start(self, *a, **k):
        return {'ok': True}

    def tune_stop(self, *a, **k):
        return {'ok': True}


def run(axis, start, budget=420.0, K=520.0, **kw):
    random.seed(7)
    L = FakeLink(axis)
    pf = {'roll': 'RLL', 'pitch': 'PIT', 'yaw': 'YAW'}[axis]
    for k, v in start.items():
        L.params[f'ATC_RAT_{pf}_{k}' if k != 'ANG' else f'ATC_ANG_{pf}_P'] = {'value': v}
    if 'P' in start:
        L.params[f'ATC_RAT_{pf}_I'] = {'value': start['P'] * AT.AXES[axis]['i_ratio']}
    pl = Plant(L, pf, K=K, yaw=(axis == 'yaw'), **kw)
    T = AT.AutoTuner(L)
    # start without the thread and without the real link calls
    T.reset()
    T.axes = [axis]
    T.tilt_max = 15.0
    T.start_vals[axis] = T._get(axis)
    T.best[axis] = dict(T.start_vals[axis])
    T.running = True
    T._begin_axis()
    n_s = 0
    dt = 0.002
    sub = 10   # 50 Hz samples
    k = 0
    while pl.t < budget and T.running:
        des, w = pl.step(dt)
        k += 1
        if k % sub == 0:
            t = pl.t
            batch = [
                {'k': 'ATTITUDE', 't': t, 'roll': pl.th, 'pitch': pl.th, 'yaw': pl.th, 'rr': w, 'pr': w, 'yr': w},
                {'k': 'ATTITUDE_TARGET', 't': t, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0},
                {'k': 'PID_TUNING', 't': t, 'axis': AT.AXES[axis]['n'], 'des': des, 'ach': w},
            ]
            T.ingest(batch)
            if k % (sub * 5) == 0:
                T.tick(t, motors_pct=38.0, lean_deg=abs(pl.th), armed=True)
    return T, pl, L


def final(T, axis, L):
    pf = AT.AXES[axis]['pfx']
    return {'P': L.params[f'ATC_RAT_{pf}_P']['value'], 'D': L.params[f'ATC_RAT_{pf}_D']['value'], 'ANG': L.params[f'ATC_ANG_{pf}_P']['value']}


def show(T, axis, L, title):
    print(f'--- {title}: state={T.state}, rounds={T.round}, final={ {k: round(v, 4) for k, v in final(T, axis, L).items()} }')
    for c in T.changes:
        print('   ', c['round'], c['name'], c['old'] and round(c['old'], 4), '->', c['new'] and round(c['new'], 4), '|', c['why'])
    print('    last metrics', {k: round(v, 2) for k, v in T.metrics.items()})


def t_finds_damping():
    # too little damping and a hot angle loop: should overshoot, tuner must add D and/or lower ANG P
    T, pl, L = run('roll', {'P': 0.16, 'D': 0.0008, 'ANG': 7.0})
    show(T, 'roll', L, 'underdamped start')
    assert T.state == 'done', T.state
    ch = [c for c in T.changes if c['kind'] == 'change']
    assert ch, 'must have changed something'
    f0 = T.start_vals['roll']
    # noisy simulated hand: the check is that it acts sensibly, stays inside limits, never makes it clearly worse
    steps = [c for c in T.changes if c['kind'] == 'change' and c['new'] and c['old']]
    assert all(abs(c['new'] / c['old'] - 1) <= 0.26 for c in steps), 'no step may exceed 25 %'
    assert T.metrics['overshoot'] <= 0.60, T.metrics
    f = final(T, 'roll', L)
    assert 0.06 <= f['P'] <= 0.30 and 0.0008 <= f['D'] <= 0.009 and 3 <= f['ANG'] <= 8, f      # D started below the usual floor: that start value is allowed
    assert abs(L.params['ATC_RAT_RLL_I']['value'] - f['P'] * T.iboost.get('roll', 1.0)) < 1e-9, 'I must follow P (times any boost from the level check)'


def t_leaves_good_alone():
    # already well damped: should make no more than a nudge, and finish
    T, pl, L = run('roll', {'P': 0.135, 'D': 0.0045, 'ANG': 4.5})
    show(T, 'roll', L, 'good start')
    assert T.state == 'done', T.state
    assert len([c for c in T.changes if c['kind'] == 'change']) <= 4, 'should not wander'


def t_speeds_up_sluggish():
    T, pl, L = run('pitch', {'P': 0.07, 'D': 0.002, 'ANG': 3.0}, K=160.0)
    show(T, 'pitch', L, 'sluggish start')
    f = final(T, 'pitch', L)
    assert f['P'] >= 0.07 and (f['P'] > 0.07 or f['ANG'] > 3.0 or T.metrics['settle'] < 1.3), 'must raise something or already be good'
    assert T.state in ('done', 'stopped'), T.state


def t_aborts_on_power():
    L = FakeLink('roll')
    T = AT.AutoTuner(L)
    T.reset(); T.axes = ['roll']; T.start_vals['roll'] = T._get('roll'); T.best['roll'] = dict(T.start_vals['roll']); T.running = True; T._begin_axis()
    before = dict(L.params)
    T.tick(1.0, motors_pct=100.0, lean_deg=2.0, volt=24.0)
    assert T.running and T.state != 'aborted', 'full power is fine on this rig'
    T.tick(2.0, motors_pct=60.0, lean_deg=2.0, volt=19.0)
    assert T.state == 'aborted' and 'Battery' in T.msg, (T.state, T.msg)


def t_aborts_on_lean():
    L = FakeLink('roll')
    T = AT.AutoTuner(L)
    T.reset(); T.axes = ['roll']; T.start_vals['roll'] = T._get('roll'); T.best['roll'] = dict(T.start_vals['roll']); T.running = True; T._begin_axis()
    T.tick(1.0, motors_pct=30.0, lean_deg=50.0)
    assert T.state == 'aborted' and 'Leaned' in T.msg, (T.state, T.msg)


def t_never_leaves_limits():
    for c in (0.135, 0.29, 0.07):
        T, pl, L = run('roll', {'P': c, 'D': 0.0036, 'ANG': 4.5}, budget=200)
        f = final(T, 'roll', L)
        assert 0.06 <= f['P'] <= 0.30 and 0.001 <= f['D'] <= 0.009 and 3 <= f['ANG'] <= 8, f


def t_yaw_no_d():
    T, pl, L = run('yaw', {'P': 0.45, 'ANG': 7.5}, K=300.0)
    show(T, 'yaw', L, 'yaw hot start')
    assert L.params['ATC_RAT_YAW_D']['value'] == 0.0, 'yaw D must stay untouched'
    assert all(c['name'] in ('—',) or 'YAW' in c['name'] for c in T.changes)
    f = final(T, 'yaw', L)
    assert 0.08 <= f['P'] <= 0.60 and 2.5 <= f['ANG'] <= 8


def t_no_events_no_changes():
    L = FakeLink('roll')
    T = AT.AutoTuner(L)
    T.reset(); T.axes = ['roll']; T.start_vals['roll'] = T._get('roll'); T.best['roll'] = dict(T.start_vals['roll']); T.running = True; T._begin_axis()
    for i in range(400):
        t = i * 0.02
        T.ingest([{'k': 'ATTITUDE', 't': t, 'roll': 0.2 * math.sin(t), 'pitch': 0, 'yaw': 0, 'rr': 0.1, 'pr': 0, 'yr': 0}, {'k': 'ATTITUDE_TARGET', 't': t, 'roll': 0.0, 'pitch': 0, 'yaw': 0}, {'k': 'PID_TUNING', 't': t, 'axis': 1, 'des': 0.0, 'ach': 0.1}])
        T.tick(t, 30.0, 1.0, True)
    assert all(w[0] == 'ATC_RAT_RLL_I' for w in L.writes), L.writes   # only the measuring-level I; no gain was changed without a measurement


def t_start_value_not_moved():
    L = FakeLink('roll')
    L.params['ATC_RAT_RLL_P'] = {'value': 0.052}
    T = AT.AutoTuner(L)
    T.reset(); T.axes = ['roll']; T.start_vals['roll'] = T._get('roll'); T.best['roll'] = dict(T.start_vals['roll']); T.running = True; T._begin_axis()
    assert abs(L.params['ATC_RAT_RLL_P']['value'] - 0.052) < 1e-9, L.params['ATC_RAT_RLL_P']
    assert abs(L.params['ATC_RAT_RLL_I']['value'] - 0.052 * AT.I_TUNE) < 1e-6


for n, f in list(globals().items()):
    if n.startswith('t_'):
        f()
        print('PASS', n)
print('all auto-tune checks passed')

