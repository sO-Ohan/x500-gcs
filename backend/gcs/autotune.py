"""Rig auto-tuner: watches how the drone recovers after you tilt it, then nudges the gains until the recovery is clean
and the drone ends dead level.

What it is
  A closed-loop, rule-based search ("measure, change one gain a little, measure again, keep it only if better").
  Each time you tilt the drone on the rig and let go, the response is scored (overshoot, rings, settling time, shaking).
  After 3 measurements it changes ONE thing by at most 25 %, waits, measures again. A change that did not help by at
  least 8 % is taken back and that gain is not pushed again; the tuner moves on to the next gain (D, then Angle P, then P).
  It keeps the best set and stops when two rounds in a row look good or nothing more helps.
  Then it checks the finish: with I back at its normal strength the drone must settle within 1.2 degrees of level
  after a tilt. If it does not, I is raised a little (up to 2x) until it does.

  While it measures it keeps I small (a hand holding the drone tilted winds I up, and the stored push then throws the
  drone past level, which looks exactly like overshoot).

What it never does
  It never arms, never touches the throttle or the sticks, never sends motor commands. The only things it writes are
  the rate gains (P, I, D) and the angle P of the axis being tuned, every write is limited to a safe range, and a gain
  you start with is never moved before a measurement says so.
  It stops by itself (and restores the best gains) if the pack drops below 19.8 V, the drone leans past the rig limit,
  the shaking gets violent, or the link is lost. It pauses while the board is in a failsafe mode.

Why not ArduPilot's AutoTune: that one twitches the drone in free flight; it cannot run on a rig.
"""
from __future__ import annotations

import logging
import math
import statistics
import threading
import time

log = logging.getLogger("autotune")

AXES = {
    "roll": {"pfx": "RLL", "n": 1, "i_ratio": 1.0, "has_d": True, "wrap": False, "min_deg": 6.0, "limits": {"P": (0.06, 0.30), "D": (0.0010, 0.0090), "ANG": (3.0, 8.0)}},
    "pitch": {"pfx": "PIT", "n": 2, "i_ratio": 1.0, "has_d": True, "wrap": False, "min_deg": 6.0, "limits": {"P": (0.06, 0.30), "D": (0.0010, 0.0090), "ANG": (3.0, 8.0)}},
    # yaw: no D term, I is a tenth of P, a "tilt" is a twist about the vertical axis
    "yaw": {"pfx": "YAW", "n": 3, "i_ratio": 0.1, "has_d": False, "wrap": True, "min_deg": 12.0, "limits": {"P": (0.08, 0.60), "ANG": (2.5, 8.0)}},
}
LIMITS = AXES["roll"]["limits"]
STEP = 0.10                 # normal change size
MAX_STEP = 0.25             # for a clear problem (ringing, wobble)
IMPROVE = 0.92              # a change must lower the score to this fraction of before to count as help
EVENT_MIN_DEG = 6.0         # a tilt smaller than this is not scored
WINDOW_S = 2.5              # how long after the let-go we watch
EVENTS_PER_ROUND = 3
I_TUNE = 0.25               # while measuring, I is this fraction of P (see the note above)
I_BOOST_MAX = 2.0
HOLD_OK_DEG = 1.2           # the drone must end this close to level
SETTLE_WAIT = 1.0           # ignore events this soon after a gain change
MAX_ROUNDS_PER_AXIS = 12
SHAKE_RMS = 10.0            # deg/s of high-frequency gyro buzz that counts as shaking
SHAKE_ABORT = 40.0
MIN_PACK_V = 19.8           # same as MOT_BAT_VOLT_MIN; the rig takes full throttle, so the pack is the only power limit
OK_MODES = ("STABILIZE", "ALT_HOLD", "ACRO", "SPORT", "DRIFT")


# ----------------------------------------------------------------------------------------- pure analysis
def _hold(series, t):
    """Value of a step-held (t, v) series at time t (series sorted)."""
    lo, hi = 0, len(series) - 1
    if hi < 0:
        return None
    if t <= series[0][0]:
        return series[0][1]
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if series[mid][0] <= t:
            lo = mid
        else:
            hi = mid - 1
    return series[lo][1]


def angle_error(att, tgt, wrap=False):
    """att, tgt: lists of (t, deg). Returns [(t, actual - target)] on the attitude timestamps (wrapped to +-180 for yaw)."""
    out = []
    for t, a in att:
        g = _hold(tgt, t)
        if g is not None:
            e = a - g
            if wrap:
                e = (e + 180.0) % 360.0 - 180.0
            out.append((t, e))
    return out


def find_events(err, min_deg=EVENT_MIN_DEG, window=WINDOW_S):
    """Find 'tilt and let go' events in an error series. Returns list of dicts with the scored response.
    An event starts when |error| falls through half of its recent peak (the hand let go); the next `window` seconds are scored."""
    ev = []
    n = len(err)
    i = 0
    last_end = -1e9
    while i < n:
        t, e = err[i]
        j = i
        while j > 0 and t - err[j - 1][0] <= 1.5:
            j -= 1
        peak = max(err[j:i + 1], key=lambda x: abs(x[1]))[1]
        if abs(peak) >= min_deg and abs(e) <= 0.5 * abs(peak) and e * peak >= -0.5 * abs(peak) and t - last_end > window + 0.5:
            held = [x for x in err[j:i + 1] if abs(x[1]) >= 0.5 * abs(peak)]
            if len(held) >= 8 and t - err[j][0] > 0.05:
                end = t + window
                seg = [x for x in err[i:] if x[0] <= end]
                if seg and seg[-1][0] >= end - 0.2:
                    s0 = 1.0 if peak > 0 else -1.0
                    over = max(0.0, max(-s0 * x[1] for x in seg)) / abs(peak)
                    state, cross = 0, 0
                    for _, v in seg:                      # zero crossings with a 1 degree dead band
                        if v > 1.0 and state != 1:
                            cross += (state == -1)
                            state = 1
                        elif v < -1.0 and state != -1:
                            cross += (state == 1)
                            state = -1
                    band = max(1.5, 0.1 * abs(peak))
                    out_t = [x[0] for x in seg if abs(x[1]) > band]
                    settle = (max(out_t) - t) if out_t else 0.0
                    rise = next((x[0] - t for x in seg if x[0] > t and abs(x[1]) < 0.15 * abs(peak)), window)
                    tail = [abs(x[1]) for x in seg if x[0] >= end - 0.8]
                    offset = statistics.median(tail) if tail else 0.0           # how far from level it finally rests
                    clean = max(abs(x[1]) for x in seg[3:]) <= abs(peak) * 1.05 if len(seg) > 6 else False   # not pushed again
                    ev.append({"t": t, "peak": peak, "overshoot": over, "crossings": cross, "settle": min(settle, window), "rise": min(rise, window), "offset": offset, "clean": clean})
                    last_end = end
                    i = next((k for k in range(i, n) if err[k][0] > end), n)
                    continue
        i += 1
    return [e for e in ev if e["clean"]]


def shake_stats(rates):
    """(size, frequency) of the steady buzz in the gyro rate [(t, deg/s)]: what is left after removing the slow part.
    Size is robust (median absolute deviation), so the one-off jolt of a tilt-and-release does not count, only a steady buzz does.
    Frequency comes from the zero crossings of that residue (Hz)."""
    if len(rates) < 40:
        return 0.0, 0.0
    err = [r for _, r in rates]
    k = 5
    hf = [err[i] - sum(err[i - k:i + k + 1]) / (2 * k + 1) for i in range(k, len(err) - k)]
    if not hf:
        return 0.0, 0.0
    med = statistics.median(hf)
    sigma = 1.4826 * statistics.median(abs(x - med) for x in hf)
    band = max(0.5, 0.4 * sigma)
    cross, st = 0, 0
    for v in hf:
        if v > band and st != 1:
            cross += (st == -1)
            st = 1
        elif v < -band and st != -1:
            cross += (st == 1)
            st = -1
    span = rates[-1][0] - rates[0][0]
    return sigma, (cross / (2 * span) if span > 0 else 0.0)


def shake_rms(rates):
    return shake_stats(rates)[0]


def score(m):
    """Lower is better. Overshoot, ringing and slowness all cost."""
    return 100 * m["overshoot"] + 15 * min(m["crossings"], 4) + 20 * m["settle"] + 10 * m["rise"] + 1 * m.get("shake", 0)


def decide(m, cur, axis="roll", ex=frozenset()):
    """Pick the next single change from the round's median metrics.
    cur = {'P','D','ANG'}; ex = gains already tried without help (not pushed again).
    Returns (key, new_value, plain_reason); None when it looks good; ("stop", None, why) when there is a problem but nothing left to try."""
    lim = AXES[axis]["limits"]
    clamp = lambda k, v: max(lim[k][0], min(lim[k][1], v))

    def pick(options):
        for key, fac, why in options:
            if key in ex or key not in cur or key not in lim:
                continue
            new = clamp(key, cur[key] * fac)
            if abs(new - cur[key]) > 1e-9 * max(1.0, abs(cur[key])):
                return key, new, why
        return ("stop", None, "Nothing left to try on this axis")

    if m["shake"] > SHAKE_RMS:
        hz = m.get("shake_hz", 0.0)
        if axis != "yaw" and hz and hz <= 14.0:
            return pick([("D", 1 + MAX_STEP, "Slow wobble: more damping (D)"), ("P", 1 - STEP, "Shaking: less P"), ("ANG", 1 - STEP, "Shaking: gentler return (Angle P)")])
        if axis != "yaw":
            return pick([("D", 1 - 0.15, "Fast buzz: less D"), ("P", 1 - STEP, "Shaking: less P")])
        return pick([("P", 1 - STEP, "Shaking: less P")])
    ringing = m["crossings"] >= 3 or m["overshoot"] > 0.40
    over = ringing or m["overshoot"] > 0.20 or m["crossings"] >= 2
    if over:
        st = MAX_STEP if ringing else STEP
        if axis == "yaw":
            return pick([("ANG", 1 - STEP, "Turns past the mark: gentler return (Angle P)"), ("P", 1 - STEP, "Turns past the mark: less P")])
        return pick([("D", 1 + st, "Swings past level: more damping (D)"), ("ANG", 1 - STEP, "Swings past level: gentler return (Angle P)"), ("P", 1 - STEP, "Swings past level: less P")])
    slow = (m["settle"] > 1.6 or m["rise"] > 1.2) if axis == "yaw" else (m["settle"] > 1.3 or m["rise"] > 0.9)
    if slow:
        return pick([("P", 1 + STEP, "Slow to return: more push (P)"), ("ANG", 1 + STEP, "Slow to return: firmer return (Angle P)")])
    return None


# ----------------------------------------------------------------------------------------- the tuner
class AutoTuner:
    def __init__(self, link) -> None:
        self.link = link
        self.lock = threading.Lock()
        self.thread: threading.Thread | None = None
        self.on_write = None        # (name, old, new, ok) -> None, set by the server to log every change
        self.on_finish = None       # () -> None, called once when a whole run completes
        self.reset()

    def reset(self) -> None:
        self.running = False
        self.state = "idle"            # idle | waiting | measuring | done | stopped | aborted
        self.msg = "Ready"
        self.axes = ["roll", "pitch"]
        self.ai = 0
        self.round = 0
        self.tilt_max = 40.0
        self.start_vals: dict = {}
        self.lims: dict = {}
        self.best: dict = {}
        self.best_score: float | None = None
        self.cur_score: float | None = None     # score of the state the board is in now
        self.changes: list = []
        self.metrics: dict = {}
        self.events_have = 0
        self.good_streak = 0
        self.worse_count = 0
        self.stall: dict = {}
        self.exhausted: set = set()
        self.verify = 0                # 0 = tuning, >0 = checking that it ends level (count of checks done + 1)
        self.iboost: dict = {}
        self.last_change_t = 0.0
        self.seq = 0
        self.att: list = []
        self.tgt: list = []
        self.rate: list = []
        self.round_events: list = []
        self.last_event_t = 0.0
        self.pending: dict | None = None
        self.result: dict = {}
        self.motor_max = 0.0
        self.stop_flag = False
        self.write_fail = 0

    # ---- params
    def _name(self, axis, key):
        p = AXES[axis]["pfx"]
        return {"P": f"ATC_RAT_{p}_P", "I": f"ATC_RAT_{p}_I", "D": f"ATC_RAT_{p}_D", "ANG": f"ATC_ANG_{p}_P"}[key]

    def _get(self, axis):
        v = {}
        for k in (("P", "D", "ANG") if AXES[axis]["has_d"] else ("P", "ANG")):
            x = self.link.params.get(self._name(axis, k), {}).get("value")
            if x is None:
                raise RuntimeError(f"parameter {self._name(axis, k)} is not loaded yet")
            v[k] = float(x)
        xi = self.link.params.get(self._name(axis, "I"), {}).get("value")
        v["I"] = float(xi) if xi is not None else v["P"] * AXES[axis]["i_ratio"]
        return v

    def _lims(self, axis):
        """Safe range per gain, widened to include the value the axis started with (a start value is never silently moved)."""
        if axis not in self.lims:
            base = AXES[axis]["limits"]
            sv = self.start_vals.get(axis, {})
            self.lims[axis] = {k: (min(lo, sv.get(k, lo)), max(hi, sv.get(k, hi))) for k, (lo, hi) in base.items()}
        return self.lims[axis]

    def _write(self, axis, vals, i_mode="tune"):
        """Write P, I (follows P), D (roll/pitch only) and ANG for an axis. Returns True when the board confirmed every one.
        i_mode: tune = I at the measuring level, final = I at its normal ratio (times any boost), orig = the I the session started with."""
        cfg, ok = AXES[axis], True
        keys = ("P", "I", "D", "ANG") if cfg["has_d"] else ("P", "I", "ANG")
        for k in keys:
            if k == "I":
                if i_mode == "orig" and "I" in vals:
                    v, lo, hi = vals["I"], 0.0, 1.0
                else:
                    f = cfg["i_ratio"] * (I_TUNE if (i_mode == "tune" and cfg["has_d"]) else self.iboost.get(axis, 1.0))
                    pl = self._lims(axis)["P"]
                    v, lo, hi = vals["P"] * f, pl[0] * f, pl[1] * f * (I_BOOST_MAX if i_mode == "final" else 1.0)
            else:
                v = vals[k]
                lo, hi = self._lims(axis)[k]
            v = float(max(lo, min(hi, v)))
            cur = self.link.params.get(self._name(axis, k), {}).get("value")
            if cur is not None and abs(float(cur) - v) <= 1e-9 + 1e-6 * abs(v):
                continue                                   # already there: no needless write
            r = False
            for attempt in range(3):                       # a busy radio link can lose a confirmation; try again
                r, _ = self.link.set_param(self._name(axis, k), v)
                if r:
                    break
                time.sleep(0.5)
            if self.on_write:
                try:
                    self.on_write(self._name(axis, k), cur, v, r)
                except Exception:  # noqa: BLE001
                    log.exception("on_write")
            ok = ok and r
        return ok

    # ---- control
    def start(self, tilt_max: float = 40.0, axes=("roll", "pitch")) -> dict:
        if self.running:
            return self.status()
        L = self.link
        if not L.connected:
            raise RuntimeError("autopilot not connected")
        self.reset()
        self.axes = [a for a in axes if a in AXES]
        self.tilt_max = max(5.0, min(60.0, tilt_max))
        for a in self.axes:
            self.start_vals[a] = self._get(a)
            self.best[a] = dict(self.start_vals[a])
            self.iboost[a] = 1.0
        dev = str(getattr(L, "device", "") or "")
        slow = any(w in dev for w in ("ttyUSB", "FTDI", "CP210", "CH340", "SiK"))
        try:
            L.tune_start(0, 20 if slow else 50, pid=False)      # attitude + target only; PID_TUNING is not needed and would flood a radio link
        except TypeError:
            L.tune_start(0, 20 if slow else 50)
        self.seq = L.sample_seq
        self.running = True
        self.state = "waiting"
        self._begin_axis()
        self.thread = threading.Thread(target=self._loop, daemon=True, name="autotune")
        self.thread.start()
        return self.status()

    def stop(self, why: str = "Stopped", restore_best: bool = True) -> dict:
        self.stop_flag = True
        was = self.running
        self.running = False
        if was and restore_best:
            self._restore_best()
        self.state = "stopped" if self.state not in ("done", "aborted") else self.state
        self.msg = why
        return self.status()

    def revert_all(self) -> dict:
        """Put every gain back to what it was before the session."""
        for a, v in self.start_vals.items():
            self._write(a, v, "orig")
        self.msg = "Gains restored to where you started"
        return self.status()

    def _restore_best(self):
        for a in self.axes:
            try:
                if self.best.get(a):
                    self._write(a, self.best[a], "final")
            except Exception as e:  # noqa: BLE001
                log.warning("restore: %s", e)

    # ---- per-axis flow
    @staticmethod
    def _how(a):
        return {"roll": "tilt left and right about 10°", "pitch": "tilt forward and back about 10°", "yaw": "twist the drone about 20° left or right"}[a]

    @property
    def axis(self):
        return self.axes[self.ai]

    def _begin_axis(self):
        self.round = 0
        self.good_streak = 0
        self.worse_count = 0
        self.stall = {}
        self.exhausted = set()
        self.verify = 0
        self.round_events = []
        self.best_score = None
        self.cur_score = None
        self.metrics = {}
        self.last_change_t = 0.0
        self.pending = None
        self.state = "waiting"
        self.rate = []
        self.att = []
        self.tgt = []
        a = self.axis
        try:
            self._write(a, self._get(a), "tune")       # I down to the measuring level
        except Exception as e:  # noqa: BLE001
            log.warning("set I for measuring: %s", e)
        self.msg = "Arm, raise the throttle to about 50 %, then " + self._how(a) + " and let go. Repeat a few times."

    def _next_axis(self, why):
        try:
            self._write(self.axis, self.best.get(self.axis) or self._get(self.axis), "final")   # I back to its normal ratio, best gains kept
        except Exception as e:  # noqa: BLE001
            log.warning("finalize: %s", e)
        self.result[self.axis] = {"why": why, "final": self._get(self.axis), "start": self.start_vals[self.axis], "offset": self.metrics.get("offset")}
        if self.ai + 1 < len(self.axes):
            self.ai += 1
            self._begin_axis()
        else:
            self.running = False
            self.state = "done"
            self.msg = "Done. Gains are kept."
            if self.on_finish:
                try:
                    self.on_finish()
                except Exception:  # noqa: BLE001
                    log.exception("on_finish")

    # ---- sample intake
    def ingest(self, samples) -> None:
        a = self.axis
        for x in samples:
            k = x["k"]
            if k == "ATTITUDE":
                self.att.append((x["t"], x[a]))
                self.rate.append((x["t"], x[{"roll": "rr", "pitch": "pr", "yaw": "yr"}[a]]))
            elif k == "ATTITUDE_TARGET":
                self.tgt.append((x["t"], x[a]))
        for buf in (self.att, self.tgt, self.rate):
            if buf:
                cut = buf[-1][0] - 12
                while buf and buf[0][0] < cut:
                    buf.pop(0)

    # ---- one analysis step; `now` is sample time (so tests can run faster than real time)
    def tick(self, now: float, motors_pct: float = 0.0, lean_deg: float = 0.0, armed: bool = True, volt: float | None = None, mode: str | None = None) -> None:
        if not self.running:
            return
        self.motor_max = max(self.motor_max, motors_pct)
        if volt is not None and 3 < volt < MIN_PACK_V:
            return self._abort(f"Battery down to {volt:.1f} V: stopped, charge it")
        if lean_deg > self.tilt_max + 5:
            return self._abort(f"Leaned {lean_deg:.0f}°, past the rig limit")
        a = self.axis
        shake, shake_hz = shake_stats(self.rate[-150:])
        if shake > SHAKE_ABORT:
            return self._abort(f"Violent shaking ({shake:.0f} °/s): gains put back")
        if not armed:
            self.state = "waiting"
            self.msg = "Disarmed. Arm and raise the throttle to about 50 %."
            return
        if mode and mode not in OK_MODES:
            self.state = "waiting"
            self.msg = f"The board is in {mode} (a failsafe?). Set Stabilize to continue."
            return
        err = angle_error(self.att, self.tgt, AXES[a]["wrap"])
        evs = [e for e in find_events(err, AXES[a]["min_deg"]) if e["t"] > max(self.last_event_t, self.last_change_t + SETTLE_WAIT)]
        for e in evs:
            self.round_events.append(e)
            self.last_event_t = e["t"] + WINDOW_S
        self.events_have = len(self.round_events)
        self.state = "measuring" if self.round_events else "waiting"
        if self.round_events:
            self.metrics = self._median(self.round_events, shake, shake_hz)
        need = 2 if self.verify else EVENTS_PER_ROUND
        if len(self.round_events) < need:
            k = need - len(self.round_events)
            what = "twist" if a == "yaw" else "tilt"
            if self.verify:
                self.msg = f"Checking it ends dead level: {self._how(a)} and let go ({k} more)"
            elif not self.round_events:
                self.msg = self._how(a).capitalize() + " and let go"
            else:
                self.msg = f"Good. {k} more {what}{'s' if k > 1 else ''}"
            return
        self._finish_round(shake, shake_hz)

    def _median(self, evs, shake, shake_hz=0.0):
        return {"overshoot": statistics.median(e["overshoot"] for e in evs), "crossings": statistics.median(e["crossings"] for e in evs),
                "settle": statistics.median(e["settle"] for e in evs), "rise": statistics.median(e["rise"] for e in evs),
                "offset": statistics.median(e["offset"] for e in evs), "shake": shake, "shake_hz": shake_hz, "n": len(evs)}

    def _note(self, a, key, old, new, why, kind):
        self.changes.append({"round": self.round, "axis": a, "name": self._name(a, key) if key in ("P", "D", "ANG", "I") else "—", "old": old, "new": new, "why": why, "kind": kind})

    def _reset_round(self):
        self.round_events = []
        self.last_change_t = self.last_event_t

    def _finish_round(self, shake, shake_hz=0.0):
        a = self.axis
        m = self._median(self.round_events, shake, shake_hz)
        self.metrics = m
        sc = score(m)
        cur = self._get(a)
        self.round += 1

        # ---- the finish check: does it end dead level with I at its normal strength?
        if self.verify:
            if m["offset"] <= HOLD_OK_DEG:
                self._note(a, "I", None, None, f"Ends within {m['offset']:.1f}° of level", "good")
                return self._next_axis("Looks good and ends level")
            if self.verify >= 4 or self.iboost.get(a, 1.0) >= I_BOOST_MAX:
                self._note(a, "I", None, None, f"Rests {m['offset']:.1f}° off level (friction on the rig?)", "good")
                return self._next_axis(f"Good, but rests about {m['offset']:.1f}° off level")
            self.iboost[a] = min(I_BOOST_MAX, self.iboost.get(a, 1.0) * 1.25)
            old_i = cur["I"]
            self._write(a, self.best[a], "final")
            self._note(a, "I", old_i, self._get(a)["I"], f"Rests {m['offset']:.1f}° off level: more hold (I)", "change")
            self.verify += 1
            self._reset_round()
            self.msg = "Raised I a little. Tilt again to re-check"
            return

        # ---- did the last change help?   better: keep it. flat: keep it but count it. clearly worse: take it back.
        if self.pending is not None:
            p = self.pending
            prev = p["prev_score"] if p["prev_score"] is not None else sc
            key = p["key"]
            reverted = False
            if sc <= prev * 0.97:
                self.stall[key] = 0
                self.worse_count = 0
            elif sc <= prev * 1.10:
                self.stall[key] = self.stall.get(key, 0) + 1          # not helping, not hurting: allow a couple more steps, then give up on this gain
                if self.stall[key] >= 3:
                    self._write(a, self.best[a], "tune")
                    self._note(a, key, p["new"], p["old"], "Three steps without a real gain: taken back", "undo")
                    self.exhausted.add(key)
                    reverted = True
            else:
                self.worse_count += 1
                self._write(a, self.best[a] if self.best_score is not None and prev <= self.best_score * 1.03 else {**cur, key: p["old"]}, "tune")
                self._note(a, key, p["new"], p["old"], "Worse: taken back", "undo")
                self.exhausted.add(key)
                reverted = True
            self.pending = None
            if self.worse_count >= 3:
                return self._next_axis("Found the limit: best gains kept")
            if reverted:                                       # measure the reverted state fresh
                self._reset_round()
                self.cur_score = prev
                self.msg = "That did not help, taken back. Tilt again"
                return
        self.cur_score = sc
        if self.best_score is None or sc <= self.best_score * 0.97:
            self.best_score = sc
            self.best[a] = dict(cur)

        d = decide(m, cur, a, frozenset(self.exhausted))
        if d is None:
            self.good_streak += 1
            self._reset_round()
            if self.good_streak >= 2:
                self.verify = 1                          # tuned: now check the finish with I at full strength
                self._write(a, self.best[a], "final")
                self.round_events = []
                self.msg = f"Tuned. Now checking it ends dead level: {self._how(a)} and let go"
                return
            self.msg = "Looks good. One more check, once more"
            return
        self.good_streak = 0
        key, new, why = d
        if key == "stop" or self.round >= MAX_ROUNDS_PER_AXIS:
            self.verify = 1
            self._write(a, self.best[a], "final")
            self.round_events = []
            self.msg = "Best gains found. Checking it ends dead level: " + self._how(a) + " and let go"
            return
        vals = dict(cur)
        vals[key] = new
        if not self._write(a, vals, "tune"):
            self.write_fail += 1
            if self.write_fail >= 3:
                return self._abort("The autopilot did not confirm a gain change (busy link): gains put back")
            self.msg = "The board did not confirm the change, trying again"
            self._reset_round()
            return
        self.write_fail = 0
        self.pending = {"key": key, "name": self._name(a, key), "old": cur[key], "new": new, "prev_score": self.cur_score}
        self._note(a, key, cur[key], new, why, "change")
        self._reset_round()
        self.msg = why + ". Tilt again"

    def _abort(self, why):
        self.running = False
        self.state = "aborted"
        self.msg = why
        self._restore_best()

    # ---- thread + status
    def _loop(self):
        L = self.link
        while self.running and not self.stop_flag:
            time.sleep(0.2)
            try:
                if not L.connected:
                    self._abort("Lost the link: gains put back when it returns")
                    break
                new = [x for x in list(L.samples) if x["s"] > self.seq]
                if new:
                    self.seq = new[-1]["s"]
                    self.ingest(new)
                snap = L.snapshot()
                sv = snap.get("servo") or [0, 0, 0, 0]
                mp = max(((p - 1000) / 10 if p > 1040 else 0) for p in sv[:4])
                att = snap.get("att") or {}
                lean = math.hypot(att.get("roll", 0), att.get("pitch", 0))
                veh = snap.get("vehicle") or {}
                self.tick(self.att[-1][0] if self.att else time.time(), mp, lean, bool(veh.get("armed")), (snap.get("batt") or {}).get("voltage"), veh.get("mode"))
            except Exception as e:  # noqa: BLE001
                log.exception("autotune")
                self._abort(f"Internal error: {e}")
                break
        try:
            if self.state in ("done", "aborted", "stopped"):
                L.tune_stop()
        except Exception:  # noqa: BLE001
            pass

    def status(self) -> dict:
        return {"running": self.running, "state": self.state, "message": self.msg, "axis": self.axes[self.ai] if self.axes else None,
                "axes": self.axes, "round": self.round, "max_rounds": MAX_ROUNDS_PER_AXIS, "events": self.events_have,
                "events_needed": 2 if self.verify else EVENTS_PER_ROUND, "checking": bool(self.verify),
                "metrics": self.metrics, "changes": self.changes[-12:], "start": self.start_vals, "best": self.best, "result": self.result,
                "good_streak": self.good_streak, "motor_max": round(self.motor_max, 1), "exhausted": sorted(self.exhausted)}
