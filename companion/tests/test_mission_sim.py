import math, numpy as np, pytest
from x500c import config
from x500c.sim import World, run

cfg = config.load()


def landed_error(world, mid):
    mx, my = world.markers[mid]
    return math.hypot(world.x - mx, world.y - my)


def switch_script(t):
    # (CH6, CH7). CH6 = ordinary mode switch (irrelevant here). CH7 3-position: LOW for 2 s (must be seen OFF), then MIDDLE = autonomous.
    return (1000, 1000 if t < 2.0 else 1500)


def test_finds_and_lands_on_marker():
    w = World(markers={102: (8.0, 0.5)}, seed=1)
    m, w, info = run(cfg, w, start=(1.0, 0.0, 0.0), rc=switch_script)
    assert m.state in ("LEG_WAIT", "DONE", "LANDING", "LEG_DONE"), (m.state, m.log[-6:])
    assert landed_error(w, 102) < 0.15, landed_error(w, 102)
    assert info["max_speed"] < 0.45
    assert w.min_wall > 0.6, w.min_wall


@pytest.mark.parametrize("seed", range(8))
def test_random_starts_and_markers(seed):
    rng = np.random.default_rng(100 + seed)
    start = (float(rng.uniform(1.0, 3.0)), float(rng.uniform(-1.5, 1.5)), 0.0)
    marker = (float(rng.uniform(4.0, 8.5)), float(rng.uniform(-1.8, 1.8)))
    w = World(markers={102: marker}, seed=seed)
    m, w, info = run(cfg, w, start=start, rc=switch_script)
    assert m.state in ("LEG_WAIT", "DONE"), (m.state, m.log[-6:], start, marker)
    assert landed_error(w, 102) < 0.15, (landed_error(w, 102), start, marker)
    assert w.min_wall > 0.6, (w.min_wall, start, marker)


def test_marker_absent_lands_safely():
    w = World(markers={}, seed=3)
    m, w, info = run(cfg, w, start=(1.0, 0.0, 0.0), rc=switch_script, max_s=900)
    assert any("not found" in l for l in m.log), m.log[-6:]
    assert w.min_wall > 0.6 and not w.armed


def test_trigger_must_be_seen_off_first():
    w = World(seed=4)
    m, w, info = run(cfg, w, start=(1.0, 0.0, 0.0), rc=lambda t: (1000, 1500), max_s=20)
    assert m.state == "IDLE" and w.z_up == 0.0         # CH6 was high from the start: never launches


def test_engages_guided_before_takeoff():
    w = World(markers={102: (8.0, 0.5)}, seed=8)
    kinds = []
    def hook(t, m, w, out):
        if out.kind != "none" and out.kind != "vel": kinds.append((out.kind, out.arg))
    run(cfg, w, start=(1.0, 0.0, 0.0), rc=switch_script, hook=hook, max_s=12)
    assert kinds[0][0] == "mode" and kinds[0][1] == 4 and kinds[1][0] == "takeoff", kinds[:4]


def test_ch7_high_is_instant_manual_takeover():
    w = World(markers={102: (8.0, 0.5)}, seed=5)
    after = []
    def rc(t): return (1000, 1000 if t < 2 else (2000 if t > 30 else 1500))
    def hook(t, m, w, out):
        if t > 30.5: after.append(out.kind)
    m, w, info = run(cfg, w, start=(1.0, 0.0, 0.0), rc=rc, hook=hook, max_s=60)
    assert m.state in ("PAUSED", "MANUAL")             # while searching, CH7 HIGH now PAUSES (resume with CH7 middle); in other stages it is a take-over
    assert w.mode == "FLOWHOLD"                        # the autopilot's own aux switch
    assert all(k == "none" for k in after), after[:5]  # the Pi sent nothing at all after the flip


def test_ch7_low_mid_flight_hands_the_pilots_mode_back():
    w = World(markers={102: (8.0, 0.5)}, seed=6)
    kinds = []
    def hook(t, m, w, out):
        if t > 25.0 and out.kind != "none": kinds.append((out.kind, out.arg))
    m, w, info = run(cfg, w, start=(1.0, 0.0, 0.0), rc=lambda t: (1000, 1000 if (t < 2 or t > 25) else 1500), hook=hook, max_s=40)
    assert m.state in ("MANUAL", "IDLE")
    assert kinds and kinds[0] == ("mode", 2.0), kinds[:3]     # hands back AltHold (Inputs.manual_mode default), nothing moves the drone
    assert all(k[0] == "mode" for k in kinds), kinds
    assert w.mode == "OTHER"


def test_pilot_changing_mode_aborts():
    w = World(markers={102: (8.0, 0.5)}, seed=9)
    def hook(t, m, w, out):
        if abs(t - 25.0) < 0.03: w.mode = "ALT_HOLD"          # pilot moved CH6: the autopilot leaves Guided
    after = []
    def hook2(t, m, w, out):
        hook(t, m, w, out)
        if t > 25.5: after.append(out.kind)
    m, w, info = run(cfg, w, start=(1.0, 0.0, 0.0), rc=switch_script, hook=hook2, max_s=40)
    assert m.state == "MANUAL" and all(k == "none" for k in after)


def test_two_legs():
    import pytest
    if len(cfg.mission.legs) < 2:                    # config.toml has ONE leg for the first real flight; this test needs a two-leg config
        pytest.skip('config.toml has a single leg (first real flight); add a second [[mission.legs]] to run this test')
    w = World(markers={102: (8.0, 0.5)}, seed=7)
    m, w, info = run(cfg, w, start=(1.0, 0.0, 0.0), rc=switch_script)
    assert m.state == "LEG_WAIT" and m.leg == 1
    # pilot re-arms, flips CH6 low then high again
    w.armed = True; w.mode = "STABILIZE"
    def rc2(t): return (1000, 1000 if t < 3 else 1500)
    from x500c import sim
    m2 = m
    # continue the same mission object for leg 2
    import types
    def run_more():
        from x500c.safety import Supervisor, Slew
        return None
    # simplest: new run starting from the landed pose, reusing the Mission by monkeypatching
    orig = sim.Mission
    sim.Mission = lambda c: m2
    try:
        m3, w3, info3 = sim.run(cfg, w, start=(w.x, w.y, w.yaw), rc=rc2, max_s=900)
    finally:
        sim.Mission = orig
    assert m3.leg == 2 and m3.state == "DONE", (m3.state, m3.leg, m3.log[-5:])
    assert landed_error(w3, 102) < 0.15


def test_grid_pattern_matches_the_requested_run():
    """Right half the width, forward one step, left the full width, forward one step, right the full width ... for the grid length (config values)."""
    mc = cfg.mission
    half, step, length = mc.grid_width_m / 2, mc.grid_step_m, mc.grid_length_m
    w = World(L=20.0, W=15.0, markers={102: (15.0, 12.0)}, seed=1)
    w.x, w.y, w.yaw = 3.0, 0.0, 0.0                 # 3 m from the back wall, middle of the width (the room's y runs -W/2..W/2), facing the long way
    from x500c.mission import Mission
    m = Mission(cfg)
    m._build_zigzag(w.lidar())
    wps = [(round(f, 2), round(r, 2)) for f, r in m.wps]
    assert wps[:5] == [(0.0, half), (step, half), (step, -half), (2 * step, -half), (2 * step, half)], wps[:5]
    lanes = int(length / step) + 1
    assert wps[-1][0] == length and len(wps) == 2 * lanes - 1, (len(wps), wps[-3:])


def test_grid_lane_is_shortened_near_a_wall():
    w = World(L=20.0, W=15.0, markers={102: (15.0, 12.0)}, seed=1)
    w.x, w.y, w.yaw = 3.0, 5.0, 0.0                 # only 2.5 m from the right wall: the 5 m run to the right must stop short of it
    from x500c.mission import Mission
    m = Mission(cfg)
    m._build_zigzag(w.lidar())
    assert m.wps[0][1] < 2.5 - cfg.mission.min_clearance_m + 0.2, m.wps[0]


@pytest.mark.parametrize("marker", [(11.0, -2.5), (8.0, 2.5), (11.8, -2.9)])   # inside the 6 m x 9 m run (start is x=3, y=0)
def test_grid_mission_in_a_big_room_finds_and_lands(marker):
    """15 m wide x 20 m long room, start in the middle of the width, 3 m up, lanes right/left/forward until the marker is found."""
    w = World(L=20.0, W=15.0, markers={102: marker}, seed=3)
    m, w, info = run(cfg, w, start=(3.0, 0.0, 0.0), rc=switch_script, max_s=1500.0)
    assert m.state in ("LEG_WAIT", "DONE", "LANDING", "LEG_DONE"), (m.state, m.log[-6:])
    assert landed_error(w, 102) < 0.15, (landed_error(w, 102), m.log[-6:])
    assert info["max_speed"] < 0.45
    assert w.min_wall > 0.55, w.min_wall


def test_heading_reference_is_the_one_before_takeoff():
    """The nose wanders 8 deg at lift-off (as in the real logs): the mission must turn back to the PRE-takeoff heading and search along it."""
    import math
    w = World(markers={102: (8.0, 0.5)}, seed=2)
    state = {"done": False, "yaw_pad": None}
    def hook(t, m, world, out):
        if m.state == "ENGAGE" and state["yaw_pad"] is None: state["yaw_pad"] = world.yaw
        if m.state == "TAKEOFF" and not state["done"] and world.z_up > 0.2:
            world.yaw += math.radians(8.0); state["done"] = True            # the lift-off wobble
    m, w, info = run(cfg, w, start=(1.0, 0.0, 0.0), rc=switch_script, hook=hook)
    assert state["done"], "the disturbance never fired"
    assert abs((m.yaw0 - 0.0 + math.pi) % (2 * math.pi) - math.pi) < math.radians(0.5), m.yaw0      # reference = heading before take-off (0 deg)
    assert any("yaw wandered" in line for line in m.log), m.log[:8]
    assert m.state in ("LEG_WAIT", "DONE", "LANDING", "LEG_DONE") and landed_error(w, 102) < 0.2, (m.state, landed_error(w, 102))


def test_grid_without_marker_lands_at_the_end_of_the_run():
    """No marker anywhere: after the 10 m forward run the drone lands where it is (it does not turn round)."""
    import math
    w = World(L=20.0, W=15.0, markers={}, seed=5)
    m, w, info = run(cfg, w, start=(3.0, 0.0, 0.0), rc=switch_script, max_s=1500.0)
    assert any("not found: landing here" in line for line in m.log), m.log[-5:]
    assert not any("turning round" in line for line in m.log)
    assert not w.armed or w.z_up < 0.2, (w.armed, w.z_up)                                  # on the ground
    assert 11.0 < w.x < 14.5, w.x                                                          # ~10 m forward of the start (x=3), not back at the start
    assert info["max_speed"] < 0.45 and w.min_wall > 0.55


def test_after_a_failsafe_landing_the_pilot_mode_is_restored_and_a_new_run_is_possible():
    """No marker + short lidar-less start is irrelevant here: use the no-marker mission, then check the hand-back and re-arm path."""
    w = World(L=20.0, W=15.0, markers={}, seed=5)
    m, w, info = run(cfg, w, start=(3.0, 0.0, 0.0), rc=switch_script, max_s=1500.0)
    assert m.state == "DONE", m.state
    from x500c.mission import Inputs
    scan = w.lidar()
    base = dict(armed=False, rc6=1000, rc_age=0.0, yaw=0.0, n=0.0, e=0.0, h=0.0, h_age=0.0, scan=scan, scan_age=0.0, seen=[], batt_v=23.0, ekf_ok=True, on_ground=True, manual_mode=0)
    out = m.step(Inputs(now=9000.0, mode="LAND", rc7=1500, **base))          # disarmed in LAND: must ask for the pilot's mode
    assert out.kind == "mode" and out.arg == 0.0, (out.kind, out.arg)
    m.step(Inputs(now=9001.0, mode="STABILIZE", rc7=1000, **base))             # CH7 low again: ready for a new run
    assert m.state == "IDLE" and m.leg == 0, (m.state, m.leg)


def test_runaway_speed_cancels_the_mission_and_brakes():
    """The autopilot overshoots (0.64 m/s seen vs 0.25 asked): above the limit for 0.4 s the mission must hand over and ask for BRAKE (17)."""
    from x500c.mission import Mission, Inputs
    w = World(L=20.0, W=15.0, markers={}, seed=5)
    w.x, w.y, w.yaw = 3.0, 0.0, 0.0                 # a position inside the room, so the simulated lidar has walls to see
    m = Mission(cfg)
    m.state = "SEARCH"; m.t_state = 0.0; m.t_search = 0.0; m.t_leg = 0.0; m.yaw0 = 0.0; m.wps = [(0.0, 3.0), (0.6, 3.0)]; m.wi = 0
    base = dict(armed=True, mode="GUIDED", rc6=1000, rc7=1500, rc_age=0.0, yaw=0.0, n=0.0, e=0.0, h=1.0, h_age=0.0, scan=w.lidar(), scan_age=0.0, seen=[], batt_v=23.0, ekf_ok=True, on_ground=False, manual_mode=0)
    outs = [m.step(Inputs(now=1.0 + 0.05 * k, speed=0.8, **base)) for k in range(14)]       # 0.7 s at 0.8 m/s
    assert m.state == "MANUAL", m.state
    assert any(o.kind == "mode" and o.arg == 17.0 for o in outs)
    m2 = Mission(cfg); m2.state = "SEARCH"; m2.t_state = m2.t_search = m2.t_leg = 0.0; m2.wps = [(0.0, 3.0)]; m2.wi = 0
    for k in range(40): m2.step(Inputs(now=1.0 + 0.05 * k, speed=0.35, **base))              # normal tracking overshoot: no trip
    assert m2.state == "SEARCH", m2.state


def test_pause_with_ch7_high_then_resume_continues_the_same_search():
    """Pilot flips CH7 HIGH mid-search (FlowHold, hand fix), then CH7 MIDDLE: the mission resumes and still finds and lands on the marker."""
    w = World(L=20.0, W=15.0, markers={102: (11.0, -2.5)}, seed=3)
    def rc(t):
        return (1000, 1000 if t < 2.0 else (2000 if 60.0 <= t < 75.0 else 1500))
    log_states = []
    def hook(t, m, world, out):
        if not log_states or log_states[-1][1] != m.state: log_states.append((round(t, 1), m.state))
    m, w, info = run(cfg, w, start=(3.0, 0.0, 0.0), rc=rc, hook=hook, max_s=2400.0)
    states = [s for _, s in log_states]
    assert "PAUSED" in states and "RESUME" in states, log_states
    assert states.index("SEARCH", states.index("RESUME")) > states.index("RESUME"), log_states
    assert m.state in ("LEG_WAIT", "DONE", "LANDING", "LEG_DONE") and landed_error(w, 102) < 0.2, (m.state, landed_error(w, 102), log_states[-6:])


def test_ch7_low_while_paused_cancels():
    from x500c.mission import Mission, Inputs
    w = World(L=20.0, W=15.0, markers={}, seed=5); w.x, w.y, w.yaw = 3.0, 0.0, 0.0
    m = Mission(cfg); m.state = "SEARCH"; m.t_state = m.t_search = m.t_leg = 0.0; m.wps = [(0.0, 3.0)]; m.wi = 0
    base = dict(armed=True, rc6=1000, rc_age=0.0, yaw=0.0, n=0.0, e=0.0, h=1.0, h_age=0.0, scan=w.lidar(), scan_age=0.0, seen=[], batt_v=23.0, ekf_ok=True, on_ground=False, manual_mode=0)
    m.step(Inputs(now=1.0, mode="GUIDED", rc7=2000, **base)); assert m.state == "PAUSED"
    m.step(Inputs(now=2.0, mode="FLOWHOLD", rc7=1000, **base)); assert m.state == "MANUAL", m.state
