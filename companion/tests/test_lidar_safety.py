import math, numpy as np, pytest
from x500c.lidar import make_node, parse_node, request, ScanBuilder, Scan, N_SECTORS
from x500c.safety import Supervisor, Slew


def test_request_bytes():
    assert request(0x20) == b"\xa5\x20"
    assert request(0xF0, (600).to_bytes(2, "little")) == bytes([0xA5, 0xF0, 2, 0x58, 0x02, 0xA5 ^ 0xF0 ^ 2 ^ 0x58 ^ 0x02])


def test_node_roundtrip():
    for new, q, a, d in [(True, 15, 0.0, 1.0), (False, 40, 123.45, 3.2), (False, 7, 359.9, 11.99)]:
        n = parse_node(make_node(new, q, a, d))
        assert n is not None and n[0] == new and n[1] == q
        assert abs(n[2] - a) < 0.02 and abs(n[3] - d) < 0.0005


def test_bad_node_rejected():
    assert parse_node(bytes([0b11, 0, 0, 0, 0])) is None      # S == !S
    assert parse_node(bytes([0b01, 0, 0, 0, 0])) is None      # check bit missing


def scan_from(fn, yaw_off=0, cw=True, mask=()):
    b = ScanBuilder(yaw_offset_deg=yaw_off, clockwise=cw, mask_deg=mask)
    for a10 in range(0, 3600, 5):
        a = a10 / 10
        d = fn(a)
        if d: b.add(a, d)
    return b.finish(0.0)


def test_sectors_and_offset():
    wall_front = lambda a: 2.0 if (a < 20 or a > 340) else None
    s = scan_from(wall_front)
    assert s.min_in(0, 15) == pytest.approx(2.0, abs=1e-6)
    assert np.isnan(s.min_in(180, 30))
    s2 = scan_from(wall_front, yaw_off=90)           # lidar mounted rotated 90 deg clockwise: its "front" is the drone's right
    assert s2.min_in(90, 15) == pytest.approx(2.0, abs=1e-6)
    s3 = scan_from(wall_front, cw=False)             # counter-clockwise sensor: 20 deg -> -20
    assert s3.min_in(0, 15) == pytest.approx(2.0, abs=1e-6)


def test_mask():
    s = scan_from(lambda a: 1.0, mask=[(170, 190)])
    assert np.isnan(s.dist_m[36]) and np.isfinite(s.dist_m[0])


def test_cm_message_values():
    s = scan_from(lambda a: 1.5 if a < 90 else None)
    cm = s.sector_cm()
    assert cm[0] == 150 and cm[40] == 65535 and len(cm) == 72


def room_scan(x, y, yaw=0.0, L=10.0, W=6.0):
    """Lidar scan of an empty L (forward) x W (right) room, drone at (x forward, y right) from the centre of the near wall."""
    b = ScanBuilder()
    for a10 in range(0, 3600, 5):
        a = a10 / 10
        th = math.radians(a) + yaw
        dx, dy = math.cos(th), math.sin(th)
        ts = []
        if dx > 1e-9: ts.append((L - x) / dx)
        if dx < -1e-9: ts.append((0 - x) / dx)
        if dy > 1e-9: ts.append((W / 2 - y) / dy)
        if dy < -1e-9: ts.append((-W / 2 - y) / dy)
        b.add(a, min(t for t in ts if t > 0))
    return b.finish(0.0)


def test_supervisor_blocks_wall():
    sup = Supervisor(min_clearance=0.8)
    s = room_scan(9.0, 0.0)                         # 1.0 m from the front wall
    vf, vr, info = sup.limit(0.4, 0.0, s)
    assert vf <= 0.8 * (1.0 - 0.8) + 0.02 and info["limited"]
    s = room_scan(9.6, 0.0)                         # inside the stop distance -> hold still (no pushing, no sliding) until it moves away
    vf, vr, _ = sup.limit(0.4, 0.0, s)
    assert (vf, vr) == (0.0, 0.0) and sup.holding
    s = room_scan(5.0, 0.0)                         # far from everything -> untouched
    assert sup.limit(0.3, 0.1, s)[:2] == (0.3, 0.1)


def test_supervisor_slides_along_wall():
    sup = Supervisor(min_clearance=0.8)
    s = room_scan(5.0, 2.2)                         # 0.8 m from the right wall
    vf, vr, _ = sup.limit(0.3, 0.3, s)
    assert vr <= 0.05 and vf == pytest.approx(0.3, abs=0.05)   # wall component removed, sliding forward still allowed


def test_no_lidar_means_stop():
    assert Supervisor().limit(0.3, 0.3, None)[:2] == (0.0, 0.0)


def test_slew_smooth():
    sl = Slew(0.5); sl.reset()
    prev = 0.0
    for i in range(1, 41):
        v = sl.step((0.3, 0.0), i * 0.05)[0]
        assert v - prev <= 0.5 * 0.05 + 1e-9
        prev = v
    assert prev == pytest.approx(0.3)


def test_corridor_ignores_side_wall_at_shallow_angle():
    s = room_scan(8.0, -1.72, yaw=math.pi)           # facing the far wall (8 m away) but only 1.28 m from the side wall
    assert s.corridor_free(0) == pytest.approx(8.0, abs=0.25)
    assert s.corridor_free(90) == pytest.approx(1.28, abs=0.1)
    assert math.isnan(Scan(0.0, np.full(72, np.nan), 0).corridor_free(0))


def test_near_mask_hides_only_close_returns():
    from x500c.lidar import ScanBuilder
    b = ScanBuilder(yaw_offset_deg=0.0, mask_deg=[(355.0, 5.0, 0.4)])         # antenna cable in front: ignore returns under 0.4 m
    b.add(0.0, 0.3); b.add(2.0, 0.3)                                            # the cable: ignored
    b.add(0.0, 2.0); b.add(358.0, 3.0)                                          # a real obstacle behind it: kept
    b.add(90.0, 0.3)                                                            # close, but not in the wedge: kept
    assert sorted(round(d, 1) for _, d in b.pts) == [0.3, 2.0, 3.0]


def test_supervisor_holds_still_when_something_is_inside_two_feet():
    import numpy as np
    from x500c.safety import Supervisor
    from x500c.lidar import Scan, N_SECTORS
    sup = Supervisor(0.61)
    d = np.full(N_SECTORS, np.nan); d[18] = 0.55                                # something 55 cm away on the right (90 deg), i.e. inside 2 ft
    vf, vr, info = sup.limit(0.3, -0.2, Scan(0.0, d, 100))                      # asked to move forward-left, AWAY from it
    assert (vf, vr) == (0.0, 0.0) and sup.holding and "holding" in info["reason"]
    d[18] = 0.9                                                                 # it moved away: free to go again
    vf, vr, info = sup.limit(0.3, -0.2, Scan(0.1, d, 100))
    assert not sup.holding and vf > 0


def test_open_space_is_nothing_near_but_a_stalled_lidar_is_no_data():
    """Few returns because the walls are out of range -> a scan that says 'nothing near'. No nodes at all (motor stalled) -> no scan."""
    from x500c.lidar import ScanBuilder
    b = ScanBuilder()
    b.n_raw = 450                                   # a spinning lidar sends ~450 nodes per turn, almost all 'no return'
    b.add(10.0, 6.0); b.add(200.0, 9.0)             # only two real returns
    sc = b.finish(1.0)
    assert sc is not None and int(np.isfinite(sc.dist_m).sum()) == 2
    b2 = ScanBuilder(); b2.n_raw = 450
    sc2 = b2.finish(2.0)                            # nothing at all in range
    assert sc2 is not None and not np.isfinite(sc2.dist_m).any()
    b3 = ScanBuilder(); b3.n_raw = 20; b3.add(10.0, 6.0)
    assert b3.finish(3.0) is None                   # 20 nodes: the lidar is not really turning
