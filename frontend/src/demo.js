// Synthetic telemetry for previewing the UI without a drone: open the app with ?demo
const D2R = Math.PI / 180
export function demoSnapshot(t0 = performance.now(), scenario = '') {
  const t = (performance.now() - t0) / 1000, lat = 23.80965 + 0.00004 * Math.sin(t / 9), lon = 90.41312 + 0.00004 * Math.cos(t / 9)
  const thr = 0.18 + 0.04 * Math.sin(t / 3)
  return {
    t: Date.now() / 1000, connected: true, device: '/dev/serial/by-id/usb-Holybro_Pixhawk6C_demo-if00', error: null, firmware: '4.7.1',
    vehicle: { sysid: 1, armed: false, mode: 'LOITER', system_status: 3, frame_type: 2, hb_age: 0.3 },
    att: { roll: 7 * Math.sin(t / 2.1), pitch: 5 * Math.sin(t / 2.7), yaw: (t * 12) % 360, rr: 0, pr: 0, yr: 0 },
    pos: { lat, lon, alt: 8.2, rel_alt: 1.6 + 0.2 * Math.sin(t / 3), vx: 0.1, vy: 0, vz: 0, hdg: 40 },
    gps: { fix: 3, sats: 14, hdop: 0.82, vdop: 1.1, lat, lon, alt: 8.2, vel: 0.2, age: 0.2 },
    sys: { load: 31, voltage: 24.8 - t * 0.0004, current: 2.4, remaining: 96, drop_rate: 0,
      sensors: ['3D gyro', '3D accel', '3D mag', 'Abs pressure', 'GPS', 'Optical flow', 'Laser position', 'Attitude stabilization', 'Yaw position', 'Z altitude control', 'XY position control', 'Motor outputs', 'AHRS', 'Battery', 'Logging'].map(name => ({ name, present: true, enabled: true, healthy: true })) },
    batt: { voltage: 24.8 - t * 0.0004, cells: [], current: 2.4, consumed_mah: 240 + Math.round(t), remaining: 96 },
    power: { vcc: 5.04, vservo: 5.4, flags: 5 },
    hud: { airspeed: 0, groundspeed: 0.2, heading: 40, throttle: Math.round(thr * 100), alt: 1.6, climb: 0 },
    servo: [1000 + 1000 * thr, 1000 + 1000 * (thr + 0.01), 1000 + 1000 * (thr - 0.01), 1000 + 1000 * thr, 0, 0, 0, 0],
    vib: { x: 9 + Math.sin(t), y: 11, z: 14, clip: [0, 0, 0] }, ekf: { flags: 831, vel_var: 0.02, pos_h_var: 0.01, pos_v_var: 0.02, compass_var: 0.04, terrain_var: 0 },
    mags: [{ id: 0, x: 120, y: -90, z: 380, mag: 410 }, { id: 1, x: 100, y: -110, z: 370, mag: 405 }],
    range: { m: 1.6, min: 0.02, max: 12, orient: 25, quality: 0 }, flow: { qual: 150, fx: 0.01, fy: 0, dist: 1.6 },
    home: { lat: 23.80960, lon: 90.41300, alt: 6.6 }, mcu: { vcc: 3.31, temp: 41 },
    cal: { accel: { active: false }, mag: { active: false, progress: {}, report: {} } }, rates: {}, prearm: [],
  }
}
/** ?demo=compass: pretend the pilot is turning the drone on its left side, then the FC reports a result. */
export function demoCompass(snap, t0) {
  const t = (performance.now() - t0) / 1000
  const done = t > 9
  snap.att = { roll: -90, pitch: 0, yaw: (t * 28) % 360, rr: 0, pr: -28, yr: 0 }
  snap.cal.mag = { active: !done, progress: done ? {} : { 0: { pct: Math.min(99, t * 11), status: 2, attempt: 1 }, 1: { pct: Math.min(99, t * 9), status: 2, attempt: 1 } },
    report: done ? { 0: { status: 4, fitness: 6.4, ofs: [120, -90, 210], diag: [1.02, 0.98, 1.01], autosaved: false }, 1: { status: 4, fitness: 14.2, ofs: [200, 140, 330], diag: [1.05, 0.96, 1.08], autosaved: false } } : {} }
  return snap
}

/** 50 Hz PID_TUNING-like samples for the Tune page preview: square demand, slightly under-damped response. */
let lastT = 0, vel = [0, 0, 0], pos = [0, 0, 0]
export function demoSamples(t0) {
  const now = (performance.now() - t0) / 1000, out = []
  if (!lastT) lastT = now
  for (let t = lastT; t < now; t += 0.02) {
    const base = Math.floor(t / 3.5) % 2 ? 30 : -30
    for (let a = 0; a < 3; a++) {
      const des = a === 2 ? base * 0.4 : base * (a ? -0.8 : 1), k = 160 + a * 20, c = 12 + a * 3
      const acc = k * (des - pos[a]) - c * vel[a]; vel[a] += acc * 0.02; pos[a] += vel[a] * 0.02
      out.push({ s: out.length, t: Date.now() / 1000 + (t - now), k: 'PID_TUNING', axis: a + 1, des, ach: pos[a] + (Math.random() - 0.5) * 1.2, ff: 0, p: (des - pos[a]) * 0.003, i: 0.02, d: -vel[a] * 0.0004 })
    }
  }
  lastT = now; return out
}
