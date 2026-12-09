// Works out what is wrong right now, from the live snapshot. Returns [{ kind: 'bad'|'warn', text, hint }], worst first.
const HW = new Set(['3D gyro', '3D accel', '3D mag', 'Abs pressure', 'GPS', 'Optical flow', 'Laser position', 'RC receiver', 'AHRS', 'Terrain', 'Logging', 'Battery', 'Pre-arm check'])
const HINT = {
  '3D gyro': 'IMU problem. Keep the drone still and reboot.', '3D accel': 'Accelerometer problem. Redo the accel calibration.', '3D mag': 'Compass problem. Check the cable and keep metal away.',
  'Abs pressure': 'Barometer problem. Shield it from light and wind.', GPS: 'No GPS fix. This is normal indoors.', 'Optical flow': 'Flow sensor is not sending. Check the TELEM1 cable.',
  'Laser position': 'Rangefinder is not sending. Check the sensor and its cable.', 'RC receiver': 'No radio input. Switch the transmitter on.',
  AHRS: 'Attitude estimate is unhealthy. Reboot and keep the drone still.', Battery: 'Battery monitor problem. Check the power module cable.',
}

export function computeAlarms(s, messages = [], pv = {}) {
  const out = [], add = (kind, text, hint = '') => out.push({ kind, text, hint })
  if (!s || !s.connected) { add('bad', 'No link to the autopilot', 'Check the SiK radio or USB cable, then use the connect box.'); return out }
  const v = s.vehicle
  if (!v || v.hb_age > 3) add('bad', 'The drone stopped answering', 'Heartbeat is stale. Check power and the radio link.')
  for (const t of s.prearm || []) add('bad', t.replace(/^PreArm: /, '').replace(/^Arm: /, ''), 'Blocks arming.')
  for (const x of (s.sys && s.sys.sensors) || []) if (HW.has(x.name) && x.enabled && !x.healthy) add(x.name === 'GPS' ? 'warn' : 'bad', `${x.name} is not healthy`, HINT[x.name] || '')
  if (s.batt && s.batt.voltage > 5) {
    const vv = s.batt.voltage, crt = pv.BATT_CRT_VOLT ?? 19.8, low = pv.BATT_LOW_VOLT ?? 20.4, arm = pv.BATT_ARM_VOLT ?? 21
    if (vv < crt) add('bad', `Battery critical: ${vv.toFixed(1)} V`, 'Land now.')
    else if (vv < low) add('warn', `Battery low: ${vv.toFixed(1)} V`, 'Land soon.')
    else if (vv < arm && !(v && v.armed)) add('warn', `Battery under the arming voltage (${arm} V)`, 'Charge or swap the pack.')
  } else if (s.batt) add('warn', 'No battery voltage', 'Plug the pack into the power module.')
  if (s.gps && s.gps.fix < 3) add('warn', 'No GPS fix', 'Normal indoors. Outdoors, wait for 3D fix and 8+ satellites.')
  if (!s.flow) add('warn', 'No optical flow data', 'Position hold will not work.')
  else if (s.flow.qual < 40) add('warn', `Flow quality low (${s.flow.qual}/255)`, 'Needs a textured, well-lit floor.')
  if (!s.range) add('warn', 'No rangefinder data', 'Flow needs the height reading.')
  if (s.vib) {
    const mx = Math.max(s.vib.x, s.vib.y, s.vib.z)
    if (mx >= 60) add('bad', `Vibration very high (${mx.toFixed(0)})`, 'Check props and motor mounts.'); else if (mx >= 30) add('warn', `Vibration high (${mx.toFixed(0)})`, 'Check props and motor mounts.')
    if (s.vib.clip && s.vib.clip.some(c => c > 0)) add('bad', 'Accelerometer is clipping', 'Severe vibration. Do not fly.')
  }
  for (const m of s.mags || []) if (m.mag < 250 || m.mag > 650) add('warn', `Compass ${m.id + 1} reads ${Math.round(m.mag)} mG`, 'Ideal is 250–650. Look for metal or wires nearby.')
  if (s.ekf) {
    const f = s.ekf.flags
    if (!(f & 1)) add('bad', 'EKF has no attitude', 'Keep the drone still and reboot.')
    else if (!(f & 2)) add('warn', 'EKF has no horizontal velocity', 'Needs the flow sensor or GPS.')
    else if (!(f & 24)) add('warn', 'EKF has no horizontal position', 'Loiter and position hold will refuse.')
    if (s.ekf.compass_var > 0.5) add('warn', 'EKF does not trust the compass', 'Move away from metal; recalibrate.')
  }
  if (s.rc && s.rc.age > 2) add('bad', 'No radio signal', 'Switch the transmitter on and check the receiver.')
  const now = Date.now() / 1000, seen = new Set()
  for (const m of messages.slice(-60)) if (m.sev <= 3 && now - m.t < 90 && !seen.has(m.text) && !out.some(o => o.text === m.text.replace(/^PreArm: /, ''))) { seen.add(m.text); add('bad', m.text, 'Autopilot error message.') }
  // The mission program on the Pi reports with "C: ..." messages. Make a failure LOUD: it stays on the red card for 3 minutes.
  const mm = messages.filter(m => /^C: /.test(m.text) && now - m.t < 180)
  const fail = [...mm].reverse().find(m => /FAILSAFE|not starting|took over|not found|did not lift/.test(m.text))
  if (fail) out.unshift({ kind: /not starting/.test(fail.text) ? 'warn' : 'bad', text: 'MISSION: ' + fail.text.replace(/^C: /, ''), hint: /lidar/.test(fail.text) ? 'The lidar stopped delivering scans (or sees nothing). The drone lands by itself.' : 'From the mission program on the Pi. The drone lands or hands control back by itself.' })
  return out.sort((a, b) => (a.kind === 'bad' ? 0 : 1) - (b.kind === 'bad' ? 0 : 1))
}
