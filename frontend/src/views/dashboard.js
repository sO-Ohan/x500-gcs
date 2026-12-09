import { h, toast, confirmBox, drawAttitude } from '../ui.js'
import { icon } from '../icons.js'
import { store, subscribe, fix, num } from '../store.js'
import { api } from '../api.js'
import { createViewer } from '../viewer3d.js'
import { createMiniMap } from './minimap.js'
import { computeAlarms } from './alarms.js'

const NEED_GPS = 'needs a 3D GPS fix', NEED_FLOW = 'needs the flow sensor and rangefinder healthy', NEED_POS = 'needs a position source: GPS fix or the flow sensor'
const MODE_GROUPS = [
  ['Manual', [['STABILIZE', 'Stabilize'], ['ACRO', 'Acro'], ['ALT_HOLD', 'Alt Hold'], ['SPORT', 'Sport', NEED_GPS], ['DRIFT', 'Drift', NEED_GPS]]],
  ['Position', [['LOITER', 'Loiter', NEED_POS], ['POSHOLD', 'PosHold', NEED_POS], ['BRAKE', 'Brake', NEED_POS], ['FLOWHOLD', 'FlowHold', NEED_FLOW], ['CIRCLE', 'Circle', NEED_GPS], ['ZIGZAG', 'ZigZag', NEED_GPS]]],
  ['Auto', [['AUTO', 'Auto', NEED_GPS], ['GUIDED', 'Guided', NEED_GPS], ['GUIDED_NOGPS', 'Guided·noGPS'], ['FOLLOW', 'Follow', NEED_GPS], ['RTL', 'RTL', NEED_GPS], ['SMART_RTL', 'Smart RTL', NEED_GPS], ['LAND', 'Land']]],
  ['Special', [['AUTOTUNE', 'AutoTune', null, 'AutoTune twitches the drone hard in all axes. Only run it in a large open field, hovering in AltHold or Loiter.'], ['FLIP', 'Flip', null, 'Flip rolls the drone over. Only in a big open area, high up, with plenty of battery.'], ['THROW', 'Throw', NEED_GPS, 'Throw mode arms the motors when the drone is thrown into the air.']]],
]
const COMPASS_OK = [250, 650]
const SHORT = { 'Attitude stabilization': 'Attitude', 'Z altitude control': 'Z altitude', 'Angular rate control': 'Rate loop', 'XY position control': 'XY position', 'Yaw position': 'Yaw', 'Motor outputs': 'Motors', 'Pre-arm check': 'Pre-arm', 'Laser position': 'Rangefinder', 'Optical flow': 'Flow', 'Abs pressure': 'Baro', '3D gyro': 'Gyro', '3D accel': 'Accel', '3D mag': 'Compass', 'RC receiver': 'Radio', Geofence: 'Fence' }
const MODE_NAME = Object.fromEntries(MODE_GROUPS.flatMap(([, l]) => l.map(([id, name]) => [id, name])))

// one strip with updatable parts
function mk(label, opts = {}) {
  const k = h('span', { class: 'k' }, label), v = h('span', { class: 'v' }, '–'), sub = h('span', { class: 'sub' }), m = opts.meter ? h('div', { class: 'meter' }, h('i')) : null
  const el = h('div', { class: 'strip' + (opts.big ? ' big' : '') }, k, v, sub, m)
  sub.hidden = true
  return {
    el,
    set(value, { kind = '', note = null, pct = null } = {}) {
      if (v.textContent !== String(value)) v.textContent = value
      const cls = 'strip ' + kind + (opts.big ? ' big' : ''); if (el.className !== cls) el.className = cls
      if (note !== null) { sub.hidden = false; if (sub.textContent !== note) sub.textContent = note } else sub.hidden = true
      if (m && pct !== null) { m.firstChild.style.transform = `scaleX(${Math.max(0, Math.min(100, pct)) / 100})`; m.firstChild.style.background = kind === 'bad' ? 'var(--bad)' : kind === 'warn' ? 'var(--warn)' : 'var(--ok)' }
    },
  }
}
const cell = (label, wide = false) => {
  const k = h('span', { class: 'k' }, label), v = h('b', { class: 'dv' }, '–')
  return { el: h('div', { class: 'cell' + (wide ? ' wide' : '') }, k, v), set(value, { kind = '' } = {}) { if (v.textContent !== String(value)) v.textContent = value; v.className = 'dv ' + kind } }
}
const dense = (...cells) => h('div', { class: 'strip dense' }, h('div', { class: 'dgrid' }, ...cells.map(c => c.el)))
const bay = (title, ic, aside, ...strips) => h('section', { class: 'bay' }, h('h3', null, icon(ic), title, aside ? h('span', { class: 'aside' }, aside) : null), h('div', { class: 'rack' }, ...strips.map(s => s.el || s)))

export async function mount(root) {
  root.style.padding = '4px 18px 18px 6px'
  let viewer = null, dirs = true, parts = false
  const S = {
    mode: mk('Flight mode', { big: true }),
    volt: mk('Pack voltage', { big: true, meter: true }), cell: cell('Per cell'), cur: cell('Current'), used: cell('Used'), rail: cell('Servo rail'),
    piw: cell('Pi 4 power (est.)'), pia: cell('Pi 4 current (est.)'), pi5: cell('Pi 5 V rail'), pic: cell('Pi CPU · temp'),
    fix: mk('GPS fix', { big: true }), pos: cell('Position', true), alt: cell('Height'), spd: cell('Speed'),
    c1: cell('Compass M9N'), c2: cell('Compass FC'), rng: cell('Rangefinder'), flow: cell('Flow quality'), vib: cell('Vibration'), ekf: cell('EKF compass var.'),
  }

  // ---------------- stage: 3D hero with glass overlays
  const host = h('div', { class: 'viewer-host' })
  const tools = h('div', { class: 'tl' }, ...[['iso', 'Iso'], ['top', 'Top'], ['front', 'Front'], ['side', 'Side']].map(([v, t]) => h('button', { class: 'tool', onclick: () => viewer && viewer.view(v) }, t)),
    h('button', { class: 'tool on', onclick: e => { dirs = !dirs; viewer.showDirections(dirs); e.currentTarget.classList.toggle('on', dirs) } }, icon('motor'), 'Motors'),
    h('button', { class: 'tool', onclick: e => { parts = !parts; viewer.showLabels(parts); e.currentTarget.classList.toggle('on', parts) } }, icon('layers'), 'Parts'))
  const pfd = h('canvas', { width: 150, height: 150 }), pfdTxt = h('span', null, '–'), pfdBox = h('div', { class: 'pfd glass' }, pfd, pfdTxt)
  const modeBtns = new Map(); let pending = null
  const modes = h('div', { class: 'modes glass' }, h('h3', null, icon('zap'), 'Flight mode', h('span', { class: 'muted', style: { marginLeft: 'auto', fontWeight: 400 } }, 'tap to switch')),
    ...MODE_GROUPS.map(([g, list]) => h('div', { class: 'grp' }, h('span', null, g), ...list.map(([id, name, need, warn]) => {
      const b = h('button', { class: 'mode' + (warn ? ' risky' : ''), onclick: () => changeMode(id, name, warn), 'data-need': need || '' }, name)
      modeBtns.set(id, { b, need }); return b
    }))))
  const emptyBox = h('div', { class: 'glass empty', style: { position: 'absolute', left: 'calc(50% + 166px)', top: '72%', transform: 'translate(-50%,-50%)', zIndex: 4, padding: '22px 28px', color: 'var(--ink)', maxWidth: '360px' } },
    icon('plug'), h('b', { style: { fontSize: 'var(--fs-md)' } }, 'Pixhawk not connected'), h('span', { class: 'muted' }, 'The 3D model is idle. Connect the flight controller to see it move.'),
    h('button', { class: 'btn primary', onclick: () => document.querySelector('.link-btn').click() }, icon('plug'), 'Connect Pixhawk'))
  const mini = createMiniMap()
  const alarmHead = h('div', { class: 'ahead' }), alarmList = h('div', { class: 'alist' })
  const alarms = h('div', { class: 'alarms glass' }, h('h3', null, icon('alert'), 'What is failing'), alarmHead, alarmList)
  const msgs = h('div', { class: 'msgs glass' }, h('h3', null, icon('list'), 'Messages'))
  const lcol = h('div', { class: 'lcol' }, msgs, alarms, modes)
  const stage = h('div', { class: 'stage dstage' }, host, mini.el, tools, lcol,
    h('div', { class: 'br' }, pfdBox), emptyBox)
  createViewer(host).then(v => { viewer = v })
  const PV = {}; let pvLoaded = false          // battery limits, read once from the autopilot so the dashboard never shows stale numbers
  async function loadPV() {
    if (pvLoaded) return; pvLoaded = true
    try { const r = await api.get('/api/params'); for (const x of r.params) if (/^BATT_(ARM|LOW|CRT)_VOLT$/.test(x.name)) PV[x.name] = Math.round(x.value * 10) / 10 } catch { pvLoaded = false }
  }

  async function changeMode(id, name, warn) {
    if (warn && !(await confirmBox({ title: `Switch to ${name}?`, body: warn, confirm: 'Switch', danger: true, typed: null, checks: ['I understand and the area is clear'] }))) return
    pending = id; paintModes(store.snap)
    try { await api.post('/api/cmd/mode', { mode: id }) } catch (e) { pending = null; return toast(e.message, 'bad') }
    setTimeout(() => {
      const cur = store.snap && store.snap.vehicle && store.snap.vehicle.mode
      if (cur !== id) { const last = store.messages.slice(-4).map(m => m.text).filter(t => /mode|arm|fail|gps|fix|need/i.test(t)).pop(); toast(`${name} was refused${last ? ': ' + last : ' (the autopilot did not switch)'}`, 'warn') }
      pending = null; paintModes(store.snap)
    }, 2200)
  }
  function paintModes(s) {
    const up = !!(s && s.connected), cur = up && s.vehicle ? s.vehicle.mode : null
    const gpsOk = up && s.gps && s.gps.fix >= 3, flowOk = up && s.flow && s.range
    const posOk = gpsOk || (up && s.ekf && (s.ekf.flags & 24) !== 0)          // EKF has a horizontal position (GPS or flow)
    for (const [id, { b, need }] of modeBtns) {
      b.classList.toggle('cur', cur === id); b.classList.toggle('pend', pending === id && cur !== id)
      const blocked = !up || (need === NEED_GPS && !gpsOk) || (need === NEED_FLOW && !flowOk) || (need === NEED_POS && !posOk)
      b.disabled = blocked && cur !== id; b.title = !up ? 'connect the Pixhawk first' : blocked ? need : ''
    }
  }

  // ---------------- arming + readiness
  const armBtn = h('button', { class: 'btn danger', onclick: onArm }, icon('zap'), 'Arm…'), disBtn = h('button', { class: 'btn', onclick: async () => { try { await api.post('/api/cmd/disarm'); toast('disarm sent') } catch (e) { toast(e.message, 'bad') } } }, 'Disarm')
  async function onArm() {
    const ok = await confirmBox({ title: 'Arm the motors?', danger: true, confirm: 'Arm', typed: 'ARM', body: h('div', null, h('p', null, 'Armed motors spin as soon as throttle is raised.'), h('p', { class: 'warn' }, 'Propellers are fitted on this drone unless you removed them.')), checks: ['Nobody is near the propellers and the drone is restrained or in a clear area'] })
    if (!ok) return
    try { const r = await api.post('/api/cmd/arm', { confirm: 'ARM' }); toast(r.result === 0 ? 'armed' : `arming refused (${r.result}) — see the readiness list`, r.result === 0 ? 'ok' : 'warn') } catch (e) { toast(e.message, 'bad') }
  }
  const readyHead = h('div', { class: 'head' }), readyList = h('ul', { class: 'pre' }), ready = h('div', { class: 'ready-strip' }, readyHead, readyList, h('div', { class: 'row' }, armBtn, disBtn))
  const sensGrid = h('div', { class: 'sens', style: { marginTop: '2px' } })
  const tape = h('div', { class: 'tape log scroll' })
  msgs.append(tape)
  const SONGS = [['ode', 'Joy'], ['twinkle', 'Twinkle'], ['siren', 'Siren'], ['beep', 'Chirp']]
  const songBtns = SONGS.map(([id, name]) => h('button', { class: 'btn', title: 'Play on the Pixhawk buzzer', onclick: async () => { try { await api.post('/api/cmd/tune', { song: id }) } catch (e) { toast(e.message, 'bad') } } }, name))
  songBtns.forEach(b => b.classList.add('sm'))
  const songs = h('div', { class: 'songs', title: 'Play a song on the Pixhawk buzzer' }, icon('zap'), h('span', null, 'Buzzer'), ...songBtns)

  // ---------------- companion sensors: Pi camera + lidar (slow refresh, read-only; needs `sudo systemctl start x500-sensorview` on the Pi)
  const camImg = h('img', { class: 'cl-cam', alt: 'Pi camera' }), lidCv = h('canvas', { class: 'cl-lid', width: 420, height: 420 })
  const clNote = h('div', { class: 'cl-note' }, 'offline')
  const clWrap = h('div', { class: 'strip-panel cl-wrap' }, camImg, lidCv, clNote)
  let clCfg = { yaw_offset_deg: 0 }, clOn = false
  function drawCl(pts, rng = 8) {
    const c = lidCv.getContext('2d'), W = lidCv.width, C = W / 2, R = W / 2 - 14
    c.clearRect(0, 0, W, W); c.fillStyle = '#05080c'; c.fillRect(0, 0, W, W); c.strokeStyle = '#1e2a36'; c.fillStyle = '#5d7184'; c.font = '11px system-ui'
    for (let m = 2; m <= rng; m += 2) { c.beginPath(); c.arc(C, C, m / rng * R, 0, 7); c.stroke(); c.fillText(m + ' m', C + 3, C - m / rng * R - 2) }
    c.beginPath(); c.moveTo(C, C - R); c.lineTo(C, C + R); c.moveTo(C - R, C); c.lineTo(C + R, C); c.stroke()
    c.fillStyle = '#35d0ff'
    for (const [a, d] of pts) { if (d > rng) continue; const b = (a + clCfg.yaw_offset_deg) * Math.PI / 180; c.fillRect(C + Math.sin(b) * d / rng * R - 1.5, C - Math.cos(b) * d / rng * R - 1.5, 3, 3) }
    c.fillStyle = '#ffd23f'; c.beginPath(); c.moveTo(C, C - 16); c.lineTo(C + 7, C + 6); c.lineTo(C - 7, C + 6); c.closePath(); c.fill()      // the nose is UP in this plot
    c.fillText('nose', C + 8, C - 8)
  }
  async function clTick() {
    try {
      const r = await fetch('/api/pi/sensors'); if (!r.ok) throw 0
      const d = await r.json(); clCfg = d.config || clCfg; clOn = true
      drawCl(d.lidar || [])
      const pre = new Image(); pre.onload = () => { camImg.src = pre.src }; pre.src = '/api/pi/cam.jpg?' + Date.now()      // swap only once the new frame has loaded (no flicker)
      clNote.textContent = ''
      clWrap.classList.add('on')
    } catch { clOn = false; clWrap.classList.remove('on'); clNote.textContent = 'offline' }
  }
  const clTimer = setInterval(clTick, 1500); clTick()

  // ---------------- ELRS receiver power switch (autopilot relay -> switch on the receiver's 5 V). Never while armed.
  const elrsNote = h('div', { class: 'cl-note' }, '…')
  const elrsBtn = (label, action, title) => h('button', { class: 'btn sm', title, onclick: async () => {
    try { await api.post('/api/cmd/elrs_power', { action }); toast(action === 'reset' ? 'receiver power-cycled: turn the Boxer on and wait ~10 s' : `receiver ${action}`, 'ok') } catch (e) { toast(e.message, 'bad') }
    elrsCheck() } }, label)
  const elrsBtns = [elrsBtn('Receiver off', 'off', 'cut the ELRS receiver power'), elrsBtn('Receiver on', 'on', 'power the ELRS receiver'), elrsBtn('Reset (off 2 s, on)', 'reset', 'power-cycle the ELRS receiver so it connects to the Boxer again')]
  const elrsWrap = h('div', { class: 'strip-panel cl-wrap on', style: { display: 'grid', gap: '8px' } }, h('div', { class: 'row', style: { display: 'flex', gap: '8px', flexWrap: 'wrap' } }, ...elrsBtns), elrsNote)
  async function elrsCheck() {
    try {
      const st = await api.get('/api/elrs_power')
      const ok = st.configured && !st.armed
      elrsBtns.forEach(b => { b.disabled = !ok })
      elrsNote.textContent = !st.configured ? 'no power switch wired yet: set RELAY1_FUNCTION=1 and RELAY1_PIN (README: Radio / ELRS power switch)' : st.armed ? 'disarm first: the receiver cannot be switched while armed' : `receiver switch ready (relay pin ${st.pin})`
    } catch { elrsBtns.forEach(b => { b.disabled = true }); elrsNote.textContent = 'offline' }
  }
  const elrsTimer = setInterval(elrsCheck, 4000); elrsCheck()

  // ---------------- RTK: NTRIP caster (internet) -> GCS link -> Pixhawk, or base receiver (serial on this laptop) -> Pi relay -> Pixhawk + rover
  const rtkSrc = h('select', { class: 'sel', onchange: () => rtkFields() }, h('option', { value: 'ntrip' }, 'Internet base (NTRIP)'), h('option', { value: 'serial' }, 'USB base receiver'))
  const rtkPort = h('select', { class: 'sel' }), rtkBaud = h('select', { class: 'sel' }, ...[115200, 38400, 57600, 9600, 230400, 460800].map(b => h('option', { value: b }, String(b))))
  const ntField = (placeholder, width, type = 'text') => h('input', { class: 'input', type, placeholder, 'aria-label': placeholder, style: { width } })
  const nt = { host: ntField('Caster address', '190px'), port: ntField('Port', '70px', 'number'), mount: ntField('Mountpoint', '100px'), user: ntField('Username', '100px'), password: ntField('Password', '120px', 'password') }
  const rtkLine = h('div', { class: 'cl-note' }, '…'), rtkGps = h('div', { class: 'cl-note' })
  const rtkStart = () => rtkSrc.value === 'ntrip'
    ? { source: 'ntrip', host: nt.host.value, port: +nt.port.value, mount: nt.mount.value, user: nt.user.value, password: nt.password.value }
    : { device: rtkPort.value, baud: +rtkBaud.value }
  const rtkGo = h('button', { class: 'btn sm', onclick: async () => {
    try { if (rtkRunning) await api.post('/api/rtk/stop'); else await api.post('/api/rtk/start', rtkStart()) } catch (e) { toast(e.message, 'bad') }
    rtkTick() } }, 'Start')
  const rowStyle = { display: 'flex', gap: '8px', flexWrap: 'wrap' }
  const rtkSerialRow = h('div', { style: rowStyle }, rtkPort, rtkBaud), rtkNtripRow = h('div', { style: rowStyle }, nt.host, nt.port, nt.mount, nt.user, nt.password)
  const rtkWrap = h('div', { class: 'strip-panel cl-wrap on', style: { display: 'grid', gap: '8px' } }, h('div', { style: rowStyle }, rtkSrc, rtkGo), rtkNtripRow, rtkSerialRow, rtkLine, rtkGps)
  let rtkRunning = false, rtkPortsKey = '', rtkFilled = false
  function rtkFields() {
    const isNtrip = rtkSrc.value === 'ntrip'
    rtkNtripRow.style.display = isNtrip ? 'flex' : 'none'; rtkSerialRow.style.display = isNtrip ? 'none' : 'flex'
  }
  rtkFields()
  const FIXNAME = { 0: 'no GPS', 1: 'no fix', 2: '2D', 3: '3D', 4: 'DGPS', 5: 'RTK float', 6: 'RTK fixed' }
  async function rtkTick() {
    try {
      const { status: s, ports, ntrip } = await api.get('/api/rtk')
      const key = JSON.stringify(ports)
      if (key !== rtkPortsKey) { rtkPortsKey = key; const cur = rtkPort.value; rtkPort.replaceChildren(...ports.map(p => h('option', { value: p.device }, (p.likely ? '★ ' : '') + p.label))); if (cur) rtkPort.value = cur }
      if (!rtkFilled) {
        rtkFilled = true
        for (const k of ['host', 'port', 'mount', 'user']) if (ntrip[k]) nt[k].value = ntrip[k]
        if (ntrip.has_password) nt.password.placeholder = 'Password saved'
        if (s.source) { rtkSrc.value = s.source; rtkFields() }
      }
      rtkRunning = s.running; rtkGo.textContent = s.running ? 'Stop' : 'Start'
      rtkSrc.disabled = rtkPort.disabled = rtkBaud.disabled = s.running
      for (const k in nt) nt[k].disabled = s.running
      if (!s.running) rtkLine.textContent = rtkSrc.value === 'ntrip' ? 'Corrections go caster → GCS → Pixhawk over the current drone link.'
        : ports.length ? 'Pick the base receiver\'s port and press Start. Corrections go GCS → Pi → Pixhawk (and the rover on the Pi).' : 'no serial port found: plug in the base station receiver'
      else {
        const sourceName = s.source === 'ntrip' ? 'caster' : 'base'
        const sourceState = s.source_ok ? `${sourceName} ${s.age != null && s.age < 5 ? 'sending' : 'silent'}` : (s.source === 'ntrip' ? 'caster NOT connected' : 'base receiver NOT OPEN')
        const sinkState = s.sink === 'link' ? (s.link_ok ? 'drone link ✓' : 'drone link DOWN') : (s.relay_ok ? `Pi relay ${s.relay_host} ✓` : 'Pi relay NOT reachable')
        const parts = [sourceState, sinkState, `${s.frames} msgs`]
        if (s.sink === 'link') parts.push(`${s.sent} sent to FC${s.dropped ? ` · ${s.dropped} not sent` : ''}`)
        if (s.relay) parts.push(`FC ${s.relay.to_fc}${s.relay.rover_link != null ? ` · rover ${s.relay.rover_link ? s.relay.to_rover : 'not open'}` : ''}`)
        if (s.base) parts.push(`base at ${num(s.base.lat, 6)}, ${num(s.base.lon, 6)}`)
        rtkLine.textContent = parts.join(' · ') + (s.error ? ` — ${s.error}` : '')
      }
      const g = s.gps || (s.relay && s.relay.gps && (s.relay.gps.GPS_RAW_INT || s.relay.gps.GPS2_RAW))
      const g2 = s.gps2
      rtkGps.textContent = s.running && g ? `GPS1: ${FIXNAME[g.fix] || g.fix} · ${g.sats} sats${g2 ? ` | GPS2 (RTK): ${FIXNAME[g2.fix] || g2.fix} · ${g2.sats} sats` : ''}${g.rtk_age_ms ? ` · corrections ${(g.rtk_age_ms / 1000).toFixed(1)} s old` : ''}` : ''
    } catch { rtkLine.textContent = 'offline' }
  }
  const rtkTimer = setInterval(rtkTick, 1500); rtkTick()

  // ---------------- position nudges on RTK: GUIDED position targets with fence/height/step limits (backend/gcs/nudge.py)
  const ndStep = h('select', { class: 'sel', 'aria-label': 'Step size' }, ...[[0.05, '5 cm'], [0.1, '10 cm'], [0.25, '25 cm'], [0.5, '50 cm'], [1, '1 m']].map(([v, t]) => h('option', { value: v }, t)))
  ndStep.value = '0.1'
  const ndGps = h('input', { type: 'checkbox', onchange: e => { if (e.target.checked && !confirm('Allow nudges WITHOUT an RTK fix?\n\nOn a plain GPS the drone only knows where it is to about 1-2 m, so a 10 cm move means little and the hold can drift.')) e.target.checked = false } })
  const ndLine = h('div', { class: 'cl-note' }, '…'), ndPos = h('div', { class: 'cl-note' }), ndLast = h('div', { class: 'cl-note' })
  const ndCall = async (path, body) => { try { const st = await api.post(path, body); paintNudge(st) } catch (e) { toast(e.message, 'bad') } }
  const ndMove = (axis, sign) => () => ndCall('/api/nudge/move', { [axis]: sign * +ndStep.value })
  const ndBtn = (label, axis, sign) => h('button', { class: 'btn sm', style: { minWidth: '74px' }, onclick: ndMove(axis, sign) }, label)
  const ndDir = [ndBtn('▲ Forward', 'forward', 1), ndBtn('◀ Left', 'right', -1), ndBtn('Right ▶', 'right', 1), ndBtn('▼ Back', 'forward', -1), ndBtn('⤒ Up', 'up', 1), ndBtn('⤓ Down', 'up', -1)]
  const cellPad = x => h('div', { style: { display: 'flex', justifyContent: 'center' } }, x)
  const ndPad = h('div', { style: { display: 'grid', gridTemplateColumns: 'repeat(3, auto)', gap: '6px', justifyContent: 'start', alignItems: 'center' } },
    h('span'), cellPad(ndDir[0]), cellPad(ndDir[4]), cellPad(ndDir[1]), h('b', { class: 'cl-note', style: { textAlign: 'center' } }, 'nose ↑'), cellPad(ndDir[2]), h('span'), cellPad(ndDir[3]), cellPad(ndDir[5]))
  const ndHold = h('button', { class: 'btn sm primary', onclick: () => {
    if (!confirm('Take position control from the GCS?\n\nThe drone switches to GUIDED and holds where it is. The sticks do nothing in GUIDED.\nTo take back: CH7 HIGH (Loiter) or move the CH6 mode switch.')) return
    ndCall('/api/nudge/hold', { allow_gps: ndGps.checked }) } }, 'Hold here (GUIDED)')
  const ndHome = h('button', { class: 'btn sm', onclick: () => ndCall('/api/nudge/home') }, 'Back over take-off point')
  const ndRel = h('button', { class: 'btn sm ok', onclick: () => ndCall('/api/nudge/release') }, 'Release → Loiter')
  const ndWrap = h('div', { class: 'strip-panel cl-wrap on', style: { display: 'grid', gap: '8px' } },
    h('div', { style: rowStyle }, ndHold, ndRel, ndHome), h('div', { style: { ...rowStyle, alignItems: 'center' } }, h('span', { class: 'cl-note' }, 'Step'), ndStep,
      h('label', { class: 'cl-note', style: { display: 'inline-flex', gap: '6px', alignItems: 'center' } }, ndGps, 'allow without RTK')), ndPad, ndLine, ndPos, ndLast)
  function paintNudge(st) {
    const f = st.fence || {}
    ndLine.textContent = `${st.active ? `HOLDING · heading ${st.yaw_deg}°` : 'not holding'} · ${st.fix_name} on ${st.fix_src}${st.fix >= 5 ? '' : ' (needs RTK float/fixed)'} · fence ${f.enabled ? `${f.radius} m · ceiling ${f.alt_max} m` : 'OFF (nudges blocked)'}`
    const lim = f.radius != null ? f.radius - st.edge : null
    ndPos.textContent = st.pos ? `drone ${num(st.pos.dist, 2)} m from take-off · ${num(st.pos.height, 2)} m high${st.target ? ` | target ${num(st.target.dist, 2)} m · ${num(st.target.height, 2)} m · off target ${num(st.error_cm, 0)} cm` : ''}${lim != null ? ` | limit ${num(lim, 1)} m, ${st.min_height}–${num(f.alt_max - st.edge, 1)} m high` : ''}` : 'no position'
    ndLast.textContent = st.last || ''
    ndDir.forEach(b => { b.disabled = !st.active }); ndHome.disabled = !st.active
  }
  async function nudgeTick() { try { paintNudge(await api.get('/api/nudge')) } catch { ndLine.textContent = 'offline' } }
  const nudgeTimer = setInterval(nudgeTick, 700); nudgeTick()

  // ---------------- soft safety switch (same effect as pressing the hardware button; disarmed only)
  const safeNote = h('div', { class: 'cl-note' }, 'Safety ON blocks the motors (the speed controllers beep). Safety OFF lets them run once armed.')
  const safeBtn = (label, state, msg) => h('button', { class: 'btn sm' + (state === 'on' ? '' : ' danger'), onclick: async () => {
    if (state === 'off' && !confirm('Turn the SAFETY OFF?\n\nThe motors can spin as soon as the drone is armed. Props must be clear of people.')) return
    try { await api.post('/api/cmd/safety', { state, confirm: 'SAFETY' }); toast(msg, 'ok') } catch (e) { toast(e.message, 'bad') } } }, label)
  const safeWrap = h('div', { class: 'strip-panel cl-wrap on', style: { display: 'grid', gap: '8px' } }, h('div', { style: { display: 'flex', gap: '8px', flexWrap: 'wrap' } }, safeBtn('Safety OFF (enable motors)', 'off', 'safety off: the motors beeping should stop'), safeBtn('Safety ON', 'on', 'safety on: motors blocked')), safeNote)

  const side = h('div', { class: 'side' },
    h('section', { class: 'bay' }, S.mode.el),
    h('section', { class: 'bay' }, h('h3', null, icon('shieldok'), 'Readiness'), ready),
    bay('Power', 'battery', 'CNHL 6S · 6200 mAh', S.volt, dense(S.cell, S.cur, S.used, S.rail), dense(S.piw, S.pia, S.pi5, S.pic)),
    bay('Navigation', 'gps', 'Holybro M9N', S.fix, dense(S.pos, S.alt, S.spd)),
    bay('RTK · base station', 'gps', 'base → GCS → Pixhawk', rtkWrap),
    bay('Position nudge · RTK', 'gps', 'GUIDED · 5 m fence', ndWrap),
    bay('Companion · camera & lidar', 'signal', 'refreshes slowly', clWrap),
    bay('Safety switch', 'shieldok', 'soft button', safeWrap),
    bay('Radio · ELRS receiver', 'signal', 'power switch', elrsWrap),
    bay('Sensors', 'signal', 'ideal compass 250–650 mG', dense(S.c1, S.c2, S.rng, S.flow, S.vib, S.ekf)),
    h('section', { class: 'bay' }, h('h3', null, icon('activity'), 'Autopilot health'), h('div', { class: 'strip-panel', style: { padding: '10px 12px', borderRadius: '10px' } }, sensGrid)),
    songs)
  root.append(h('div', { class: 'dash' }, stage, side))

  let alarmKey = ''
  function paintAlarms(s) {
    const list = computeAlarms(s, store.messages, PV), key = JSON.stringify(list)
    if (key === alarmKey) return; alarmKey = key
    const bad = list.filter(a => a.kind === 'bad').length
    alarms.className = 'alarms glass ' + (!list.length ? 'ok' : bad ? 'bad' : 'warn')
    alarmHead.replaceChildren(h('b', null, !list.length ? 'Nothing is failing' : `${list.length} problem${list.length > 1 ? 's' : ''}${bad ? ` · ${bad} serious` : ''}`))
    alarmList.replaceChildren(...list.map(a => h('div', { class: 'arow ' + a.kind }, h('span', { class: 'dot ' + a.kind }), h('div', null, h('b', null, a.text), a.hint ? h('small', null, a.hint) : null))))
  }

  // ---------------- live updates
  let lastLogN = -1
  const unsub = subscribe(s => {
    if (!s) return
    const up = !!s.connected
    emptyBox.hidden = up; paintModes(s); pfdBox.hidden = !up
    if (up) loadPV()
    mini.update(s); paintAlarms(s)
    if (!up) {                                           // never show stale numbers as if they were live
      Object.values(S).forEach(x => x.set('–'))
      readyHead.replaceChildren(icon('alert'), h('b', null, 'No link to the autopilot')); readyList.replaceChildren(); ready.className = 'ready-strip'
      armBtn.disabled = disBtn.disabled = true; sensGrid.replaceChildren()
      return
    }
    if (viewer && up && s.att) viewer.setAttitude(s.att.roll, s.att.pitch, s.att.yaw)
    if (viewer) viewer.setMotors(up && s.servo ? s.servo.slice(0, 4).map(p => (p > 1040 ? Math.min(1, (p - 1000) / 400) : 0)) : [0, 0, 0, 0])
    if (up && s.att) { drawAttitude(pfd, s.att.roll, s.att.pitch); pfdTxt.textContent = `${num(s.att.roll, 0)}° roll · ${num(s.att.pitch, 0)}° pitch · ${num((s.att.yaw + 360) % 360, 0)}°` }
    const v = s.vehicle
    if (v) { const sw = s.rc && s.rc.chan && s.rc.age < 2 ? s.rc.chan[5] : null
      S.mode.set(MODE_NAME[v.mode] || v.mode, { kind: v.armed ? 'warn' : 'ok', note: `${v.armed ? 'ARMED' : 'disarmed'}${sw ? ` · CH6 switch ${sw} µs` : ''}` }) }
    songBtns.forEach(b => { b.disabled = !!(v && v.armed) })
    armBtn.disabled = !up || (v && v.armed); disBtn.disabled = !up || !(v && v.armed)
    // readiness
    const pre = (s.prearm || []).map(t => t.replace(/^PreArm: /, '').replace(/^Arm: /, ''))
    const armed = up && v && v.armed
    const kind = !up ? '' : armed ? 'warn' : pre.length ? 'bad' : 'ok'
    ready.className = 'ready-strip ' + kind
    readyHead.replaceChildren(icon(armed ? 'zap' : pre.length || !up ? 'alert' : 'shieldok'), h('b', null, !up ? 'No link to the autopilot' : armed ? 'Armed' : pre.length ? `Not ready to arm — ${pre.length} blocking` : 'Ready to arm'))
    readyList.replaceChildren(...(up && pre.length && !armed ? pre.map(t => h('li', null, t)) : []))
    // power
    if (s.batt) {
      const vv = s.batt.voltage || 0
      const crt = PV.BATT_CRT_VOLT ?? 19.8, low = PV.BATT_LOW_VOLT ?? 20.4, arm = PV.BATT_ARM_VOLT ?? 21
      S.volt.set(vv > 5 ? `${num(vv, 2)} V` : 'no pack', { kind: vv < 5 ? 'warn' : vv < crt ? 'bad' : vv < low ? 'warn' : 'ok', pct: ((vv - 19.8) / (25.2 - 19.8)) * 100, note: vv > 5 ? `low ${low} V · critical ${crt} V · arm above ${arm} V` : 'plug the pack into the PM07' })
      S.cell.set(vv > 5 ? `${num(vv / 6, 2)} V` : '–'); S.cur.set(s.batt.current != null ? `${num(s.batt.current, 1)} A` : '–')
      S.used.set(s.batt.consumed_mah != null ? `${s.batt.consumed_mah} mAh · ${s.batt.remaining >= 0 ? s.batt.remaining + ' %' : '–'}` : '–')
    }
    if (s.power) S.rail.set(`${num(s.power.vservo, 2)} V`, { kind: s.power.vservo < 4 ? 'warn' : '' })
    const pi = s.pi
    if (pi && pi.ok) {
      S.piw.set(`≈ ${num(pi.watts_est, 1)} W`); S.pia.set(`≈ ${num(pi.amps_est, 2)} A @ 5.1 V`)
      S.pi5.set(pi.undervolt_now ? 'UNDER-VOLTAGE' : pi.flags.length ? 'dipped earlier' : 'OK', { kind: pi.undervolt_now ? 'bad' : pi.flags.length ? 'warn' : 'ok' })
      S.pic.set(`${pi.cpu_pct} % · ${pi.temp_c != null ? num(pi.temp_c, 0) : '–'} °C`, { kind: pi.temp_c > 75 ? 'warn' : '' })
    } else for (const c of [S.piw, S.pia, S.pi5, S.pic]) c.set('no Pi')
    // navigation
    if (s.gps) {
      const g = s.gps; S.fix.set(fix(g.fix), { kind: g.fix >= 3 ? 'ok' : 'warn', note: `${g.sats} satellites · HDOP ${g.hdop != null ? num(g.hdop, 2) : '–'}` })
      S.pos.set(g.fix >= 2 ? `${num(g.lat, 6)}, ${num(g.lon, 6)}` : 'no position yet')
    }
    if (s.pos) S.alt.set(`${num(s.pos.rel_alt, 1)} m`)
    if (s.hud) S.spd.set(`${num(s.hud.groundspeed, 1)} m/s · ${s.hud.heading}°`)
    // sensors
    for (const [i, key] of [[0, 'c1'], [1, 'c2']]) {
      const m = s.mags && s.mags.find(x => x.id === i)
      if (!m) { S[key].set('–'); continue }
      const okm = m.mag >= COMPASS_OK[0] && m.mag <= COMPASS_OK[1]
      S[key].set(`${num(m.mag, 0)} mG`, { kind: okm ? 'ok' : 'warn' })
    }
    S.rng.set(s.range ? `${num(s.range.m, 2)} m` : 'no data', { kind: s.range ? 'ok' : 'warn' })
    S.flow.set(s.flow ? `${s.flow.qual} / 255` : 'no data', { kind: s.flow ? (s.flow.qual > 60 ? 'ok' : 'warn') : 'warn' })
    if (s.vib) { const mx = Math.max(s.vib.x, s.vib.y, s.vib.z); S.vib.set(`${num(s.vib.x, 1)}  ${num(s.vib.y, 1)}  ${num(s.vib.z, 1)}`, { kind: mx < 30 ? 'ok' : mx < 60 ? 'warn' : 'bad', note: s.vib.clip.some(c => c) ? `clipping: ${s.vib.clip.join(' / ')}` : 'no clipping' }) }
    if (s.ekf) S.ekf.set(num(s.ekf.compass_var, 3), { kind: s.ekf.compass_var < 0.5 ? 'ok' : 'warn' })
    if (s.sys) sensGrid.replaceChildren(...s.sys.sensors.filter(x => x.enabled || x.present).map(x => h('div', null, h('span', { class: 'dot ' + (x.healthy ? 'ok' : 'bad') }), SHORT[x.name] || x.name)))
    if (store.messages.length !== lastLogN) {
      lastLogN = store.messages.length
      const stick = tape.scrollHeight - tape.scrollTop - tape.clientHeight < 40
      tape.replaceChildren(...store.messages.slice(-80).map(m => h('div', { class: 's' + m.sev }, h('time', null, new Date(m.t * 1000).toLocaleTimeString([], { hour12: false })), m.text)))
      if (stick) tape.scrollTop = tape.scrollHeight
    }
  })
  return () => { unsub(); clearInterval(clTimer); clearInterval(elrsTimer); clearInterval(rtkTimer); clearInterval(nudgeTimer); mini.dispose(); viewer && viewer.dispose() }
}
