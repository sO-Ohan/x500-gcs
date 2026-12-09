import { h, toast } from '../ui.js'
import { icon } from '../icons.js'
import { store, subscribe, num } from '../store.js'

// Hand tests for the optical-flow sensor. Props off, drone in your hands. Nothing is written to the drone.
const D2R = Math.PI / 180
const mean = a => a.reduce((s, v) => s + v, 0) / (a.length || 1)
const rms = a => Math.sqrt(mean(a.map(v => v * v)))
const corr = (a, b) => { const ma = mean(a), mb = mean(b); let n = 0, da = 0, db = 0; for (let i = 0; i < a.length; i++) { n += (a[i] - ma) * (b[i] - mb); da += (a[i] - ma) ** 2; db += (b[i] - mb) ** 2 } return da && db ? n / Math.sqrt(da * db) : 0 }
const slope = (x, y) => { const mx = mean(x), my = mean(y); let n = 0, d = 0; for (let i = 0; i < x.length; i++) { n += (x[i] - mx) * (y[i] - my); d += (x[i] - mx) ** 2 } return d ? n / d : 0 }
const pct = (a, p) => { const s = [...a].sort((x, y) => x - y); return s[Math.min(s.length - 1, Math.floor(p * s.length))] }

const STEPS = [
  { id: 'tilt', secs: 12, title: '1 · Tilt test', how: 'Hold the drone level in your hands, 0.5–1 m above the floor. Rock it side to side, then nose up and down, slowly, a few times.' },
  { id: 'fwd', secs: 8, title: '2 · Slide forward', how: 'Keep it level and slide it smoothly FORWARD (the way the nose points), about 1 m, then stop. Once or twice.' },
  { id: 'right', secs: 8, title: '3 · Slide right', how: 'Keep it level and slide it smoothly to the RIGHT, about 1 m, then stop. Once or twice.' },
]

function evalTilt(S) {
  const rows = []
  const gx = S.map(p => p.rr * D2R), gy = S.map(p => p.pr * D2R)
  const rx = S.map((p, i) => p.fx + gx[i]), ry = S.map((p, i) => p.fy + gy[i])      // the message carries (flow - gyro); add the gyro back to get the sensor's own rate
  const moved = Math.max(rms(gx), rms(gy)) / D2R
  if (moved < 8) return { rows: [{ kind: 'bad', text: `Not enough tilting (${num(moved, 0)}°/s)`, hint: 'Tilt it more and run the test again.' }], ok: false }
  const axis = (name, r, g, other) => {
    const c = corr(r, g), cx = corr(r, other)
    if (c >= 0.6) rows.push({ kind: 'ok', text: `${name} axis follows the gyro (r = ${num(c, 2)})`, hint: 'Direction is right.' })
    else if (c <= -0.6) rows.push({ kind: 'bad', text: `${name} axis is REVERSED (r = ${num(c, 2)})`, hint: 'The sensor is mounted rotated 180°. Position hold would run away. FLOW_ORIENT_YAW needs changing.' })
    else if (Math.abs(cx) >= 0.6) rows.push({ kind: 'bad', text: `${name} axis is SWAPPED with the other axis`, hint: 'The sensor is rotated 90°. FLOW_ORIENT_YAW needs changing.' })
    else rows.push({ kind: 'warn', text: `${name} axis is unclear (r = ${num(c, 2)})`, hint: 'Rock it more steadily, over a textured floor, and run it again.' })
    return c
  }
  const c1 = axis('Roll', rx, gx, gy), c2 = axis('Pitch', ry, gy, gx)
  const k = (slope(gx, rx) + slope(gy, ry)) / 2
  if (c1 >= 0.6 && c2 >= 0.6) rows.push(k >= 0.75 && k <= 1.25 ? { kind: 'ok', text: `Scale looks right (${num(k * 100, 0)} % of the gyro)`, hint: '' }
    : { kind: 'warn', text: `Sensor reads ${num(k * 100, 0)} % of the real rotation`, hint: 'Hand tilts also move the sensor 14 cm off the Pixhawk, so recheck this in a free hover before changing FLOW_FXSCALER.' })
  const q10 = pct(S.map(p => p.q), 0.1)
  rows.push(q10 >= 50 ? { kind: 'ok', text: `Quality stayed up (lowest 10 %: ${q10})`, hint: '' } : { kind: 'warn', text: `Quality dipped to ${q10} / 255`, hint: 'Needs a textured, well-lit floor. A plain or shiny floor will not work.' })
  return { rows, ok: rows.every(r => r.kind !== 'bad') && c1 >= 0.6 && c2 >= 0.6 }
}

function evalSlide(S, dir) {
  const rows = [], want = dir === 'fwd' ? 'forward' : 'right'
  const main = S.map(p => dir === 'fwd' ? p.vf : p.vr), cross = S.map(p => dir === 'fwd' ? p.vr : p.vf)
  const top = Math.max(...main.map(Math.abs)), i = main.findIndex(v => Math.abs(v) === top), tcross = Math.max(...cross.map(Math.abs))
  if (top < 0.08) return { rows: [{ kind: 'warn', text: `The drone's own speed estimate barely moved (${num(top, 2)} m/s)`, hint: 'Slide a little faster over a textured floor. If it still stays flat, the estimator may only use the flow sensor once motors are armed.' }], ok: false }
  const sgn = main[i]
  rows.push(sgn > 0 ? { kind: 'ok', text: `It saw you moving ${want} (peak ${num(top, 2)} m/s)`, hint: 'Direction is right.' }
    : { kind: 'bad', text: `It saw you moving the OPPOSITE way (${num(sgn, 2)} m/s)`, hint: 'Position hold would run away. The sensor is mounted rotated; FLOW_ORIENT_YAW needs changing.' })
  rows.push(tcross <= 0.6 * top ? { kind: 'ok', text: 'The other axis stayed quiet', hint: '' } : { kind: 'warn', text: `The other axis moved too (${num(tcross, 2)} m/s)`, hint: 'Slide in a straighter line, or the axes are mixed.' })
  return { rows, ok: sgn > 0 && tcross <= 0.6 * top }
}

export async function mount(root) {
  root.style.padding = '4px 18px 18px 6px'
  const results = {}, buf = []
  let run = null, tick = null, snap = null

  const tiles = {}
  const tile = (id, label) => { const v = h('b', { class: 'dv' }, '–'); tiles[id] = v; return h('div', { class: 'cell' }, h('span', { class: 'k' }, label), v) }
  const live = h('div', { class: 'card fc-live' }, h('div', { class: 'dgrid' },
    tile('q', 'Flow quality'), tile('h', 'Height (rangefinder)'), tile('fx', 'Flow roll axis'), tile('fy', 'Flow pitch axis'),
    tile('gx', 'Gyro roll'), tile('gy', 'Gyro pitch'), tile('vf', 'Speed forward (EKF)'), tile('vr', 'Speed right (EKF)')))
  const warn = h('div', { class: 'fc-warn' })
  const verdict = h('div', { class: 'fc-verdict' })
  const cards = STEPS.map(st => {
    const status = h('span', { class: 'chip' }, 'not run'), body = h('div', { class: 'fc-res' }), timer = h('span', { class: 'muted fc-timer' })
    const btn = h('button', { class: 'btn primary', onclick: () => start(st) }, icon('play'), 'Start')
    return { st, status, body, timer, btn, el: h('div', { class: 'card fc-step' }, h('div', { class: 'row' }, h('b', null, st.title), h('div', { class: 'grow' }), timer, status), h('p', { class: 'muted' }, st.how), h('div', { class: 'row' }, btn), body) }
  })

  function paintStep(c) {
    const r = results[c.st.id]
    c.status.className = 'chip ' + (!r ? '' : r.ok ? 'ok' : 'bad'); c.status.textContent = !r ? 'not run' : r.ok ? 'passed' : 'check this'
    c.body.replaceChildren(...(r ? r.rows.map(x => h('div', { class: 'fc-row ' + x.kind }, icon(x.kind === 'ok' ? 'check' : 'alert'), h('div', null, h('b', null, x.text), x.hint ? h('small', null, x.hint) : null))) : []))
    paintVerdict()
  }
  function paintVerdict() {
    const done = STEPS.filter(s => results[s.id]), all = done.length === STEPS.length, bad = done.some(s => !results[s.id].ok)
    verdict.className = 'fc-verdict ' + (!all ? '' : bad ? 'bad' : 'ok')
    verdict.replaceChildren(...(!done.length ? [h('b', null, 'Run the three tests, props off.'), h('small', null, 'Then this box tells you whether the flow sensor can be trusted.')]
      : !all ? [h('b', null, `${done.length} of 3 tests done`), h('small', null, bad ? 'One needs attention, see below.' : 'Keep going.')]
      : bad ? [icon('alert'), h('div', null, h('b', null, 'Not ready: fix the red items first.'), h('small', null, 'Do not try FlowHold or Loiter until all three pass.'))]
        : [icon('shieldok'), h('div', null, h('b', null, 'The flow sensor looks right.'), h('small', null, 'Directions are correct. Next: a tethered free hover (not on the rig) with the kill switch ready. This does not prove it holds position yet.'))]))
  }

  function start(st) {
    if (run) return
    if (!snap || !snap.connected) return toast('connect the drone first', 'warn')
    if (snap.vehicle && snap.vehicle.armed) return toast('disarm first, and take the props off', 'bad')
    if (!snap.flow || !snap.pos) return toast('no flow data from the drone', 'bad')
    buf.length = 0; run = { st, t0: Date.now() }
    const c = cards.find(x => x.st.id === st.id); c.btn.disabled = true; c.status.className = 'chip warn'; c.status.textContent = 'recording'
    tick = setInterval(() => {
      const left = st.secs - (Date.now() - run.t0) / 1000
      c.timer.textContent = `${Math.max(0, Math.ceil(left))} s`
      if (left <= 0) finish(c)
    }, 200)
  }
  function finish(c) {
    clearInterval(tick); const st = run.st; run = null; c.timer.textContent = ''; c.btn.disabled = false
    if (buf.length < 20) results[st.id] = { ok: false, rows: [{ kind: 'bad', text: 'Almost no data arrived', hint: 'Check the link and run it again.' }] }
    else results[st.id] = st.id === 'tilt' ? evalTilt(buf) : evalSlide(buf, st.id)
    paintStep(c)
  }

  root.append(h('div', { class: 'flowpage' },
    h('div', { class: 'col' },
      h('div', { class: 'card fc-intro' }, h('h2', null, 'Can I trust the flow sensor?'),
        h('p', null, 'Props off. Hold the drone in your hands and do the three short tests. It only reads data; nothing is changed on the drone. The rig cannot do this job, because a rig cannot slide across the floor.'), warn),
      ...cards.map(c => c.el)),
    h('div', { class: 'col' }, verdict, live,
      h('div', { class: 'card muted' }, h('small', null, 'How it works: when you tilt the drone, the flow sensor must see the same rotation as the gyro. When you slide it, the drone\'s own speed estimate must show the same direction you moved. If either is backwards, position hold would push the drone the wrong way.')))))
  cards.forEach(paintStep)

  const unsub = subscribe(s => {
    if (!s) return
    snap = s
    const up = !!s.connected, f = s.flow, a = s.att
    warn.className = 'fc-warn' + (up && s.vehicle && s.vehicle.armed ? ' on' : ''); warn.textContent = up && s.vehicle && s.vehicle.armed ? 'The drone is ARMED. Disarm it and take the props off before testing.' : ''
    const yaw = a ? a.yaw * D2R : 0, v = s.pos, vf = v ? v.vx * Math.cos(yaw) + v.vy * Math.sin(yaw) : 0, vr = v ? -v.vx * Math.sin(yaw) + v.vy * Math.cos(yaw) : 0
    const set = (id, text, kind = '') => { const e = tiles[id]; if (e.textContent !== text) e.textContent = text; e.className = 'dv ' + kind }
    set('q', up && f ? `${f.qual} / 255` : '–', up && f ? (f.qual > 60 ? 'ok' : 'warn') : ''); set('h', up && s.range ? `${num(s.range.m, 2)} m` : '–')
    set('fx', up && f ? `${num(f.fx, 2)} rad/s` : '–'); set('fy', up && f ? `${num(f.fy, 2)} rad/s` : '–')
    set('gx', up && a ? `${num(a.rr, 0)} °/s` : '–'); set('gy', up && a ? `${num(a.pr, 0)} °/s` : '–')
    set('vf', up && v ? `${num(vf, 2)} m/s` : '–'); set('vr', up && v ? `${num(vr, 2)} m/s` : '–')
    if (run && up && f && a && v) buf.push({ fx: f.fx, fy: f.fy, rr: a.rr, pr: a.pr, q: f.qual, vf, vr })
  })
  return () => { clearInterval(tick); unsub() }
}
