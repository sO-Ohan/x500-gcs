// Tuning rig page: a guided coach for PID tuning on the tripod rig.
// Idea in one line: BLUE is what the autopilot asked for, RED is what the drone did. Tuning = make red follow blue without shaking.
// This page only reads telemetry and edits gains; it never arms or spins motors. The red button force-disarms (only ever cuts thrust).
// Auto-tune: a panel that measures each tilt-and-release and nudges gains by itself (backend/gcs/autotune.py). It only writes gains; the throttle stays on your radio.
// Live view: props spin on the 3D rig by the real motor outputs, a motor pad shows each motor, a plain sentence says what the autopilot is doing, and an activity feed logs every change.
import { h, toast, confirmBox } from '../ui.js'
import { icon } from '../icons.js'
import { store, subscribe, onSamples, num } from '../store.js'
import { api } from '../api.js'
import { createViewer } from '../viewer3d.js'

const AXES = {
  roll: { id: 'roll', n: 1, label: 'Roll', pfx: 'RLL', ang: 'roll' },
  pitch: { id: 'pitch', n: 2, label: 'Pitch', pfx: 'PIT', ang: 'pitch' },
  yaw: { id: 'yaw', n: 3, label: 'Yaw', pfx: 'YAW', ang: 'yaw' },
}
const PARAM = { P: a => `ATC_RAT_${a.pfx}_P`, I: a => `ATC_RAT_${a.pfx}_I`, D: a => `ATC_RAT_${a.pfx}_D`, ANG: a => `ATC_ANG_${a.pfx}_P`, FF: a => `ATC_RAT_${a.pfx}_FF`, FLTT: a => `ATC_RAT_${a.pfx}_FLTT`, FLTD: a => `ATC_RAT_${a.pfx}_FLTD` }
const KNOB_LABEL = { P: 'P · push back', I: 'I · hold angle', D: 'D · damping', ANG: 'Angle P · snap to level', FF: 'FF · feed-forward', FLTT: 'Target filter (Hz)', FLTD: 'D filter (Hz)' }

// the coach: each step says what to do in a few words, which axis to watch and which gain to nudge
const STEPS = [
  { id: 'ready', title: 'Get ready', goal: 'Make the rig safe, then watch what the drone does.', icon: 'shield', axis: 'roll',
    todo: ['Tripod clamped, head friction set, wires clear of the props', 'Head travel is set to 40°, your rig limit. No need to press Limit lean', 'Know where EMERGENCY STOP is'] },
  { id: 'capture', title: 'Start the scope', goal: 'Blue is what the autopilot asked. Red is what the drone did.', icon: 'activity', axis: 'roll',
    todo: ['Press Start capture', 'Hold the throttle steady with the radio', 'Flick the roll stick and let go, or tap the arm by hand'] },
  { id: 'roll-p', title: 'Roll · P', goal: 'Red should chase blue fast, with no shaking.', icon: 'rig', axis: 'roll', knob: 'P',
    todo: ['Flick the roll stick, watch red chase blue', 'Too soft? press +10 %', 'Shaking? press −10 %. Stop at the first light shake, then go back about 25 %'] },
  { id: 'roll-d', title: 'Roll · D', goal: 'Calm the overshoot after each flick.', icon: 'rig', axis: 'roll', knob: 'D',
    todo: ['Flick again and watch the wiggle after the move', 'Wiggles? press +10 % on D', 'Motors hot or buzzing? go back down'] },
  { id: 'roll-i', title: 'Roll · I', goal: 'Hold the angle when something pushes the drone.', icon: 'rig', axis: 'roll', knob: 'I',
    todo: ['Rule of thumb: I about the same as P', 'Press "Set I = P" below', 'Push the arm lightly and let go: it should return and stay'], action: 'iEqualsP' },
  { id: 'roll-a', title: 'Roll · Angle P', goal: 'How eagerly it returns to level.', icon: 'rig', axis: 'roll', knob: 'ANG',
    todo: ['Raise in +10 % steps for a snappier return', 'If it overshoots level, step back', 'Typical range 4.5 to 8'] },
  { id: 'pitch', title: 'Pitch', goal: 'Same frame, same numbers. Copy roll, then check.', icon: 'rig', axis: 'pitch', knob: 'P',
    todo: ['Press "Copy roll gains to pitch"', 'Flick the pitch stick', 'Fine-tune with the same +10 % / −10 % rule'], action: 'copyRoll' },
  { id: 'yaw', title: 'Yaw', goal: 'Smooth turns, no hunting left and right.', icon: 'rotate', axis: 'yaw', knob: 'P',
    todo: ['Nudge the yaw stick for a slow turn', 'Hunting side to side? lower P', 'Too lazy to turn? raise P slowly'] },
  { id: 'save', title: 'Save it', goal: 'Keep what works. You can always undo.', icon: 'check', axis: 'roll',
    todo: ['Press Save snapshot', 'Next flight: hover low in STABILIZE first', 'Only then try Loiter and the notch filter'], action: 'save' },
]

// three little pictures of what a response looks like; the live verdict lights one of them
const THUMB = {
  soft: '<path d="M4 44h30v-30h72" stroke="#3f6f9a" stroke-width="2.4" fill="none"/><path d="M4 44h30C50 44 62 40 80 26 100 16 110 14 126 14" stroke="#c25b5b" stroke-width="2.4" fill="none"/>',
  good: '<path d="M4 44h30v-30h72" stroke="#3f6f9a" stroke-width="2.4" fill="none"/><path d="M4 44h30c4 0 7-26 16-30 6-2 8 1 12 0s8-1 12-1h50" stroke="#c25b5b" stroke-width="2.4" fill="none"/>',
  shaky: '<path d="M4 44h30v-30h72" stroke="#3f6f9a" stroke-width="2.4" fill="none"/><path d="M4 44h30c4 0 6-30 10-30s4 18 8 18 4-20 8-20 4 16 8 16 4-14 8-14 4 10 8 10 4-8 8-8 4 4 8 4 4-2 8-2" stroke="#c25b5b" stroke-width="2.4" fill="none"/>',
}
const VERDICT = {
  none: ['', 'Press Start capture'], idle: ['', 'Nothing to measure yet: flick the stick or tap the arm'],
  soft: ['soft', 'Too soft: raise this gain +10 %'], good: ['good', 'Looks right: go to the next step'], shaky: ['shaky', 'Shaking: lower this gain −10 %'],
}
const WINDOW = 10

export async function mount(root) {
  root.style.padding = '4px 18px 18px 6px'
  let step = 0, mode = 'rate', frozen = false, capturing = false, backedUp = false, tiltMax = 40, verdict = 'none', goodSince = 0
  let autoAxis = null
  const axisOf = () => AXES[autoAxis || STEPS[step].axis]
  const buf = { 1: [], 2: [], 3: [] }, att = [], tgt = [], mhist = []
  const MCOL = ['#3f6f9a', '#c25b5b', '#d49a33', '#4f9a71']
  const orig = {}, P = {}, META = {}

  // ------------------------------------------------------------ 3D stage
  const host = h('div', { class: 'viewer-host' }), readout = h('div', { class: 'glass tiltbox' })
  const bl = h('div', { class: 'bl' })
  const stage = h('div', { class: 'stage' }, host, h('div', { class: 'tl' }, ...[['front', 'Front'], ['iso', 'Iso'], ['side', 'Side']].map(([v, t]) => h('button', { class: 'tool', onclick: () => viewer && viewer.view(v) }, t))), bl, h('div', { class: 'br' }, readout))
  let viewer = null
  createViewer(host, { directions: false }).then(v => { viewer = v; v.setRig(true, { tiltMax }); v.view('front') })

  // ------------------------------------------------------------ scope
  const canvas = h('canvas', { width: 900, height: 250, class: 'scope-canvas' })
  const segMode = h('div', { class: 'seg' })
  const legend = h('span', { class: 'legend2' })
  const paintLegend = () => legend.replaceChildren(...(mode === 'motors' ? [1, 2, 3, 4].map(n => h('span', null, h('i', { style: { background: MCOL[n - 1] } }, ''), 'M' + n)) : [h('span', null, h('i', { style: { background: '#3f6f9a' } }), 'asked for'), h('span', null, h('i', { style: { background: '#c25b5b' } }), 'actually did')]))
  const paintSeg = () => { paintLegend(); segMode.replaceChildren(...[['rate', 'Fast loop'], ['angle', 'Angle'], ['motors', 'Motors']].map(([m, t]) => h('button', { class: m === mode ? 'on' : '', onclick: () => { mode = m; paintSeg() } }, t))) }
  const capBtn = h('button', { class: 'btn primary', onclick: toggleCapture }), frzBtn = h('button', { class: 'btn', onclick: () => { frozen = !frozen; paintBtns() } })
  const axisChip = h('span', { class: 'chip info' })
  const paintBtns = () => { capBtn.replaceChildren(icon(capturing ? 'pause' : 'play'), capturing ? 'Stop capture' : 'Start capture'); frzBtn.textContent = frozen ? 'Resume' : 'Freeze' }
  async function toggleCapture() {
    if (!store.snap || !store.snap.connected) return toast('connect the Pixhawk first', 'warn')
    try { if (!capturing) { await api.post('/api/tune/start', { mask: 7, hz: 50 }); buf[1].length = buf[2].length = buf[3].length = att.length = tgt.length = 0 } else await api.post('/api/tune/stop'); capturing = !capturing; paintBtns() } catch (e) { toast(e.message, 'bad') }
  }
  const offS = onSamples(batch => {
    if (frozen) return
    for (const x of batch) { if (x.k === 'PID_TUNING' && buf[x.axis]) buf[x.axis].push(x); else if (x.k === 'ATTITUDE') att.push(x); else if (x.k === 'ATTITUDE_TARGET') tgt.push(x) }
    const cut = Date.now() / 1000 - WINDOW - 1
    for (const a of [buf[1], buf[2], buf[3], att, tgt]) while (a.length && a[0].t < cut) a.shift()
  })
  function series() {
    const A = axisOf()
    if (mode === 'rate') return buf[A.n].map(x => ({ t: x.t, des: x.des, ach: x.ach }))
    const out = []; let j = 0
    for (const a of att) { while (j < tgt.length - 1 && tgt[j + 1].t <= a.t) j++; if (tgt[j]) out.push({ t: a.t, des: tgt[j][A.ang], ach: a[A.ang] }) }
    return out
  }
  function draw() {
    const r = canvas.getBoundingClientRect(), dpr = Math.min(devicePixelRatio || 1, 2)
    if (!r.width || !r.height) return
    if (canvas.width !== Math.round(r.width * dpr) || canvas.height !== Math.round(r.height * dpr)) { canvas.width = Math.round(r.width * dpr); canvas.height = Math.round(r.height * dpr) }
    const g = canvas.getContext('2d'), W = r.width, H = r.height, now = Date.now() / 1000, t0 = now - WINDOW
    g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H)
    if (mode === 'motors') return drawMotors(g, W, H, t0)
    const S = series().filter(x => x.t >= t0)
    let hi = 10; for (const x of S) hi = Math.max(hi, Math.abs(x.des), Math.abs(x.ach)); hi = Math.ceil(hi / 10) * 10 * 1.1
    const X = t => ((t - t0) / WINDOW) * W, Y = v => H / 2 - (v / hi) * (H / 2 - 12)
    g.strokeStyle = 'rgba(31,43,58,.13)'; g.lineWidth = 1; g.font = '11px system-ui'; g.fillStyle = 'rgba(31,43,58,.6)'
    const stepv = Math.max(10, Math.round(hi / 4 / 10) * 10)
    for (let v = -Math.floor(hi / stepv) * stepv; v <= hi; v += stepv) { g.beginPath(); g.moveTo(0, Y(v)); g.lineTo(W, Y(v)); g.stroke(); g.fillText(v + (mode === 'rate' ? '°/s' : '°'), 6, Y(v) - 3) }
    for (let s = 0; s <= WINDOW; s += 2) { g.beginPath(); g.moveTo(X(t0 + s), 0); g.lineTo(X(t0 + s), H); g.stroke() }
    if (S.length < 2) { g.fillStyle = 'rgba(31,43,58,.6)'; g.font = '15px system-ui'; g.fillText(store.snap && store.snap.connected ? 'Press Start capture, then flick the stick or tap the arm' : 'Connect the Pixhawk to see the live scope', 18, H / 2 - 8); return }
    g.fillStyle = 'rgba(194,91,91,.14)'; g.beginPath(); S.forEach((x, i) => (i ? g.lineTo(X(x.t), Y(x.ach)) : g.moveTo(X(x.t), Y(x.ach)))); for (let i = S.length - 1; i >= 0; i--) g.lineTo(X(S[i].t), Y(S[i].des)); g.closePath(); g.fill()
    const line = (k, c, w) => { g.strokeStyle = c; g.lineWidth = w; g.beginPath(); S.forEach((x, i) => (i ? g.lineTo(X(x.t), Y(x[k])) : g.moveTo(X(x.t), Y(x[k])))); g.stroke() }
    line('des', '#3f6f9a', 2.4); line('ach', '#c25b5b', 2)
  }
  function drawMotors(g, W, H, t0) {
    const X = t => ((t - t0) / WINDOW) * W, Y = v => H - 14 - (v / 100) * (H - 28)
    g.strokeStyle = 'rgba(31,43,58,.13)'; g.lineWidth = 1; g.font = '11px system-ui'; g.fillStyle = 'rgba(31,43,58,.6)'
    for (const v of [0, 25, 50, 75, 100]) { g.beginPath(); g.moveTo(0, Y(v)); g.lineTo(W, Y(v)); g.stroke(); g.fillText(v + ' %', 6, Y(v) - 3) }
    for (let s2 = 0; s2 <= WINDOW; s2 += 2) { g.beginPath(); g.moveTo(X(t0 + s2), 0); g.lineTo(X(t0 + s2), H); g.stroke() }
    const S = mhist.filter(x => x.t >= t0)
    if (S.length < 2) { g.fillStyle = 'rgba(31,43,58,.6)'; g.font = '15px system-ui'; g.fillText('Connect the Pixhawk: each line is one motor output', 18, H / 2 - 8); return }
    for (let m = 0; m < 4; m++) { g.strokeStyle = MCOL[m]; g.lineWidth = 2; g.beginPath(); S.forEach((x, i) => (i ? g.lineTo(X(x.t), Y(x.m[m])) : g.moveTo(X(x.t), Y(x.m[m])))); g.stroke() }
  }
  let raf = 0; const loop = () => { raf = requestAnimationFrame(loop); if (!frozen) draw() }; loop()

  // ------------------------------------------------------------ live verdict (soft / good / shaky)
  const thumbs = h('div', { class: 'thumbs' }, ['soft', 'good', 'shaky'].map(k => h('div', { class: 'thumb', 'data-k': k }, h('svg', { viewBox: '0 0 130 56' }), h('span', null, { soft: 'Too soft', good: 'Just right', shaky: 'Shaking' }[k]))))
  thumbs.querySelectorAll('.thumb').forEach(t => { const svgW = document.createElement('div'); svgW.innerHTML = `<svg viewBox="0 0 130 56" aria-hidden="true">${THUMB[t.dataset.k]}</svg>`; t.firstChild.replaceWith(svgW.firstChild) })
  const verdictLine = h('div', { class: 'verdict' }), nums = h('div', { class: 'stats' })
  function analyse() {
    const A = axisOf(), S = buf[A.n].filter(x => x.t > Date.now() / 1000 - 4)
    let v = 'none', info = {}
    if (S.length >= 60) {
      const err = S.map(x => x.des - x.ach), rms = Math.sqrt(err.reduce((a, b) => a + b * b, 0) / err.length), peak = Math.max(...S.map(x => Math.abs(x.des)))
      const N = Math.min(S.length, 200), e = err.slice(-N), mean = e.reduce((a, b) => a + b, 0) / N; let bf = 0, ba = 0
      for (let f = 1; f <= 24; f += 0.5) { let re = 0, im = 0; for (let i = 0; i < N; i++) { const a = 2 * Math.PI * f * i / 50, w = e[i] - mean; re += w * Math.cos(a); im += w * Math.sin(a) } const m = 2 * Math.hypot(re, im) / N; if (m > ba) { ba = m; bf = f } }
      info = { rms, peak, ba, bf }
      v = peak < 5 && ba < 6 ? 'idle' : ba > 6 && bf > 3 ? 'shaky' : rms > 14 ? 'soft' : 'good'
    } else if (capturing || store.snap) v = capturing ? 'idle' : 'none'
    verdict = v
    thumbs.querySelectorAll('.thumb').forEach(t => t.classList.toggle('on', t.dataset.k === v))
    const [kind, text] = VERDICT[v]; verdictLine.className = 'verdict ' + kind
    const pn = STEPS[step].knob ? KNOB_LABEL[STEPS[step].knob].split(' · ')[0] : ''
    verdictLine.textContent = v === 'soft' || v === 'shaky' ? text.replace('this gain', pn ? `${pn} (${AXES[STEPS[step].axis].label})` : 'this gain') : text
    nums.replaceChildren(...(info.rms !== undefined ? [stat('Tracking error', `${num(info.rms, 1)} °/s`, info.rms < 6 ? 'ok' : info.rms < 14 ? 'warn' : 'bad'), stat('Shaking', info.ba > 6 && info.bf > 3 ? `${num(info.ba, 0)} °/s @ ${num(info.bf, 0)} Hz` : 'none', info.ba > 6 && info.bf > 3 ? 'bad' : 'ok')] : []))
    if (v === 'good') { goodSince = goodSince || performance.now() } else goodSince = 0
    nextBtn.classList.toggle('pulse', !!goodSince && performance.now() - goodSince > 2000)
  }
  const stat = (k, v, kind) => h('div', { class: 'stat ' + kind }, h('span', { class: 'k' }, k), h('b', null, v))

  // ------------------------------------------------------------ gains
  async function ensureBackup() { if (backedUp) return; backedUp = true; try { const r = await api.post('/api/params/backup?label=tune-session'); toast('backed up first: ' + r.name, 'ok') } catch { /* offline */ } }
  async function setParam(name, v) {
    const m = META[name] || {}, lo = m.range ? +m.range[0] : -Infinity, hi = m.range ? +m.range[1] : Infinity
    v = +Math.min(hi, Math.max(lo, v)).toPrecision(5)
    if (!(store.snap && store.snap.connected)) return toast('connect the Pixhawk to change gains', 'warn')
    await ensureBackup()
    try { const r = await api.post('/api/params/set', { name, value: v, why: 'tune' }); P[name] = r.value; render() } catch (e) { toast(e.message, 'bad') }
  }
  const changed = n => orig[n] !== undefined && Math.abs(orig[n] - P[n]) > 1e-9
  const nChanged = () => Object.keys(orig).filter(changed).length
  async function undoAll() { for (const k of Object.keys(orig)) if (changed(k)) await setParam(k, orig[k]); toast('every gain is back to where this session started', 'ok') }
  async function loadParams() {
    try { const r = await api.get('/api/params'); for (const p of r.params) if (/^(ATC_|GCS_PID|PILOT_)/.test(p.name)) { P[p.name] = p.value; if (orig[p.name] === undefined) orig[p.name] = p.value; if (p.meta) META[p.name] = { range: p.meta.range, inc: p.meta.inc } } } catch { /* offline */ }
  }
  const knobRow = (A, key, focus) => {
    const name = PARAM[key](A); if (P[name] === undefined) return null
    return h('div', { class: 'knob' + (changed(name) ? ' chg' : '') + (focus ? ' focus' : '') },
      h('div', { class: 'kl' }, h('b', null, KNOB_LABEL[key].split(' · ')[0]), h('small', null, KNOB_LABEL[key].split(' · ')[1] || '')),
      h('button', { class: 'btn sm', onclick: () => setParam(name, P[name] * 0.9) }, '−10%'),
      h('input', { class: 'input', type: 'number', value: P[name], step: (META[name] && META[name].inc) || 'any', onchange: e => setParam(name, parseFloat(e.target.value)) }),
      h('button', { class: 'btn sm', onclick: () => setParam(name, P[name] * 1.1) }, '+10%'),
      h('button', { class: 'btn sm ghost-dark', title: `was ${orig[name]}`, disabled: !changed(name), onclick: () => setParam(name, orig[name]) }, icon('rotate')))
  }
  const act = {
    iEqualsP: async () => { const A = AXES.roll; await setParam(PARAM.I(A), P[PARAM.P(A)]); toast('I now equals P', 'ok') },
    copyRoll: async () => { for (const k of ['P', 'I', 'D', 'ANG', 'FLTT', 'FLTD']) { const n = PARAM[k](AXES.roll); if (P[n] !== undefined) await setParam(PARAM[k](AXES.pitch), P[n]) } toast('roll gains copied to pitch', 'ok') },
    save: async () => { const r = await api.post('/api/params/backup?label=tune-final'); toast('saved ' + r.name, 'ok') },
  }
  const ACT_LABEL = { iEqualsP: 'Set I = P', copyRoll: 'Copy roll gains to pitch', save: 'Save snapshot' }

  // ------------------------------------------------------------ guide card
  const guide = h('div', { class: 'guidecard' }), nextBtn = h('button', { class: 'btn primary', onclick: () => go(step + 1) }, 'Next', icon('arrow')), backBtn = h('button', { class: 'btn', onclick: () => go(step - 1) }, 'Back')
  const dots = h('div', { class: 'gdots' })
  function go(i) { step = Math.max(0, Math.min(STEPS.length - 1, i)); axisChip.textContent = axisOf().label; render() }
  function render() {
    const S = STEPS[step], A = AXES[S.axis]
    dots.replaceChildren(...STEPS.map((x, i) => h('button', { class: i === step ? 'on' : i < step ? 'done' : '', title: x.title, onclick: () => go(i) })))
    backBtn.disabled = step === 0; nextBtn.disabled = step === STEPS.length - 1
    const focusKey = S.knob
    guide.replaceChildren(...[
      h('div', { class: 'ghead' }, h('span', { class: 'tile' }, icon(S.icon)), h('div', null, h('h3', null, S.title), h('p', null, S.goal))),
      ['capture', 'roll-p', 'roll-d', 'roll-i', 'roll-a', 'pitch', 'yaw'].includes(S.id) ? h('div', null, thumbs, verdictLine, nums) : null,
      h('div', { class: 'do' }, S.todo.map((t, i) => h('div', null, h('span', null, i + 1), t))),
      S.id === 'ready' ? h('div', { class: 'row' }, h('span', { class: 'chip' }, 'Head tilt limit'), limitIn, h('button', { class: 'btn', onclick: applyLimit }, icon('shield'), 'Limit lean'), h('button', { class: 'btn', onclick: () => setParam('ATC_ANGLE_MAX', 30) }, 'Restore 30°')) : null,
      focusKey ? knobRow(A, focusKey, true) : null,
      S.action ? h('div', { class: 'actions' }, h('button', { class: 'btn', onclick: act[S.action] }, ACT_LABEL[S.action])) : null,
      S.id === 'capture' ? h('div', { class: 'actions' }, capBtn) : null,
      h('div', { class: 'row', style: { justifyContent: 'space-between', marginTop: '10px' } }, backBtn, nextBtn)].filter(Boolean))
    gainsBox.replaceChildren(...['P', 'I', 'D'].map(k => knobRow(A, k, k === S.knob)).filter(Boolean), h('details', { class: 'why' }, h('summary', null, 'More gains and filters'), ...['ANG', 'FF', 'FLTT', 'FLTD'].map(k => knobRow(A, k, k === S.knob)).filter(Boolean)),
      h('div', { class: 'actions' }, h('button', { class: 'btn', disabled: !nChanged(), onclick: undoAll }, icon('rotate'), `Undo all (${nChanged()})`), h('button', { class: 'btn', onclick: act.save }, 'Save snapshot')))
    gainsTitle.textContent = `${A.label} gains`
  }

  // ------------------------------------------------------------ live view
  const bars = {}
  const mpad = h('div', { class: 'mpad' }, [3, 1, 2, 4].map(n => {
    const fill = h('i'), val = h('b', null, '0'), cell = h('div', { class: 'mcell', 'data-n': n }, h('span', { class: 'mn' }, 'M' + n), h('div', { class: 'mbar' }, fill), val)
    bars[n] = { fill, val, cell }; return cell
  }))
  const say = h('div', { class: 'say' }, 'No link')
  const mrow = (label) => { const v = h('b', null, '–'); return { el: h('div', { class: 'lrow' }, h('span', null, label), v), set: (t, kind = '') => { if (v.textContent !== t) v.textContent = t; v.className = kind } } }
  const lrBal = mrow('Balance'), lrMode = mrow('Mode'), lrThr = mrow('Motor output'), lrBat = mrow('Battery'), lrVib = mrow('Vibration'), lrRc = mrow('Radio link')
  const stickBars = ['Roll', 'Pitch', 'Thr', 'Yaw'].map(n => { const i = h('i'); return { i, el: h('div', { class: 'sbar' }, h('span', null, n), h('div', { class: 'sb' }, i)) } })
  bl.append(h('div', { class: 'glass livepad' }, mpad, say))
  const feed = h('div', { class: 'feed' }), feedItems = []
  let lastMsgT = Date.now() / 1000, lastArmed = null, lastMode = null, tiltWarn = false, hotWarn = false
  const logEv = (text, kind = '') => { feedItems.unshift({ t: Date.now(), text, kind }); feedItems.length = Math.min(feedItems.length, 7); paintFeed() }
  const paintFeed = () => feed.replaceChildren(...(feedItems.length ? feedItems.map(f => h('div', { class: 'fi ' + f.kind }, h('time', null, new Date(f.t).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' })), h('span', null, f.text))) : [h('div', { class: 'muted' }, 'Changes show up here: arming, mode, warnings')]))
  paintFeed()
  const sentence = (up, armed, m, tilt, s) => {
    if (!up) return 'No link to the Pixhawk'
    if (!armed) return 'Disarmed, motors off. Arm with the CH5 switch when the rig is ready.'
    const mx = Math.max(...m)
    if (mx < 6) return 'Armed, motors idling. Raise the throttle slowly.'
    const fr = (m[0] + m[2]) / 2, re = (m[1] + m[3]) / 2, ri = (m[0] + m[3]) / 2, le = (m[1] + m[2]) / 2
    const dp = fr - re, dr = ri - le, parts = []
    if (Math.abs(dp) > 4) parts.push(dp > 0 ? 'pushing the nose up' : 'pushing the nose down')
    if (Math.abs(dr) > 4) parts.push(dr > 0 ? 'lifting the right side' : 'lifting the left side')
    const spread = mx - Math.min(...m)
    let t = `Motors at ${Math.round(m.reduce((a, b) => a + b, 0) / 4)} %, ` + (parts.length ? parts.join(' and ') + ' to level itself.' : 'thrust is even.')
    if (spread > 30) t += ' One motor is working much harder: check props and ESCs.'
    if (tilt > tiltMax * 0.85) t += ' Close to the lean limit.'
    return t
  }
  const balHint = h('div', { class: 'balhint' })
  let balF = 0, balR = 0
  const liveCard = h('div', { class: 'card livecard' }, lrMode.el, lrThr.el, lrBal.el, balHint, lrBat.el, lrVib.el, lrRc.el, h('div', { class: 'sticks' }, stickBars.map(b => b.el)))

  // ------------------------------------------------------------ auto-tune
  let autoStage = 'rp', autoSt = null, autoKey = '', autoLastAxis = null
  const AX = { roll: 'Roll', pitch: 'Pitch', yaw: 'Yaw' }
  const pretty = n => { const m = /^ATC_(RAT|ANG)_(RLL|PIT|YAW)_([PID])$/.exec(n || ''); if (!m) return n || ''; const ax = { RLL: 'Roll', PIT: 'Pitch', YAW: 'Yaw' }[m[2]]; return `${ax} ${m[1] === 'ANG' ? 'Angle P' : m[3]}` }
  const fv = v => (v === null || v === undefined ? '' : v < 0.1 ? Number(v).toFixed(4) : Number(v).toFixed(3))
  const stageSeg = h('div', { class: 'seg' })
  const paintStage = () => stageSeg.replaceChildren(...[['rp', 'Roll + Pitch'], ['yaw', 'Yaw']].map(([k, t]) => h('button', { class: k === autoStage ? 'on' : '', disabled: !!(autoSt && autoSt.running), onclick: () => { autoStage = k; paintStage(); paintAuto() } }, t)))
  const swing = h('div', { class: 'swing' }, h('i'))
  const aMsg = h('div', { class: 'amsg' }, 'Ready'), aSub = h('div', { class: 'asub muted' })
  const pips = h('div', { class: 'pips' }, [0, 1, 2].map(() => h('i')))
  const rounds = h('div', { class: 'rounds' })
  const aMetrics = h('div', { class: 'ametrics' })
  const aChanges = h('div', { class: 'achanges' })
  const aResult = h('div', { class: 'aresult' })
  const aStart = h('button', { class: 'btn primary big', onclick: startAuto }, icon('play'), 'Start auto-tune')
  const aStop = h('button', { class: 'btn big', onclick: async () => { try { autoSt = await api.post('/api/autotune/stop'); paintAuto() } catch (e) { toast(e.message, 'bad') } } }, icon('pause'), 'Stop')
  const aUndo = h('button', { class: 'btn', onclick: async () => { try { autoSt = await api.post('/api/autotune/revert'); await loadParams(); render(); paintAuto(); toast('gains are back to where you started', 'ok') } catch (e) { toast(e.message, 'bad') } } }, icon('rotate'), 'Undo all')
  async function startAuto() {
    if (!(store.snap && store.snap.connected)) return toast('connect the Pixhawk first', 'warn')
    const axes = autoStage === 'yaw' ? ['yaw'] : ['roll', 'pitch']
    const ok = await confirmBox({
      title: `Auto-tune ${axes.map(a => AX[a].toLowerCase()).join(' and ')}?`, confirm: 'Start',
      body: `It will change the ${axes.map(a => AX[a].toLowerCase()).join(' and ')} gains in small steps while you tilt the drone by hand. Your settings are backed up first, and Undo all puts everything back. It never arms and never touches the throttle: you do that with the radio.`,
      checks: ['The props are on and the drone is on the rig', 'The battery is charged (above 22 V) and the rig is clamped', 'I know where EMERGENCY STOP is'] })
    if (!ok) return
    try { autoSt = await api.post('/api/autotune/start', { axes, tilt_max: tiltMax }); await loadParams(); paintAuto(); toast('auto-tune started: arm, then tilt and let go', 'ok') } catch (e) { toast(e.message, 'bad') }
  }
  function paintAuto() {
    const st = autoSt || { running: false, state: 'idle', message: 'Ready', changes: [], metrics: {}, events: 0, events_needed: 3, round: 0, max_rounds: 10, result: {} }
    paintStage()
    const run = !!st.running
    if (run && mode !== 'angle') { mode = 'angle'; paintSeg() }          // the tuner streams angles, not PID_TUNING
    aStart.hidden = run; aStop.hidden = !run
    aUndo.hidden = !(st.changes && st.changes.some(c => c.kind === 'change')) || run
    swing.className = 'swing' + (run && st.state !== 'done' ? ' on ' + (st.axis || '') : '')
    const msgs = { idle: autoStage === 'yaw' ? 'Yaw: mount the rig so the drone can turn, then start' : 'Tunes roll, then pitch. Press Start, then arm with the radio.', done: 'Done. The best gains are kept.', stopped: st.message, aborted: st.message }
    const msg = run ? st.message : (msgs[st.state] || st.message)
    if (aMsg.textContent !== msg) aMsg.textContent = msg
    aMsg.className = 'amsg ' + (st.state === 'aborted' ? 'bad' : st.state === 'done' ? 'ok' : '')
    const sub = run ? `${AX[st.axis] || ''} · round ${Math.min(st.round + 1, st.max_rounds)} of ${st.max_rounds}` : ''
    if (aSub.textContent !== sub) aSub.textContent = sub
    pips.querySelectorAll('i').forEach((el, i) => { el.classList.toggle('on', run && i < st.events); el.hidden = i >= (st.events_needed || 3) })
    rounds.replaceChildren(...[...Array(st.max_rounds)].map((_, i) => h('i', { class: run ? (i < st.round ? 'done' : i === st.round ? 'cur' : '') : (st.state === 'done' ? 'done' : '') })))
    const m = st.metrics || {}
    const has = m.overshoot !== undefined
    aMetrics.replaceChildren(...(has ? [
      stat('Overshoot', `${Math.round(m.overshoot * 100)} %`, m.overshoot < 0.2 ? 'ok' : m.overshoot < 0.4 ? 'warn' : 'bad'),
      stat('Swings', `${Math.round(m.crossings)}`, m.crossings < 2 ? 'ok' : m.crossings < 3 ? 'warn' : 'bad'),
      stat('Settles in', `${num(m.settle, 1)} s`, m.settle < 1.3 ? 'ok' : 'warn'),
      stat('Rests', `${num(m.offset, 1)}° off level`, m.offset <= 1.2 ? 'ok' : 'warn'),
      stat('Shaking', m.shake > 10 ? `${num(m.shake, 0)} °/s` : 'none', m.shake > 10 ? 'bad' : 'ok')] : []))
    const key = JSON.stringify([st.changes, st.state, st.result])
    if (key !== autoKey) {
      autoKey = key
      aChanges.replaceChildren(...(st.changes || []).slice().reverse().slice(0, 6).map(c => h('div', { class: 'ach ' + c.kind },
        c.kind === 'change' ? [h('b', null, pretty(c.name)), h('span', { class: 'num' }, `${fv(c.old)} → ${fv(c.new)}`), h('small', null, c.why)]
          : c.kind === 'undo' ? [h('b', null, pretty(c.name)), h('span', { class: 'num' }, `back to ${fv(c.new)}`), h('small', null, c.why)]
            : [h('b', null, 'Clean'), h('span', null), h('small', null, c.why)])))
      const res = Object.entries(st.result || {})
      aResult.replaceChildren(...(res.length ? [h('h4', { class: 'muted' }, 'Before and after'), ...res.map(([ax, r]) => h('div', { class: 'rrow' }, h('b', null, AX[ax]),
        ...['P', 'D', 'ANG'].filter(k => r.start[k] !== undefined && r.final[k] !== undefined).map(k => h('span', { class: 'rk' }, h('small', null, k === 'ANG' ? 'Angle P' : k), h('span', { class: 'num' }, `${fv(r.start[k])} → ${fv(r.final[k])}`)))))] : []))
    }
    if (st.axis && st.axis !== autoLastAxis) { autoLastAxis = st.axis; if (run) { autoAxis = st.axis; axisChip.textContent = AX[st.axis]; loadParams().then(render) } }
    if (!run) autoAxis = null
  }
  const pollAuto = async () => { try { const s = await api.get('/api/autotune/status'); const was = autoSt && autoSt.running; autoSt = s; if (was && !s.running) loadParams().then(render); paintAuto() } catch { /* offline */ } }
  const autoTimer = setInterval(pollAuto, 600)
  const autoCard = h('div', { class: 'card autocard' },
    stageSeg,
    h('div', { class: 'ahead' }, swing, h('div', { class: 'agrow' }, aMsg, aSub)),
    h('div', { class: 'row', style: { justifyContent: 'space-between' } }, h('div', { class: 'row', style: { gap: '8px' } }, h('small', { class: 'muted' }, 'tilts caught'), pips), rounds),
    aMetrics, h('div', { class: 'actions' }, aStart, aStop, aUndo), aChanges, aResult)
  paintAuto()

  // ------------------------------------------------------------ rig bay
  const limitIn = h('input', { class: 'input', type: 'number', min: 10, max: 45, value: tiltMax, style: { width: '76px' }, onchange: e => { tiltMax = Math.max(10, Math.min(45, +e.target.value || 15)); viewer && viewer.setRig(true, { tiltMax }) } })
  const armedChip = h('span', { class: 'chip' }, '–')
  const stopBtn = h('button', { class: 'btn danger big stopbtn', onclick: async () => { try { await api.post('/api/cmd/kill'); toast('motors stopped', 'ok') } catch (e) { toast(e.message, 'bad') } } }, icon('x'), 'EMERGENCY STOP')
  async function applyLimit() {
    if (!(await confirmBox({ title: `Limit lean to ${tiltMax}°?`, confirm: 'Apply', body: `ATC_ANGLE_MAX becomes ${tiltMax}° (now ${P.ATC_ANGLE_MAX}°), so the drone is never asked to lean further than your head allows. ArduPilot's minimum is 10°.` }))) return
    await setParam('ATC_ANGLE_MAX', tiltMax)
  }
  const gainsBox = h('div', { class: 'knobs' }), gainsTitle = h('span')
  const bay = (title, ic, aside, ...kids) => h('section', { class: 'bay' }, h('h3', null, icon(ic), title, aside ? h('span', { class: 'aside' }, aside) : null), ...kids)
  const side = h('div', { class: 'side' },
    bay('Rig', 'rig', null, h('div', { class: 'card' }, h('div', { class: 'row', style: { justifyContent: 'space-between' } }, h('span', null, 'Vehicle'), armedChip), stopBtn)),
    bay('Auto-tune', 'sliders', 'beta', autoCard),
    bay('Live', 'activity', null, liveCard, h('div', { class: 'card' }, feed)),
    bay('Coach', 'steps', null, h('div', { class: 'card' }, dots, guide)),
    bay('Gains', 'sliders', null, h('div', { class: 'card' }, h('div', { class: 'row', style: { marginBottom: '6px' } }, axisChip, gainsTitle), gainsBox)))
  const scopeCard = h('div', { class: 'card scopecard' }, h('div', { class: 'row', style: { marginBottom: '6px' } }, legend, h('div', { class: 'grow' }), segMode, capBtn, frzBtn), canvas)
  root.append(h('div', { class: 'rigwrap' }, h('div', { class: 'col', style: { minHeight: 0 } }, stage, scopeCard), side))
  paintSeg(); paintBtns(); await loadParams(); go(0)
  const t = setInterval(analyse, 400)

  const unsub = subscribe(s => {
    if (!s) return
    const up = !!s.connected, v = s.vehicle
    if (viewer && up && s.att) viewer.setAttitude(s.att.roll, s.att.pitch, s.att.yaw)
    armedChip.className = 'chip ' + (!up ? '' : v && v.armed ? 'bad' : 'ok'); armedChip.textContent = !up ? 'no link' : v && v.armed ? 'ARMED' : 'disarmed'
    stopBtn.disabled = !up
    const sv = s.servo || [], out = [0, 1, 2, 3].map(i => (up && sv[i] > 1040 ? Math.min(100, (sv[i] - 1000) / 10) : 0))
    if (viewer) viewer.setMotors(out.map(x => x / 40 > 1 ? 1 : x / 40))
    mhist.push({ t: Date.now() / 1000, m: out }); while (mhist.length && mhist[0].t < Date.now() / 1000 - WINDOW - 1) mhist.shift()
    for (const n of [1, 2, 3, 4]) { const o = out[n - 1], b = bars[n]; b.fill.style.transform = `scaleX(${Math.min(1, o / 60)})`; const t = Math.round(o) + ' %'; if (b.val.textContent !== t) b.val.textContent = t; b.cell.classList.toggle('on', o > 5); b.cell.classList.toggle('hot', false) }
    const armed = !!(v && v.armed), tiltNow = up && s.att ? Math.hypot(s.att.roll, s.att.pitch) : 0
    const sayT = sentence(up, armed, out, tiltNow, s); if (say.textContent !== sayT) say.textContent = sayT
    // balance: while it sits near level, an even drone needs equal motors. A big difference means the weight is not over the ball.
    const lvl = up && s.att && Math.hypot(s.att.roll, s.att.pitch) < 8, big = Math.max(...out) > 15
    if (armed && lvl && big) {
      balF += ((out[0] + out[2]) / 2 - (out[1] + out[3]) / 2 - balF) * 0.15; balR += ((out[0] + out[3]) / 2 - (out[1] + out[2]) / 2 - balR) * 0.15
      const worst = Math.max(Math.abs(balF), Math.abs(balR)), kind = worst < 5 ? 'ok' : worst < 12 ? 'warn' : 'bad'
      lrBal.set(`front ${balF >= 0 ? '+' : ''}${num(balF, 0)} · right ${balR >= 0 ? '+' : ''}${num(balR, 0)}`, kind)
      const hint = worst < 5 ? 'Balanced: the weight sits over the ball.'
        : [Math.abs(balF) >= 5 ? (balF > 0 ? 'Front-heavy: the front motors work harder. Move the battery back.' : 'Rear-heavy: the rear motors work harder. Move the battery forward.') : '',
          Math.abs(balR) >= 5 ? (balR > 0 ? 'Right-heavy: the right motors work harder to hold it up. Move weight to the left.' : 'Left-heavy: the left motors work harder to hold it up. Move weight to the right.') : ''].filter(Boolean).join(' ')
      if (balHint.textContent !== hint) balHint.textContent = hint
      balHint.className = 'balhint ' + kind
    } else if (!armed) { lrBal.set('arm and hold level'); balHint.textContent = ''; balF = balR = 0 }
    lrMode.set(up && v ? v.mode : '–', up && v && v.mode !== 'STABILIZE' ? 'warn' : '')
    lrThr.set(up ? `${Math.round(Math.max(...out))} %${armed ? '' : ' (disarmed)'}` : '–')
    lrBat.set(up && s.batt ? `${num(s.batt.voltage, 1)} V · ${num(Math.max(0, s.batt.current), 1)} A` : '–', up && s.batt && s.batt.voltage < 21.6 ? 'bad' : '')
    lrVib.set(up && s.vib ? `${num(Math.max(s.vib.x, s.vib.y, s.vib.z), 0)} m/s²` : '–', up && s.vib && Math.max(s.vib.x, s.vib.y, s.vib.z) > 30 ? 'bad' : '')
    const rc = s.rc && s.rc.chan, rcLive = !!(rc && rc[2] > 0)
    lrRc.set(!up ? '–' : rcLive ? `linked${s.rc.rssi ? ' · ' + Math.round(s.rc.rssi / 2.55) + ' %' : ''}` : 'no radio', up && !rcLive ? 'warn' : '')
    stickBars.forEach((b, i) => { const x = rc && rc[i] > 0 ? Math.max(0, Math.min(1, (rc[i] - 1000) / 1000)) : 0.5; b.i.style.transform = `scaleX(${x})`; b.el.classList.toggle('thr', i === 2) })
    if (up) {
      if (lastArmed !== null && armed !== lastArmed) logEv(armed ? 'ARMED' : 'Disarmed', armed ? 'bad' : 'ok')
      if (lastMode && v && v.mode !== lastMode) logEv('Mode: ' + v.mode)
      lastArmed = armed; lastMode = v && v.mode
      const warn = tiltNow > tiltMax; if (warn && !tiltWarn) logEv(`Lean ${num(tiltNow, 0)}° is past your ${tiltMax}° limit`, 'bad'); tiltWarn = warn
      for (const m of store.messages) if (m.t > lastMsgT) { lastMsgT = m.t; logEv(m.text, m.sev <= 3 ? 'bad' : m.sev === 4 ? 'warn' : '') }
    }
    if (up && s.att) { const tilt = Math.hypot(s.att.roll, s.att.pitch); readout.replaceChildren(h('div', { class: 'tilt ' + (tilt > tiltMax * 0.85 ? 'warn' : '') }, h('b', null, `${num(tilt, 1)}°`), h('small', null, `of ${tiltMax}° allowed`)), h('div', { class: 'muted' }, `roll ${num(s.att.roll, 1)}° · pitch ${num(s.att.pitch, 1)}° · yaw ${num((s.att.yaw + 360) % 360, 0)}°`)) } else readout.replaceChildren(h('div', { class: 'muted' }, 'no link'))
  })
  return () => { clearInterval(autoTimer); unsub(); offS(); cancelAnimationFrame(raf); clearInterval(t); if (capturing) api.post('/api/tune/stop').catch(() => {}); viewer && viewer.dispose() }
}
