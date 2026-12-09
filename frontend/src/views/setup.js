// Guided setup: short, visual, animated. Every step drives the 3D model, uses live telemetry and refuses unsafe actions.
import { h, toast, confirmBox, bar } from '../ui.js'
import { icon } from '../icons.js'
import { store, subscribe, onEvent, fix, num } from '../store.js'
import { api } from '../api.js'
import { createViewer, MOTORS } from '../viewer3d.js'

const POS = {
  level: ['Level', 'Flat, props up'], left: ['Left side', 'Left side down'], right: ['Right side', 'Right side down'],
  nosedown: ['Nose down', 'Nose at the floor'], noseup: ['Nose up', 'Tail at the floor'], back: ['Upside down', 'Props at the floor'],
}
const ACCEL_ORDER = ['level', 'left', 'right', 'nosedown', 'noseup', 'back']
const MAG_STATUS = { 0: 'not started', 1: 'waiting', 2: 'collecting', 3: 'collecting', 4: 'success', 5: 'failed', 6: 'bad orientation', 7: 'bad radius' }
const FACE = { level: 'props up', back: 'props down', left: 'left side down', right: 'right side down', nosedown: 'nose down', noseup: 'tail down' }
const COMPASS_ORDER = ['level', 'back', 'left', 'right', 'nosedown', 'noseup']
const COMPASS_STEPS = COMPASS_ORDER.map(p => ({ pose: p, spin: true, loop: true, secs: 14, title: `Hold ${FACE[p]}`, how: 'Turn slowly, one full circle. Press Next when ready.' }))
const D2R = Math.PI / 180
const ACCEL_STEPS = ACCEL_ORDER.map(p => ({ pose: p, secs: 1.2, hold: 2.2, title: POS[p][0], how: POS[p][1] }))
const put = (el, ...kids) => el.append(...kids.flat(Infinity).filter(k => k !== null && k !== undefined && k !== false))
const lsGet = k => { try { return localStorage.getItem('gcs.' + k) } catch { return null } }
const lsSet = (k, v) => { try { localStorage.setItem('gcs.' + k, v) } catch { /* private mode */ } }

// ---- small building blocks
const hero = (ic, title, sub, state) => h('div', { class: 'hero' }, h('span', { class: 'tile' }, icon(ic)), h('div', null, h('h2', null, title), sub ? h('p', { class: 'sub' }, sub) : null), state ? h('div', { class: 'state' }, state) : null)
const why = (summary, ...kids) => h('details', { class: 'why' }, h('summary', null, summary), ...kids)
const stat = (k, v, kind = '', meter = null) => { const el = h('div', { class: 'stat ' + kind }, h('span', { class: 'k' }, k), h('b', null, v)); if (meter !== null) el.append(h('div', { class: 'meter' }, h('i', { style: { transform: `scaleX(${Math.max(0, Math.min(1, meter))})` } }))); return el }
function ring(label, small = false) {
  const C = 289, base = 'ring' + (small ? ' sm' : ''), el = h('div', { class: base }), txt = h('div', null, h('b', null, '–'), h('small', null, label))
  el.innerHTML = '<svg viewBox="0 0 100 100" aria-hidden="true"><circle class="bg" cx="50" cy="50" r="46"/><circle class="fg" cx="50" cy="50" r="46"/></svg>'
  el.append(txt)
  const fg = el.querySelector('.fg'), b = txt.querySelector('b')
  return { el, set(pct, text, kind = '') { fg.style.strokeDashoffset = C * (1 - Math.max(0, Math.min(100, pct)) / 100); b.textContent = text ?? Math.round(pct) + '%'; el.className = base + ' ' + kind } }
}
const chk = (text, ok) => h('div', { class: 'chk' + (ok ? ' ok' : '') }, icon(ok ? 'check' : 'alert'), text)

// Loops a 3D demonstration of a physical procedure; the instruction lives in the caption on the 3D view.
function motionPlayer(viewer, steps, caption, { gravity = false } = {}) {
  const dots = h('div', { class: 'dots' }, steps.map((_, i) => h('i', { onclick: () => viewer.gotoStep(i), style: { cursor: 'pointer' } })))
  let paused = false, idx = 0
  const pbtn = h('button', { class: 'btn sm', onclick: () => { paused = !paused; viewer.pauseScript(paused); drawBtn() } })
  const drawBtn = () => pbtn.replaceChildren(icon(paused ? 'play' : 'pause'), paused ? 'Play' : 'Pause')
  drawBtn()
  const capInstr = h('div', { class: 'instr' }), capHow = h('div', { class: 'muted' })
  caption.replaceChildren(capInstr, capHow); caption.hidden = false
  const onStep = (i, st) => { idx = i; capInstr.textContent = st.title; capHow.textContent = st.how; dots.querySelectorAll('i').forEach((d, k) => { d.className = k === i ? 'on' : k < i ? 'done' : '' }) }
  viewer.playScript(steps, onStep); viewer.showGravity(gravity)
  const el = h('div', null, dots, h('div', { class: 'row', style: { justifyContent: 'center', marginTop: '6px' } }, pbtn, h('button', { class: 'btn sm', onclick: () => viewer.gotoStep(idx - 1) }, 'Back'), h('button', { class: 'btn sm', onclick: () => viewer.gotoStep(idx + 1) }, 'Next')))
  return { el, stop() { viewer.stopScript(); viewer.showGravity(false); caption.hidden = true } }
}

export async function mount(root) {
  let P = {}
  async function loadParams(force) {
    let r = await api.get('/api/params')
    if ((force || !r.count) && store.snap && store.snap.connected) { await api.post('/api/params/fetch'); r = await api.get('/api/params') }
    P = Object.fromEntries(r.params.map(p => [p.name, p.value]))
  }
  await loadParams(false).catch(() => {})
  const snap = () => store.snap || {}
  const connected = () => !!snap().connected
  const linkChip = () => h('span', { class: 'chip ' + (connected() ? 'ok' : 'bad') }, connected() ? 'linked' : 'no link')

  const done = {
    overview: () => true,
    motors: () => lsGet('motors') === '1',
    accel: () => P.INS_ACCSCAL_X !== undefined && (Math.abs(P.INS_ACCSCAL_X - 1) > 1e-4 || Math.abs(P.INS_ACCOFFS_X || 0) > 1e-4),
    compass: () => !!(P.COMPASS_OFS_X || P.COMPASS_OFS_Y || P.COMPASS_OFS_Z) && !(snap().prearm || []).some(t => /compass/i.test(t)),
    level: () => Math.abs(P.AHRS_TRIM_X || 0) > 1e-5 || Math.abs(P.AHRS_TRIM_Y || 0) > 1e-5,
    battery: () => Math.abs((P.MOT_BAT_VOLT_MAX || 0) - 25.2) < 0.01 && P.BATT_CRT_VOLT > 0,
    sensors: () => snap().gps && snap().gps.fix >= 3 && !!snap().range && !!snap().flow,
    radio: () => !!snap().rc && snap().rc.chan[0] > 800 && !(snap().prearm || []).some(t => /RC/.test(t)),
    esc: () => lsGet('esc') === '1',
    ready: () => connected() && !(snap().prearm || []).length,
  }
  const STEPS = [['overview', 'Your drone'], ['motors', 'Motors'], ['accel', 'Accelerometer'], ['compass', 'Compass'], ['level', 'Level'], ['battery', 'Battery'], ['sensors', 'GPS · flow'], ['radio', 'Radio'], ['esc', 'ESC'], ['ready', 'Pre-flight']]
  let cur = (location.hash.split('/')[1]) || lsGet('wiz.step') || 'overview'
  if (!STEPS.some(s => s[0] === cur)) cur = 'overview'

  // ------------------------------------------------------------------ layout
  const stepsEl = h('div', { class: 'card steps scroll' })
  const host = h('div', { class: 'viewer-host' })
  const caption = h('div', { class: 'caption glass motion', style: { padding: '10px 16px' } }); caption.hidden = true
  const viewerBox = h('div', { class: 'stage' }, host, h('div', { class: 'tl' }, ...[['iso', 'Iso'], ['top', 'Top'], ['front', 'Front'], ['side', 'Side']].map(([v, t]) => h('button', { class: 'tool', onclick: () => viewer && viewer.view(v) }, t))), caption)
  const guideEl = h('div', { class: 'card guide scroll' })
  root.append(h('div', { class: 'wiz' }, stepsEl, viewerBox, guideEl)); root.style.padding = '4px 18px 18px 6px'
  let viewer = null
  const live = []
  let cleanupStep = null
  createViewer(host).then(v => { viewer = v; go(cur) })

  let stepSig = ''
  function drawSteps() {
    const sig = cur + STEPS.map(([id]) => { try { return done[id]() ? 1 : 0 } catch { return 0 } }).join('')
    if (sig === stepSig) return
    stepSig = sig
    stepsEl.replaceChildren(h('h3', null, 'Setup'), ...STEPS.map(([id, title], i) => {
      let ok = false; try { ok = !!done[id]() } catch { /* params not ready */ }
      return h('div', { class: 'step' + (id === cur ? ' on' : '') + (ok ? ' done' : ''), onclick: () => go(id) }, h('span', { class: 'n' }, ok ? icon('check') : i + 1), title)
    }), h('div', { class: 'lockinfo' }, icon('lock'), 'Motor steps stay locked until you confirm props are off.'))
  }

  async function go(id) {
    cur = id; lsSet('wiz.step', id); history.replaceState(null, '', '#setup/' + id)
    if (cleanupStep) { cleanupStep(); cleanupStep = null }
    live.length = 0
    if (viewer) { viewer.stopScript(); viewer.showGravity(false); viewer.setPose(null); viewer.highlight([]); viewer.showLabels(false); viewer.showDirections(false); viewer.setMotors([0, 0, 0, 0]); viewer.view('iso') }
    guideEl.replaceChildren(); caption.hidden = true
    const ctx = { guide: guideEl, caption, viewer, live, set: async (name, value) => { await api.post('/api/params/set', { name, value }); P[name] = value } }
    cleanupStep = (await RENDER[id](ctx)) || null
    ;[...guideEl.children].forEach((c, i) => c.style.setProperty('--i', i))
    drawSteps()
  }
  const nextBtn = id => { const i = STEPS.findIndex(s => s[0] === id); return i < STEPS.length - 1 ? h('div', { class: 'next' }, h('button', { class: 'btn primary', onclick: () => go(STEPS[i + 1][0]) }, STEPS[i + 1][1], icon('arrow'))) : null }
  const rebootBtn = () => h('button', { class: 'btn', onclick: () => api.post('/api/cmd/reboot').then(() => toast('rebooting…')) }, icon('rotate'), 'Reboot FC')

  const RENDER = {}

  // ---- overview ------------------------------------------------------------------------------------------
  RENDER.overview = async ({ guide, viewer }) => {
    viewer.showLabels(true); viewer.showDirections(true)
    const HW = [['Pixhawk 6C', 'chip', ['fc'], 'flight controller'], ['M9N GPS', 'gps', ['gps'], 'GPS1'], ['MTF-01P', 'eye', ['flow'], 'flow + range'], ['6S battery', 'battery', ['battery'], '6200 mAh'], ['AT75A ×4', 'bolt', ['esc1', 'esc2', 'esc3', 'esc4'], 'ESCs'], ['V3115 ×4', 'motor', ['motor1', 'motor2', 'motor3', 'motor4'], 'KV400'], ['SiK 433', 'signal', ['telem'], 'telemetry']]
    put(guide, hero('cube', 'Your X500', 'Tap a part to find it in 3D'),
      h('div', { class: 'hw' }, HW.map(([n, ic, hl, sub]) => h('button', { onclick: () => viewer.highlight(hl) }, icon(ic), h('b', null, n), h('small', null, sub)))),
      h('div', { class: 'tl-steps' }, ...['Motors and props', 'Sensors: accel, compass, level', 'Battery, radio, ESC', 'Pre-flight check'].map(t => h('div', null, t))),
      nextBtn('overview'))
  }

  // ---- motors --------------------------------------------------------------------------------------------
  RENDER.motors = async ({ guide, viewer, live }) => {
    viewer.showDirections(true); viewer.view('top')
    let unlocked = false, throttle = 10
    const SEC = 3, results = JSON.parse(lsGet('motor.results') || '{}')
    const tiles = {}
    const order = [3, 1, 2, 4]                                   // layout as seen from above, front at the top
    const pad = h('div', { class: 'pad' }, order.map(n => {
      const m = MOTORS.find(x => x.n === n)
      const el = h('button', { class: 'mt ' + m.dir.toLowerCase(), disabled: true, onclick: () => test(m) },
        h('span', { class: 'dir', title: m.dir }, icon('rotate')), h('span', { class: 'num' }, n), h('span', { class: 'pos' }, `${m.pos} · ${m.dir}`), h('span', { class: 'res' }))
      tiles[n] = el; return el
    }))
    const lock = h('div', { class: 'lockrow' })
    const th = h('b', null, throttle + '%'), slide = h('input', { type: 'range', min: 5, max: 20, value: throttle, oninput: e => { throttle = +e.target.value; th.textContent = throttle + '%' } })
    const pwm = h('div', { class: 'row' })
    let gateKey = ''
    function paint(force) {
      const batt = snap().batt ? snap().batt.voltage : 0, up = connected()
      const key = `${unlocked}|${batt > 6}|${up}`; if (!force && key === gateKey) return; gateKey = key
      lock.className = 'lockrow' + (unlocked ? ' ok' : '')
      lock.replaceChildren(...[icon('lock'), unlocked ? 'Unlocked' : 'Locked: props must be off',
        batt < 6 ? h('span', { class: 'chip warn' }, 'no battery') : null,
        unlocked ? h('button', { class: 'btn sm', onclick: () => { unlocked = false; paint(true) } }, 'Lock') : h('button', { class: 'btn danger sm', onclick: enable }, 'Unlock')].filter(Boolean))
      Object.values(tiles).forEach(t => { t.disabled = !unlocked || !up || batt < 6 })
    }
    async function enable() {
      const ok = await confirmBox({ title: 'Unlock motor tests', danger: true, typed: 'NO PROPS', confirm: 'Unlock', body: 'Motors spin when the battery is in. Remove all four propellers first.', checks: ['All four propellers are removed', 'The drone is held down and clear of wires'] })
      if (ok) { unlocked = true; paint(true) }
    }
    function mark() {
      for (const m of MOTORS) {
        const t = tiles[m.n], r = results[m.n], res = t.querySelector('.res'); t.classList.remove('ok', 'bad')
        if (!r) { res.replaceChildren(); continue }
        const posOk = r.got === r.want, dirOk = r.dir === r.wantDir
        t.classList.add(posOk && dirOk ? 'ok' : 'bad')
        res.replaceChildren(icon(posOk && dirOk ? 'check' : 'alert'), posOk && dirOk ? 'correct' : !posOk ? `was ${r.got}: move signal wire` : 'swap 2 motor wires')
      }
      lsSet('motors', MOTORS.every(m => results[m.n] && results[m.n].got === results[m.n].want && results[m.n].dir === results[m.n].wantDir) ? '1' : '0'); drawSteps()
    }
    async function test(m) {
      const t = tiles[m.n]
      try {
        viewer.highlight(['motor' + m.n]); t.classList.add('run'); t.style.setProperty('--dur', SEC + 's'); t.append(h('span', { class: 'bar-run' }, h('i')))
        const r = await api.post('/api/cmd/motor_test', { output: m.n, throttle_pct: throttle, seconds: SEC, props_off: true })
        if (r.result !== 0) toast(`Motor ${m.n} refused (${r.result}). Safety switch?`, 'warn')
        else { await new Promise(res => setTimeout(res, SEC * 1000 + 200)); t.classList.remove('run'); t.querySelector('.bar-run')?.remove(); await ask(m) }
      } catch (e) { toast(e.message, 'bad') } finally { t.classList.remove('run'); t.querySelector('.bar-run')?.remove(); viewer.highlight([]) }
    }
    async function ask(m) {
      await new Promise(res => {
        const mini = pick => h('div', { class: 'pad', style: { margin: '10px 0' } }, order.map(n => { const c = MOTORS.find(x => x.n === n); return h('button', { class: 'mt ' + c.dir.toLowerCase(), onclick: () => pick(c) }, h('span', { class: 'num' }, n), h('span', { class: 'pos' }, c.pos)) }))
        const box = h('div', { class: 'modal' }), back = h('div', { class: 'modal-back' }, box)
        const finish = () => { back.remove(); res() }
        const askDir = got => box.replaceChildren(h('h3', null, 'Which way did it turn?'), h('div', { class: 'actions' },
          h('button', { class: 'btn big', onclick: () => save(got, 'CW') }, icon('rotate'), 'Clockwise'), h('button', { class: 'btn big', onclick: () => save(got, 'CCW') }, h('span', { style: { display: 'inline-flex', transform: 'scaleX(-1)' } }, icon('rotate')), 'Counter-clockwise')))
        const save = (got, dir) => { results[m.n] = { got: got.pos, want: m.pos, dir, wantDir: m.dir }; lsSet('motor.results', JSON.stringify(results)); mark(); finish() }
        box.replaceChildren(h('h3', null, `Motor ${m.n} ran. Which one turned?`), mini(askDir), h('div', { class: 'row end' }, h('button', { class: 'btn', onclick: finish }, 'Nothing moved')))
        document.body.append(back)
      })
    }
    put(guide, hero('motor', 'Motors', 'Right output, right direction', linkChip()), lock,
      h('div', { class: 'slider' }, icon('bolt'), slide, th), pad,
      h('div', { class: 'actions' }, h('button', { class: 'btn danger', onclick: () => api.post('/api/cmd/motor_stop') }, 'Stop all'), h('button', { class: 'btn sm', onclick: () => { for (const k in results) delete results[k]; lsSet('motor.results', '{}'); mark() } }, 'Clear results')), pwm,
      why('Details', h('p', null, 'Motors 1+2 spin counter-clockwise, 3+4 clockwise (ring arrows in 3D). Tap a motor, watch which one turns and which way. 10 % is about 1100 µs, the lowest the ESCs start reliably. Refit props only after all four are correct.')),
      nextBtn('motors'))
    paint(true); mark()
    live.push(s => {
      if (s.servo) pwm.replaceChildren(...s.servo.slice(0, 4).map((p, i) => h('span', { class: 'chip ' + (p > 1040 ? 'ok' : '') }, `OUT${i + 1} ${Math.round(p)} µs`)))
      if (viewer && s.servo) viewer.setMotors(s.servo.slice(0, 4).map(p => (p > 1040 ? Math.min(1, (p - 1000) / 300) : 0)))
      paint()
    })
  }

  // ---- accelerometer -------------------------------------------------------------------------------------
  RENDER.accel = async ({ guide, viewer, caption }) => {
    viewer.view('iso')
    let player = null, waiting = null, step = -1
    const strip = h('div', { class: 'pose-strip' }, ACCEL_ORDER.map((p, i) => h('div', { class: 'pose' }, h('b', null, i + 1), POS[p][0])))
    const drawStrip = () => [...strip.children].forEach((el, i) => { el.className = 'pose' + (ACCEL_ORDER[i] === waiting ? ' on' : i < step ? ' done' : '') })
    const demoBox = h('div'), state = h('div', { class: 'chip info' }, 'ready')
    const demo = () => { if (player) player.stop(); player = motionPlayer(viewer, ACCEL_STEPS, caption, { gravity: true }); demoBox.replaceChildren(player.el) }
    const start = h('button', { class: 'btn primary big', onclick: async () => { if (player) { player.stop(); player = null; demoBox.replaceChildren() } step = 0; await api.post('/api/cmd/calibrate', { what: 'accel' }).catch(e => toast(e.message, 'bad')); state.textContent = 'started'; drawStrip() } }, icon('play'), 'Start')
    const placed = h('button', { class: 'btn ok big', disabled: true, onclick: async () => { placed.disabled = true; await api.post('/api/cmd/calibrate', { what: 'accel_confirm', position: waiting }).catch(e => toast(e.message, 'bad')) } }, icon('check'), 'It is still: continue')
    const off = onEvent(ev => {
      if (ev.kind !== 'cal' || ev.what !== 'accel') return
      if (ev.state === 'need') {
        waiting = ev.position; step = ACCEL_ORDER.indexOf(waiting); viewer.stopScript(); viewer.setPose(waiting); viewer.showGravity(true)
        caption.hidden = false; caption.replaceChildren(h('div', { class: 'instr' }, POS[waiting][0]), h('div', { class: 'muted' }, POS[waiting][1] + ', then hold still'))
        state.className = 'chip warn'; state.textContent = `position ${step + 1} of 6`; placed.disabled = false; drawStrip()
      }
      if (ev.state === 'success') { step = 6; waiting = null; viewer.setPose('level'); viewer.showGravity(false); caption.hidden = true; state.className = 'chip ok'; state.textContent = 'success: reboot'; placed.disabled = true; drawStrip(); loadParams(true).then(drawSteps) }
      if (ev.state === 'failed') { step = -1; waiting = null; viewer.showGravity(false); caption.hidden = true; state.className = 'chip bad'; state.textContent = 'failed: retry'; placed.disabled = true; drawStrip() }
    })
    put(guide, hero('rotate', 'Accelerometer', 'Six poses, hold each still', state), demoBox, strip, h('div', { class: 'actions' }, start, placed), h('div', { class: 'actions' }, h('button', { class: 'btn', onclick: demo }, icon('play'), 'Replay demo'), rebootBtn()),
      why('Tips', h('p', null, 'Use a flat hard surface; a box corner helps for the side and nose poses. Do not tap the table. About 15 seconds. Battery can stay unplugged.')), nextBtn('accel'))
    drawStrip(); demo()
    return () => { off(); player && player.stop() }
  }

  // ---- compass -------------------------------------------------------------------------------------------
  RENDER.compass = async ({ guide, viewer, live, caption }) => {
    viewer.highlight(['gps']); viewer.view('iso')
    let player = null, mode = 'demo', saved = false, prevT = 0, paceEma = 0, curFace = null
    const deg = Object.fromEntries(COMPASS_ORDER.map(f => [f, 0]))
    const face = f => ({ level: 'Props up', back: 'Upside down', left: 'Left side', right: 'Right side', nosedown: 'Nose down', noseup: 'Nose up' }[f])
    const tiles = Object.fromEntries(COMPASS_ORDER.map(f => [f, ring(face(f), true)]))
    const coach = h('div', { class: 'coach' }, COMPASS_ORDER.map(f => tiles[f].el))
    const pace = h('div', { class: 'chip' }, 'pick up the drone'), now = h('div', { class: 'muted' }, '')
    const r1 = ring('M9N'), r2 = ring('internal'), rings = h('div', { class: 'rings' }, r1.el, r2.el)
    const state = h('div', { class: 'chip' }, 'idle'), result = h('div'), verify = h('div'), demoBox = h('div')
    const seg = h('div', { class: 'seg' })
    const paintSeg = () => seg.replaceChildren(...[['demo', 'Show me'], ['mirror', 'Mirror me']].map(([k, t]) => h('button', { class: mode === k ? 'on' : '', onclick: () => setMode(k) }, t)))
    function setMode(k) {
      mode = k; paintSeg()
      if (player) { player.stop(); player = null }
      if (k === 'demo') { player = motionPlayer(viewer, COMPASS_STEPS, caption); demoBox.replaceChildren(player.el); coach.hidden = true; pace.hidden = true; now.hidden = true }
      else { demoBox.replaceChildren(); caption.hidden = false; caption.replaceChildren(h('div', { class: 'instr' }, 'Your drone, live'), h('div', { class: 'muted' }, 'Turn it slowly and watch the faces fill')); coach.hidden = false; pace.hidden = false; now.hidden = false }
    }
    const resetCoach = () => { COMPASS_ORDER.forEach(f => { deg[f] = 0; tiles[f].set(0, '–') }) }
    const start = h('button', { class: 'btn primary big', onclick: async () => { resetCoach(); saved = false; verify.replaceChildren(); result.replaceChildren(); setMode('mirror'); await api.post('/api/cmd/mag', { action: 'start' }).then(r => { if (r.result !== 0) toast('refused: ' + r.result, 'warn') }).catch(e => toast(e.message, 'bad')) } }, icon('play'), 'Start')
    const accept = h('button', { class: 'btn ok big', onclick: async () => {
      accept.disabled = true
      try {
        const r = await api.post('/api/cmd/mag', { action: 'accept' })
        if (r.result !== 0) { toast(`The board did not accept the save (answer ${r.result}). Press Redo and calibrate again.`, 'bad'); accept.disabled = false; return }
        await new Promise(res => setTimeout(res, 900)); await loadParams(true)
        const off = Math.hypot(P.COMPASS_OFS_X || 0, P.COMPASS_OFS_Y || 0, P.COMPASS_OFS_Z || 0)
        if (off < 1) { toast('Save was accepted but the M9N offsets still read zero. Do not reboot yet: press Save again, or Redo.', 'warn'); accept.disabled = false; return }
        saved = true; toast(`Saved: M9N offsets ${Math.round(off)} mG. Now reboot the Pixhawk.`, 'ok'); drawSteps(); showVerify(); rkey = ''
      } catch (e) { toast(e.message, 'bad'); accept.disabled = false }
    } }, icon('check'), 'Save result')
    const redo = h('button', { class: 'btn', onclick: async () => { await api.post('/api/cmd/mag', { action: 'cancel' }); resetCoach(); result.replaceChildren(); toast('cancelled, press Start to redo') } }, 'Redo')
    const needle = h('i'), dial = h('div', { class: 'dial' }, needle, h('span', { class: 'n' }, 'N'))
    const hd = h('b', null, '–')
    function showVerify() { verify.replaceChildren(h('h4', { class: 'muted' }, 'Verify heading'), h('div', { class: 'row', style: { flexWrap: 'nowrap', gap: '16px' } }, dial, h('div', null, hd, h('div', { class: 'muted' }, 'Point the nose north (use your phone). The needle should sit on N.'), rebootBtn()))) }
    const grade = r => {
      if (r.status !== 4) return { label: 'Failed', kind: 'bad', note: MAG_STATUS[r.status] }
      const f = r.fitness
      return f <= 8 ? { label: 'Excellent', kind: 'ok' } : f <= 16 ? { label: 'Good', kind: 'ok' } : f <= 25 ? { label: 'Marginal', kind: 'warn', note: 'Usable, but redo for a better result' } : { label: 'Poor', kind: 'bad', note: 'Redo away from metal' }
    }
    // plain-language reasons and fixes, derived from the numbers the autopilot reported
    const tips = (r, off, missing) => {
      const t = [], ax = r.ofs.map(Math.abs), big = ax.indexOf(Math.max(...ax))
      if (missing.length) t.push(`Faces not covered: ${missing.map(face).join(', ')}. Do all six.`)
      if (off > 600) t.push(`A strong magnet or steel part is close to this compass, mostly ${['in front or behind', 'to the left or right', 'above or below'][big]} it. Check screws, washers and wires near the mast.`)
      if (r.status !== 4 || r.fitness > 16) t.push('Redo outdoors, away from metal, laptop and phone, battery unplugged, slow turns.')
      return t.length ? h('ul', { class: 'pre' }, t.map(x => h('li', null, x))) : null
    }
    let rkey = ''
    function paintResult(rp) {
      const missing = COMPASS_ORDER.filter(f => deg[f] < 270)
      const key = JSON.stringify(Object.entries(rp).map(([k, r]) => [k, r.status, Math.round(r.fitness * 10)])) + missing.join(); if (key === rkey) return; rkey = key
      if (!Object.keys(rp).length) { result.replaceChildren(); return }
      const cards = Object.entries(rp).map(([id, r]) => {
        const g = grade(r), off = Math.hypot(...r.ofs), sd = r.diag.every(d => d > 0.8 && d < 1.25)
        return h('div', { class: 'result ' + g.kind },
          h('div', { class: 'row', style: { flexWrap: 'nowrap' } }, h('span', { class: 'bigtick' }, icon(g.kind === 'ok' ? 'check' : 'alert')), h('div', null, h('b', null, `${+id === 0 ? 'M9N' : 'Internal'}: ${g.label}`), g.note ? h('div', { class: 'muted' }, g.note) : null)),
          h('div', { class: 'fitbar' }, h('i', { style: { transform: `scaleX(${Math.min(1, r.fitness / 30)})` } }), h('span', { class: 'mark', title: 'good limit' })),
          tips(r, off, missing),
          h('div', { class: 'kv' }, h('span', null, 'Fit (lower is better)'), h('span', null, num(r.fitness, 1)), h('span', null, 'Offsets'), h('span', null, `${num(off, 0)} mG${off > 600 ? ' (large)' : ''}`), h('span', null, 'Scale'), h('span', null, sd ? 'normal' : 'unusual')))
      })
      result.replaceChildren(h('h4', { class: 'muted' }, 'How it went'), saved ? null : h('div', { class: 'callout warn' }, h('b', null, 'Not saved yet. '), 'Press Save result before you reboot or unplug, or this result is lost.'), ...cards.filter(Boolean))
    }
    live.push(s => {
      const mg = s.cal && s.cal.mag, pr = (mg && mg.progress) || {}, rp = (mg && mg.report) || {}
      for (const [id, R] of [['0', r1], ['1', r2]]) { const p = pr[id], r = rp[id]; if (r) R.set(100, r.status === 4 ? 'done' : 'fail', r.status === 4 ? 'ok' : 'bad'); else if (p) R.set(p.pct); else R.set(0, '–') }
      const reps = Object.values(rp), allOk = reps.length && reps.every(r => r.status === 4)
      state.className = 'chip ' + (mg && mg.active ? 'info' : reps.length ? (allOk ? 'ok' : 'bad') : ''); state.textContent = mg && mg.active ? 'running' : reps.length ? (allOk ? 'finished' : 'failed') : 'idle'
      accept.disabled = saved || !reps.length || !allOk; paintResult(rp)
      // live coach from the real drone attitude
      const a = s.att
      if (a && mode === 'mirror') {
        const r = a.roll * D2R, p = a.pitch * D2R, gx = -Math.sin(p), gy = Math.sin(r) * Math.cos(p), gz = Math.cos(r) * Math.cos(p)
        const f = gz > 0.8 ? 'level' : gz < -0.8 ? 'back' : gy > 0.8 ? 'right' : gy < -0.8 ? 'left' : gx > 0.8 ? 'nosedown' : gx < -0.8 ? 'noseup' : null
        const rate = a.rr * gx + a.pr * gy + a.yr * gz, dt = prevT ? Math.min(0.2, s.t - prevT) : 0; prevT = s.t
        paceEma = paceEma * 0.85 + Math.abs(rate) * 0.15
        if (f && Math.abs(rate) > 3) deg[f] = Math.min(330, deg[f] + Math.abs(rate) * dt)
        for (const k of COMPASS_ORDER) { const pc = deg[k] / 300 * 100; tiles[k].set(pc, pc >= 100 ? 'done' : Math.round(Math.min(100, pc)) + '%', pc >= 100 ? 'ok' : (k === f ? '' : '')) }
        curFace = f
        now.textContent = f ? `Now: ${face(f)}` : 'Tilt a face toward the floor'
        pace.className = 'chip ' + (!f ? '' : paceEma < 8 ? 'warn' : paceEma > 55 ? 'bad' : 'ok'); pace.textContent = !f ? 'find a face' : paceEma < 8 ? 'a little faster' : paceEma > 55 ? 'too fast: slow down' : 'good pace'
        caption.replaceChildren(h('div', { class: 'instr' }, f ? face(f) : 'Tilt a face down'), h('div', { class: 'muted' }, pace.textContent))
      }
      if (s.att) { needle.style.transform = `rotate(${s.att.yaw}deg)`; hd.textContent = `${Math.round((s.att.yaw + 360) % 360)}°` }
    })
    paintSeg(); setMode('demo'); resetCoach()
    put(guide, hero('gps', 'Compass', 'Slow and steady, six faces', state), seg, demoBox, coach, h('div', { class: 'row' }, pace, now), rings,
      h('div', { class: 'actions' }, start, accept, redo), result, verify,
      h('div', { class: 'actions' }, rebootBtn()),
      why('Tips', h('p', null, 'Battery out. Stay away from metal, laptops and speakers, ideally outdoors. Aim for about 20 to 40 degrees per second, one full turn per face. Fit under 16 is good. If the GPS arrow does not point to the front, set COMPASS_ORIENT on the Params page.')), nextBtn('compass'))
    return () => { player && player.stop() }
  }

  // ---- level ---------------------------------------------------------------------------------------------
  RENDER.level = async ({ guide, live }) => {
    const dot = h('i'), bub = h('div', { class: 'bubble' }, dot), txt = h('div', { class: 'stats' })
    const run = (what, label, ic) => h('button', { class: 'btn' + (what === 'level' ? ' primary' : ''), onclick: async () => { try { const r = await api.post('/api/cmd/calibrate', { what }); toast(`${label}: ${r.result === 0 ? 'done' : 'answered ' + r.result}`, r.result === 0 ? 'ok' : 'warn'); await loadParams(true); drawSteps() } catch (e) { toast(e.message, 'bad') } } }, icon(ic), label)
    live.push(s => {
      if (!s.att) return
      const x = Math.max(-1, Math.min(1, s.att.roll / 10)) * 52, y = Math.max(-1, Math.min(1, s.att.pitch / 10)) * 52
      dot.style.transform = `translate(${x}px, ${y}px)`; bub.className = 'bubble' + (Math.abs(s.att.roll) < 0.5 && Math.abs(s.att.pitch) < 0.5 ? ' ok' : '')
      txt.replaceChildren(stat('Roll', `${num(s.att.roll, 2)}°`, Math.abs(s.att.roll) < 0.5 ? 'ok' : ''), stat('Pitch', `${num(s.att.pitch, 2)}°`, Math.abs(s.att.pitch) < 0.5 ? 'ok' : ''))
    })
    put(guide, hero('down', 'Level', 'Flat surface, do not touch', linkChip()), bub, txt,
      h('div', { class: 'actions' }, run('level', 'Set level', 'check'), run('gyro', 'Gyros', 'rotate'), run('baro', 'Baro', 'gauge')),
      why('Why', h('p', null, 'Green bubble means level within half a degree. Gyros also calibrate at every boot, so keep the drone still for a few seconds after power-up.')), nextBtn('level'))
  }

  // ---- battery -------------------------------------------------------------------------------------------
  RENDER.battery = async ({ guide, viewer, live, set }) => {
    viewer.highlight(['battery']); viewer.view('side')
    const pf = await api.get('/api/profile').catch(() => null), a = pf && pf.stages.find(s => s.id === 'A')
    const fill = h('i'), vtxt = h('b', null, '–'), viz = h('div', { class: 'battviz' }, fill, vtxt), cells = h('div', { class: 'stats' })
    const cap = h('input', { class: 'input', type: 'number', placeholder: 'mAh', value: P.BATT_CAPACITY, style: { width: '110px' } })
    const meas = h('input', { class: 'input', type: 'number', step: '0.01', placeholder: 'multimeter V', style: { width: '130px' } })
    const pending = a ? a.params.filter(p => p.status === 'change').length : 0
    live.push(s => {
      const v = s.batt ? s.batt.voltage : 0, pct = (v - 19.8) / (25.2 - 19.8)
      fill.style.transform = `scaleX(${v > 5 ? Math.max(0.03, Math.min(1, pct)) : 0})`; vtxt.textContent = v > 5 ? `${num(v, 2)} V` : 'no battery'
      viz.className = 'battviz ' + (v < 5 ? '' : v < 20.4 ? 'bad' : v < 21.6 ? 'warn' : '')
      cells.replaceChildren(stat('Per cell', v > 5 ? `${num(v / 6, 2)} V` : '–', v > 5 && v / 6 < 3.6 ? 'warn' : ''), stat('Current', s.batt && s.batt.current != null ? `${num(s.batt.current, 1)} A` : '–'), stat('Used', s.batt && s.batt.consumed_mah != null ? `${s.batt.consumed_mah} mAh` : '–'))
    })
    put(guide, hero('battery', 'Battery', '6S · 6200 mAh', linkChip()), viz, cells,
      h('div', { class: 'actions' }, h('button', { class: 'btn primary big', onclick: async () => { try { const r = await api.post('/api/profile/apply', { stage: 'A' }); toast(`applied · ${r.report.filter(x => x.result === 'set').length} changed`, 'ok'); await loadParams(true); go('battery') } catch (e) { toast(e.message, 'bad') } } }, icon('shieldok'), pending ? `Apply 6S settings (${pending})` : 'Settings applied')),
      h('div', { class: 'row' }, cap, h('button', { class: 'btn', onclick: async () => { const c = +cap.value; if (!(c > 500)) return toast('enter the pack mAh', 'warn'); await set('BATT_CAPACITY', c); await set('BATT_LOW_MAH', Math.round(c * 0.25)); await set('BATT_CRT_MAH', Math.round(c * 0.12)); toast('capacity saved', 'ok') } }, 'Save capacity')),
      h('div', { class: 'row', style: { marginTop: '8px' } }, meas, h('button', { class: 'btn', onclick: async () => { const m = +meas.value, r = snap().batt && snap().batt.voltage; if (!(m > 5 && r > 5)) return toast('plug the pack in and enter the multimeter reading', 'warn'); await set('BATT_VOLT_MULT', +(P.BATT_VOLT_MULT * m / r).toFixed(4)); toast('voltage calibrated', 'ok') } }, 'Calibrate voltage')),
      why('Thresholds', h('p', null, 'Low 21.6 V, critical 20.4 V, no arming below 22.2 V, thrust sag compensation 19.8 to 25.2 V. Capacity sets the 25 % and 12 % mAh failsafes.'),
        a ? h('table', null, h('tbody', null, a.params.map(r => h('tr', { class: r.status === 'change' ? 'chg' : '' }, h('td', null, h('code', null, r.name)), h('td', { class: 'num' }, r.current == null ? '–' : num(r.current, 2, '–')), h('td', { class: 'num' }, r.value))))) : null),
      nextBtn('battery'))
  }

  // ---- sensors -------------------------------------------------------------------------------------------
  RENDER.sensors = async ({ guide, viewer, live, set }) => {
    viewer.highlight(['gps', 'flow']); viewer.showLabels(true); viewer.view('iso')
    const gpsRing = ring('satellites'), grid = h('div', { class: 'stats' })
    live.push(s => {
      const g = s.gps || {}, r = s.range, f = s.flow
      gpsRing.set(Math.min(100, (g.sats || 0) / 14 * 100), `${g.sats || 0}`, g.fix >= 3 ? 'ok' : '')
      grid.replaceChildren(stat('GPS', fix(g.fix), g.fix >= 3 ? 'ok' : 'warn'), stat('HDOP', g.hdop != null ? num(g.hdop, 2) : '–', g.hdop != null && g.hdop < 1.4 ? 'ok' : ''),
        stat('Rangefinder', r ? `${num(r.m, 2)} m` : 'no data', r ? 'ok' : 'warn'), stat('Flow', f ? `${f.qual}/255` : 'no data', f && f.qual > 60 ? 'ok' : 'warn', f ? f.qual / 255 : null),
        stat('Safety switch', (s.prearm || []).some(t => /safety/i.test(t)) ? 'engaged' : 'released', (s.prearm || []).some(t => /safety/i.test(t)) ? 'warn' : 'ok'))
    })
    const seg = h('div', { class: 'seg' }), cfg = { gps: { EK3_SRC1_POSXY: 3, EK3_SRC1_VELXY: 3, EK3_SRC1_VELZ: 3, EK3_SRC1_POSZ: 1 }, flow: { EK3_SRC1_POSXY: 0, EK3_SRC1_VELXY: 5, EK3_SRC1_VELZ: 0, EK3_SRC1_POSZ: 1 } }
    const paintSeg = () => seg.replaceChildren(...[['gps', 'GPS'], ['flow', 'Optical flow']].map(([k, t]) => h('button', { class: P.EK3_SRC1_VELXY === cfg[k].EK3_SRC1_VELXY ? 'on' : '', onclick: () => pickSrc(k) }, t)))
    async function pickSrc(k) {
      if (k === 'flow' && !(await confirmBox({ title: 'Use optical flow for position?', danger: true, typed: 'FLOW', confirm: 'Switch', body: `A wrong flow orientation inverts the feedback and can cause a fly-away. FLOW_ORIENT_YAW is ${P.FLOW_ORIENT_YAW} now.`, checks: ['I verified the flow direction with the tilt test', 'First flow flight: large open area, hands on the sticks'] }))) return
      try { for (const [n, v] of Object.entries(cfg[k])) await set(n, v); toast('saved: reboot to apply', 'ok'); paintSeg() } catch (e) { toast(e.message, 'bad') }
    }
    paintSeg()
    put(guide, hero('gps', 'GPS · flow', 'Outside for a 3D fix', linkChip()), h('div', { class: 'rings' }, gpsRing.el), grid,
      h('h4', { class: 'muted' }, 'Position source'), seg,
      why('Tilt test', h('p', null, 'Hold it 30 cm over a textured floor and rock it forward and back. Flow x/y must change in the matching direction, and the rangefinder must show the height. If the sign is wrong, set FLOW_ORIENT_YAW to 18000. A wrong sign can cause a fly-away.')),
      why('GPS tips', h('p', null, 'Open sky, cold start 1 to 5 minutes, aim for 10+ satellites and HDOP under 1.4. Hold the M9N button 2 s to release the safety switch.')), nextBtn('sensors'))
  }

  // ---- radio ---------------------------------------------------------------------------------------------
  RENDER.radio = async ({ guide, live, set }) => {
    const bars = Array.from({ length: 8 }, () => ({ min: 3000, max: 0 }))
    let capOn = false
    const barsEl = h('div', { class: 'rcmini' }), info = h('span', { class: 'chip warn' }, 'no receiver yet')
    const FM = { STABILIZE: 0, ALT_HOLD: 2, LOITER: 5, POSHOLD: 16, FLOWHOLD: 22, RTL: 6, LAND: 9, AUTO: 3, ACRO: 1, GUIDED: 4 }, inv = Object.fromEntries(Object.entries(FM).map(([k, v]) => [v, k]))
    const sels = Array.from({ length: 6 }, (_, i) => h('select', { class: 'input' }, Object.entries(FM).map(([n, v]) => h('option', { value: v, selected: inv[P['FLTMODE' + (i + 1)]] === n }, n))))
    live.push(s => {
      const rc = s.rc; const ok = rc && rc.chan[0] > 800; info.className = 'chip ' + (ok ? 'ok' : 'warn'); info.textContent = ok ? 'receiver live' : 'no receiver yet'
      if (!rc) return
      if (capOn) rc.chan.slice(0, 8).forEach((v, i) => { if (v > 800) { bars[i].min = Math.min(bars[i].min, v); bars[i].max = Math.max(bars[i].max, v) } })
      barsEl.replaceChildren(...rc.chan.slice(0, 12).map((v, i) => h('div', { class: 'rcbar' }, h('span', null, i < 4 ? ['Roll', 'Pitch', 'Thr', 'Yaw'][i] : 'CH' + (i + 1)), bar(v, 1000, 2000), h('span', { class: 'num' }, v))))
    })
    async function save() { try { for (let i = 0; i < 4; i++) { const b = bars[i]; if (b.max < b.min || b.max - b.min < 300) continue; await set(`RC${i + 1}_MIN`, b.min); await set(`RC${i + 1}_MAX`, b.max); if (i !== 2) await set(`RC${i + 1}_TRIM`, Math.round((b.min + b.max) / 2)) } toast('stick ranges saved', 'ok') } catch (e) { toast(e.message, 'bad') } }
    put(guide, hero('signal', 'Radio', 'ELRS · RadioMaster', info), barsEl,
      h('div', { class: 'actions' }, h('button', { class: 'btn', onclick: e => { capOn = !capOn; if (capOn) bars.forEach(b => { b.min = 3000; b.max = 0 }); e.currentTarget.textContent = capOn ? 'Stop and save' : 'Capture sticks'; if (!capOn) save() } }, 'Capture sticks')),
      h('h4', { class: 'muted' }, 'Mode switch (CH5)'), h('div', { class: 'modes6' }, sels.map((s, i) => h('label', null, `Position ${i + 1}`, s))),
      h('div', { class: 'actions' }, h('button', { class: 'btn primary', onclick: async () => { try { await set('FLTMODE_CH', 5); for (let i = 0; i < 6; i++) await set('FLTMODE' + (i + 1), +sels[i].value); toast('modes saved', 'ok') } catch (e) { toast(e.message, 'bad') } } }, 'Save modes')),
      why('Setup notes', h('p', null, 'Wire the ELRS receiver to a free UART (TELEM3 or GPS2) and set that SERIAL protocol to 23 (RC input). Start with STABILIZE on position 1. Suggested: Stabilize, Alt Hold, Loiter, PosHold, RTL, Land.')), nextBtn('radio'))
  }

  // ---- ESC calibration -----------------------------------------------------------------------------------
  RENDER.esc = async ({ guide, viewer, live }) => {
    viewer.highlight(['esc1', 'esc2', 'esc3', 'esc4'])
    const state = h('span', { class: 'chip' }, `ESC_CALIBRATION ${P.ESC_CALIBRATION ?? 0}`)
    const arm = h('button', { class: 'btn danger big', onclick: async () => {
      if (!(await confirmBox({ title: 'Prepare ESC calibration', danger: true, typed: 'NO PROPS', confirm: 'Prepare', body: 'The ESCs are driven to FULL throttle during calibration. With propellers on that is a lethal spin-up.', checks: ['All propellers are removed', 'The battery is disconnected right now'] }))) return
      try { const r = await api.post('/api/cmd/esc_cal', { props_off: true, enable: true }); state.className = 'chip warn'; state.textContent = `armed for power-up (${r.value})`; toast('ready for the next power-up', 'ok') } catch (e) { toast(e.message, 'bad') } } }, icon('bolt'), 'Prepare')
    put(guide, hero('bolt', 'ESC calibration', 'Props OFF, battery OUT', state),
      h('div', { class: 'tl-steps' }, ...['Remove props, unplug battery and USB', 'Plug in USB, press Prepare', 'Unplug USB, plug in the battery', 'Hold the safety button until solid', 'Wait for tones and a long beep', 'Unplug the battery, retest motors'].map(t => h('div', null, t))),
      h('div', { class: 'actions' }, arm, h('button', { class: 'btn', onclick: async () => { const r = await api.post('/api/cmd/esc_cal', { props_off: true, enable: false }); state.className = 'chip'; state.textContent = `ESC_CALIBRATION ${r.value}` } }, 'Cancel'), h('button', { class: 'btn ok', onclick: () => { lsSet('esc', '1'); drawSteps(); toast('marked done') } }, 'Mark done')),
      why('About AT75A', h('p', null, 'It is a fixed-wing ESC (plain PWM, no DShot) and does not learn the throttle range by itself. Calibrating to 1000 to 2000 µs makes all four motors start together. The 6C resets ESC_CALIBRATION to 0 after the sequence.')), nextBtn('esc'))
    live.push(s => { if (s.batt && s.batt.voltage > 6 && state.textContent.includes('armed')) { state.className = 'chip bad'; state.textContent = 'battery in while USB attached' } })
  }

  // ---- pre-flight ----------------------------------------------------------------------------------------
  RENDER.ready = async ({ guide, live }) => {
    const LABELS = ['Link', 'Motors', 'Accelerometer', 'Compass', 'Level', 'Battery', 'GPS 3D fix', 'Flow + range', 'Radio', 'ESC', 'No pre-arm blocks']
    const tiles = LABELS.map(t => ({ t, ok: null, el: h('div', { class: 'chk' }) }))
    const grid = h('div', { class: 'checks' }, tiles.map(x => x.el)), pre = h('div', { class: 'actions' })
    let preKey = ''
    live.push(s => {
      const ok = [connected(), done.motors(), done.accel(), done.compass(), done.level(), done.battery(), s.gps && s.gps.fix >= 3, !!s.range && !!s.flow, done.radio(), done.esc(), done.ready()].map(Boolean)
      tiles.forEach((x, i) => {                              // update in place: rebuilding every frame would restart the tick animation
        if (x.ok === ok[i]) return
        x.ok = ok[i]; x.el.className = 'chk' + (ok[i] ? ' ok' : ''); x.el.replaceChildren(icon(ok[i] ? 'check' : 'alert'), x.t)
      })
      const n = ok.filter(Boolean).length, key = n + '|' + (s.prearm || []).slice(0, 4).join('|')
      if (key !== preKey) { preKey = key; pre.replaceChildren(h('span', { class: 'chip ' + (n === ok.length ? 'ok' : 'warn') }, `${n} of ${ok.length} ready`), ...(s.prearm || []).slice(0, 4).map(t => h('span', { class: 'chip warn' }, t.replace(/^PreArm: /, '')))) }
    })
    put(guide, hero('shieldok', 'Pre-flight', 'Everything green, then fly'), grid, pre,
      why('First flight plan', h('ol', null, h('li', null, 'Props on: CCW on motors 1+2, CW on 3+4. Pack strapped, balance checked.'), h('li', null, 'Open field, 15 m clear. Arm in STABILIZE, hover 1 m for 10 s, land.'), h('li', null, 'Check vibration under 30 m/s² and no clipping, then a 1 to 2 minute hover.'), h('li', null, 'Only then Loiter, notch filter and AutoTune.'))))
  }

  const unsub = subscribe(s => { if (s) for (const f of live) try { f(s) } catch (e) { console.error(e) } ; if (viewer && s && s.att) viewer.setAttitude(s.att.roll, s.att.pitch, s.att.yaw) })
  const tm = setInterval(drawSteps, 2000)
  return () => { unsub(); clearInterval(tm); if (cleanupStep) cleanupStep(); viewer && viewer.dispose() }
}
