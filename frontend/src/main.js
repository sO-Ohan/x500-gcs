import '@fontsource/atkinson-hyperlegible-next/400.css'
import '@fontsource/atkinson-hyperlegible-next/500.css'
import '@fontsource/atkinson-hyperlegible-next/600.css'
import '@fontsource/atkinson-hyperlegible-next/700.css'
import './style.css'
import 'leaflet/dist/leaflet.css'
import { h, $, toast } from './ui.js'
import { icon } from './icons.js'
import { store, startWS, subscribe, fix, num } from './store.js'
import { api } from './api.js'
import * as dashboard from './views/dashboard.js'
import * as setup from './views/setup.js'
import * as params from './views/params.js'
import * as profile from './views/profile.js'
import * as map from './views/map.js'
import * as tune from './views/tune.js'
import * as flowcheck from './views/flowcheck.js'
import * as inspector from './views/inspector.js'

const ROUTES = [
  ['dashboard', 'gauge', 'Fly', dashboard], ['setup', 'steps', 'Setup', setup], ['map', 'map', 'Map', map], ['tune', 'rig', 'Tune', tune], ['flowcheck', 'eye', 'Flow', flowcheck], ['gap'],
  ['profile', 'chip', 'Drone', profile], ['params', 'sliders', 'Params', params], ['inspector', 'activity', 'Link', inspector],
]
const app = $('#app')
const brand = h('div', { class: 'brand', title: 'X500 GCS' })
brand.innerHTML = '<svg viewBox="0 0 32 32" fill="none"><rect width="32" height="32" rx="9" fill="#eef3f7"/><path d="M8 8l16 16M24 8L8 24" stroke="#3f6f9a" stroke-width="3" stroke-linecap="round"/><circle cx="16" cy="16" r="4.2" fill="#4f9a71"/></svg>'

// ---- the connection button: the single answer to "is the Pixhawk linked?"
const lampIcon = h('span', { class: 'lamp' }, icon('plug'))
const linkTitle = h('b', null, '…'), linkSub = h('small', null, '')
const linkBtn = h('button', { class: 'link-btn', onclick: openLink, 'aria-haspopup': 'dialog' }, lampIcon, h('span', null, linkTitle, linkSub))
const pill = (id, ic) => { const el = h('span', { class: 'pill', id }, icon(ic), h('span', null, '–')); return el }
const pMode = pill('p-mode', 'zap'), pArm = pill('p-arm', 'lock'), pBatt = pill('p-batt', 'battery'), pGps = pill('p-gps', 'gps')
const linkbar = h('header', { class: 'linkbar' }, brand, linkBtn, h('div', { class: 'pills' }, pMode, pArm, pBatt, pGps))
const rail = h('nav', { class: 'rail', 'aria-label': 'Sections' }, ROUTES.map(r => r[0] === 'gap' ? h('div', { class: 'gap' }) :
  h('a', { 'data-r': r[0], tabindex: 0, role: 'link', onclick: () => { location.hash = r[0] }, onkeydown: e => { if (e.key === 'Enter') location.hash = r[0] } }, icon(r[1]), r[2])))
const main = h('main')
app.append(linkbar, rail, main)

let cleanup = null
async function route() {
  const name = location.hash.slice(1).split('/')[0] || 'dashboard'
  const r = ROUTES.find(x => x[0] === name) || ROUTES[0]
  rail.querySelectorAll('a').forEach(a => a.classList.toggle('on', a.dataset.r === r[0]))
  if (cleanup) { try { cleanup() } catch (e) { console.error(e) } cleanup = null }
  main.replaceChildren(); main.scrollTop = 0; main.style.padding = ''
  try { cleanup = await r[3].mount(main) } catch (e) { console.error(e); main.append(h('div', { class: 'card' }, 'This view failed to load: ' + e.message)) }
}
addEventListener('hashchange', route)

function setPill(el, text, kind = '') { el.className = 'pill ' + kind; el.lastChild.textContent = text }
let ports = []
subscribe(s => {
  const sv = !store.wsUp
  const up = !!(s && s.connected)
  linkBtn.className = 'link-btn ' + (sv ? '' : up ? 'up' : s && s.device ? 'wait' : '')
  if (sv) { linkTitle.textContent = 'GCS server offline'; linkSub.textContent = 'start it with ./start.sh' }
  else if (up) { linkTitle.textContent = 'Pixhawk 6C connected'; linkSub.textContent = `ArduCopter ${s.firmware || ''} · ${(s.device || '').includes('serial') ? 'USB' : s.device}  · heartbeat ${num(s.vehicle ? s.vehicle.hb_age : 0, 1)} s` }
  else if (s && s.device) {
    const gone = s.error && /could not open port|No such file|Errno 2/i.test(s.error)
    linkTitle.textContent = gone ? 'Pixhawk unplugged?' : 'Looking for the Pixhawk…'
    linkSub.textContent = gone ? 'waiting for the USB port to appear' : s.error ? s.error.slice(0, 48) : 'port open, waiting for a heartbeat'
  }
  else { linkTitle.textContent = 'Pixhawk not connected'; linkSub.textContent = 'click to choose a port' }
  if (!up) { setPill(pMode, 'no link'); setPill(pArm, 'no link'); setPill(pBatt, 'no link'); setPill(pGps, 'no link'); return }
  const v = s.vehicle
  if (v) { setPill(pMode, v.mode, 'info'); setPill(pArm, v.armed ? 'ARMED' : 'Disarmed', v.armed ? 'bad' : 'ok') }
  if (s.gps) setPill(pGps, `${fix(s.gps.fix)} · ${s.gps.sats} sat`, s.gps.fix >= 3 ? 'ok' : 'warn')
  if (s.batt) { const vv = s.batt.voltage; setPill(pBatt, vv > 5 ? `${num(vv, 2)} V` : 'no pack', vv > 5 ? (vv < 21.6 ? 'bad' : 'ok') : 'warn') }
})

let pop = null
async function openLink() {
  if (pop) { pop.remove(); pop = null; return }
  ports = await api.get('/api/ports').catch(() => [])
  const s = store.snap || {}
  const sel = h('select', { class: 'input', style: { flex: 1, minWidth: 0 } }, ports.length ? ports.map(p => h('option', { value: p.device, selected: p.device === s.device }, (p.likely ? 'Pixhawk · ' : '') + p.label)) : h('option', { value: '' }, 'no serial ports found'))
  const baudSel = h('select', { class: 'input', title: 'Serial speed', style: { width: '120px', flex: 'none' } },
    h('option', { value: 0 }, 'Auto speed'), h('option', { value: 230400 }, 'Radio 230400'), h('option', { value: 115200 }, 'USB 115200'), h('option', { value: 921600 }, 'Fast 921600'))
  const autoBaud = d => /ttyUSB|FTDI|SiK|CP210|CH340/i.test(d || '') ? 230400 : 115200
  const close = () => { pop && pop.remove(); pop = null }
  const row = (k, v) => [h('span', null, k), h('span', null, v)]
  pop = h('div', { class: 'popover', role: 'dialog', 'aria-label': 'Autopilot link' },
    h('h3', null, s.connected ? 'Pixhawk 6C is connected' : 'Connect the Pixhawk'),
    h('p', { class: 'muted' }, s.connected ? 'Telemetry is live. Disconnect only to unplug or switch ports.' : 'Plug the Pixhawk in over USB, or the SiK radio, choose the port, and press Connect.'),
    h('div', { class: 'row', style: { flexWrap: 'nowrap' } }, sel, baudSel,
      h('button', { class: 'btn primary', disabled: !ports.length, onclick: async () => { const baud = +baudSel.value || autoBaud(sel.value); await api.post('/api/connect', { device: sel.value, baud }); toast(`connecting at ${baud}…`); close() } }, 'Connect'),
      h('button', { class: 'btn', onclick: async () => { await api.post('/api/disconnect'); toast('disconnected'); close() } }, 'Disconnect')),
    h('div', { class: 'kv', style: { margin: '12px 0 4px' } }, ...row('Port', s.device || '–'), ...row('Firmware', s.firmware ? 'ArduCopter ' + s.firmware : '–'), ...row('System id', s.vehicle ? s.vehicle.sysid : '–'), ...row('Heartbeat', s.vehicle ? num(s.vehicle.hb_age, 1) + ' s ago' : '–')),
    !s.connected ? h('div', { class: 'callout' }, h('b', null, 'Not seeing it? '), 'Check the USB cable carries data, no other ground station (QGroundControl, Mission Planner) holds the port, and your user is in the `uucp`/`dialout` group.') : null)
  document.body.append(pop)
  setTimeout(() => addEventListener('click', function off(e) { if (pop && !pop.contains(e.target) && !linkBtn.contains(e.target)) { close(); removeEventListener('click', off) } }), 0)
}

startWS(); route()
