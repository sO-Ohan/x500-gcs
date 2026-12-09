import { h } from '../ui.js'
import { store, subscribe } from '../store.js'
import { api } from '../api.js'

export async function mount(root) {
  const log = h('div', { class: 'log scroll', style: { flex: '1' } }), rates = h('tbody'), head = h('div', { class: 'kv' })
  let prev = {}, prevT = 0
  async function poll() {
    const s = await api.get('/api/link/stats').catch(() => null); if (!s) return
    const now = performance.now() / 1000, dt = now - prevT
    rates.replaceChildren(...s.messages.map(m => h('tr', null, h('td', null, m.type), h('td', { class: 'num' }, m.count), h('td', { class: 'num' }, prev[m.type] !== undefined && dt > 0 ? ((m.count - prev[m.type]) / dt).toFixed(1) + ' Hz' : '–'), h('td', { class: 'num' }, m.age + ' s'))))
    prev = Object.fromEntries(s.messages.map(m => [m.type, m.count])); prevT = now
    const sn = store.snap || {}
    head.replaceChildren(...[['Device', s.device], ['System id', s.sysid], ['Firmware', sn.firmware || '–'], ['Parameters cached', s.params], ['Autopilot load', sn.sys ? sn.sys.load + ' %' : '–'], ['MCU', sn.mcu ? `${sn.mcu.temp.toFixed(1)} °C · ${sn.mcu.vcc.toFixed(2)} V` : '–'], ['Comm drop', sn.sys ? sn.sys.drop_rate + ' %' : '–']].flatMap(([k, v]) => [h('span', null, k), h('span', null, String(v))]))
  }
  let n = -1
  const unsub = subscribe(() => {
    if (store.messages.length === n) return; n = store.messages.length
    const stick = log.scrollHeight - log.scrollTop - log.clientHeight < 40
    log.replaceChildren(...store.messages.map(m => h('div', { class: 's' + m.sev }, h('time', null, new Date(m.t * 1000).toLocaleTimeString()), m.text)))
    if (stick) log.scrollTop = log.scrollHeight
  })
  root.append(h('div', { class: 'grid g2', style: { height: '100%' } },
    h('div', { class: 'card', style: { display: 'flex', flexDirection: 'column' } }, h('h3', null, 'Autopilot messages'), log),
    h('div', { class: 'col scroll' }, h('div', { class: 'card' }, h('h3', null, 'Link'), head), h('div', { class: 'card' }, h('h3', null, 'MAVLink inspector'), h('table', null, h('thead', null, h('tr', null, ['Message', 'Count', 'Rate', 'Last'].map(x => h('th', null, x)))), rates)))))
  root.style.padding = '12px'; root.style.height = '100%'
  await poll(); const t = setInterval(poll, 2000)
  return () => { unsub(); clearInterval(t) }
}
