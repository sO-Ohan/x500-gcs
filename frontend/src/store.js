import { api } from './api.js'
import { demoSnapshot, demoCompass, demoSamples } from './demo.js'
export const store = { snap: null, messages: [], wsUp: false, cal: [], subs: new Set(), evSubs: new Set(), smpSubs: new Set() }
export const onSamples = fn => { store.smpSubs.add(fn); return () => store.smpSubs.delete(fn) }
export const subscribe = fn => { store.subs.add(fn); return () => store.subs.delete(fn) }
export const onEvent = fn => { store.evSubs.add(fn); return () => store.evSubs.delete(fn) }
const notify = () => store.subs.forEach(f => { try { f(store.snap) } catch (e) { console.error(e) } })

export function startWS() {
  if (new URLSearchParams(location.search).has('demo')) {   // preview without a drone
    const t0 = performance.now(); store.wsUp = true
    store.messages = ['u-blox NEO-M9N 1 HW: 00190000 SW: EXT CORE 4.04', 'ArduCopter V4.7.1 (demo)', 'EKF3 IMU0 is using GPS', 'Flow, rangefinder healthy'].map((text, i) => ({ t: Date.now() / 1000 - 60 + i, sev: 6, text }))
    const sc = new URLSearchParams(location.search).get('demo')
    setInterval(() => { let sn = demoSnapshot(t0); if (sc === 'compass') sn = demoCompass(sn, t0); store.snap = sn; notify(); const smp = demoSamples(t0); if (smp.length) store.smpSubs.forEach(f => f(smp)) }, 66)
    return
  }
  api.get('/api/messages?n=150').then(m => { store.messages = m }).catch(() => {})
  const url = (location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws'
  let ws
  const open = () => {
    ws = new WebSocket(url)
    ws.onopen = () => { store.wsUp = true; notify() }
    ws.onclose = () => { store.wsUp = false; store.snap = store.snap && { ...store.snap, connected: false }; notify(); setTimeout(open, 1500) }
    ws.onmessage = e => {
      const d = JSON.parse(e.data)
      store.snap = d.snap
      if (d.samples && d.samples.length) store.smpSubs.forEach(f => f(d.samples))
      for (const ev of d.events) {
        if (ev.kind === 'statustext') { store.messages.push(ev); if (store.messages.length > 400) store.messages.shift() }
        store.evSubs.forEach(f => f(ev))
      }
      notify()
    }
  }
  open()
}

// ---- helpers shared by views
export const SEV = ['EMERG', 'ALERT', 'CRIT', 'ERROR', 'WARN', 'NOTICE', 'INFO', 'DEBUG']
export const fix = n => ['No GPS', 'No fix', '2D fix', '3D fix', 'DGPS', 'RTK float', 'RTK fixed'][n] ?? '?'
export const num = (v, d = 1, fallback = '–') => (v === null || v === undefined || Number.isNaN(v) ? fallback : Number(v).toFixed(d))
