import L from 'leaflet'
import { h } from '../ui.js'
import { icon } from '../icons.js'

const ESRI = 'https://server.arcgisonline.com/ArcGIS/rest/services'
const droneSvg = deg => `<svg viewBox="0 0 40 40" width="30" height="30" style="transform:rotate(${deg}deg);"><g stroke="#1f2b3a" stroke-width="2.4" stroke-linecap="round"><path d="M9 9l22 22M31 9L9 31"/></g><g fill="#eef3f7" stroke="#1f2b3a" stroke-width="1.6"><circle cx="9" cy="9" r="5"/><circle cx="31" cy="9" r="5"/><circle cx="9" cy="31" r="5"/><circle cx="31" cy="31" r="5"/></g><path d="M20 3l5 9h-10z" fill="#4f9a71" stroke="#1f2b3a" stroke-width="1.4"/><circle cx="20" cy="20" r="4.5" fill="#3f6f9a" stroke="#fff" stroke-width="1.5"/></svg>`

// small live map for the dashboard: satellite, drone, track, home. The full tools (fence, waypoints) stay on the Map page.
export function createMiniMap() {
  const host = h('div', { class: 'mm-host', style: { position: 'absolute', inset: '0' } })
  const note = h('div', { class: 'mm-note' }, 'Waiting for a GPS fix to place the drone')
  const open = h('button', { class: 'tool mm-open', onclick: () => { location.hash = 'map' } }, icon('map'), 'Full map')
  const el = h('div', { class: 'minimap' }, host, note, open)
  const map = L.map(host, { zoomControl: true, attributionControl: false }).setView([23.8103, 90.4125], 15)
  L.layerGroup([
    L.tileLayer(`${ESRI}/World_Imagery/MapServer/tile/{z}/{y}/{x}`, { maxZoom: 19 }),
    L.tileLayer(`${ESRI}/Reference/World_Transportation/MapServer/tile/{z}/{y}/{x}`, { maxZoom: 19, opacity: 0.75 }),
    L.tileLayer(`${ESRI}/Reference/World_Boundaries_and_Places/MapServer/tile/{z}/{y}/{x}`, { maxZoom: 19, opacity: 0.9 }),
  ]).addTo(map)
  const vm = L.marker([0, 0], { icon: L.divIcon({ className: '', html: droneSvg(0), iconSize: [30, 30], iconAnchor: [15, 15] }), zIndexOffset: 1000 })
  const track = L.polyline([], { color: '#fff3c4', weight: 3, opacity: 0.9 }).addTo(map)
  const homeM = L.marker([0, 0], { icon: L.divIcon({ className: '', html: '<div style="width:22px;height:22px;border-radius:7px;background:#eef3f7;border:2px solid #1f2b3a;display:grid;place-items:center;font:700 12px system-ui">H</div>', iconSize: [22, 22], iconAnchor: [11, 11] }) })
  let centered = false
  const ro = new ResizeObserver(() => map.invalidateSize())
  ro.observe(host)
  return {
    el,
    update(s) {
      const g = s && s.gps, p = s && s.pos
      const ok = !!(s && s.connected && g && g.fix >= 3 && p && (p.lat || p.lon))
      note.hidden = ok
      if (ok) {
        const at = [p.lat, p.lon]; vm.setLatLng(at); if (!map.hasLayer(vm)) vm.addTo(map)
        const e = vm.getElement(); if (e) e.innerHTML = droneSvg(s.hud ? s.hud.heading : 0)
        const pts = track.getLatLngs(); if (!pts.length || Math.abs(pts[pts.length - 1].lat - p.lat) > 1e-6 || Math.abs(pts[pts.length - 1].lng - p.lon) > 1e-6) track.addLatLng(at)
        if (!centered) { map.setView(at, 18); centered = true }
      }
      if (s && s.home && (s.home.lat || s.home.lon)) { homeM.setLatLng([s.home.lat, s.home.lon]); if (!map.hasLayer(homeM)) homeM.addTo(map) }
    },
    dispose() { ro.disconnect(); map.remove() },
  }
}
