import L from 'leaflet'
import { h, toast, confirmBox, strip } from '../ui.js'
import { icon } from '../icons.js'
import { store, subscribe, num, fix } from '../store.js'
import { api } from '../api.js'

const ESRI = 'https://server.arcgisonline.com/ArcGIS/rest/services'
const fld = (label, ctl) => h('label', { class: 'fld' }, h('span', null, label), ctl)
const km = (a, b, c, d) => { const r = Math.PI / 180, x = Math.sin((c - a) * r / 2) ** 2 + Math.cos(a * r) * Math.cos(c * r) * Math.sin((d - b) * r / 2) ** 2; return 12742 * Math.asin(Math.sqrt(x)) }
const ACTIONS = [[0, 'Report only'], [1, 'RTL, or Land without GPS'], [2, 'Land'], [3, 'Smart RTL, then RTL, then Land'], [4, 'Brake, then Land'], [5, 'Smart RTL, then Land']]
const TYPES = [[1, 'Maximum altitude'], [2, 'Circle around home'], [4, 'Polygon (drawn below)'], [8, 'Minimum altitude']]
const droneSvg = (deg) => `<svg viewBox="0 0 40 40" width="40" height="40" style="transform:rotate(${deg}deg);"><g stroke="#1f2b3a" stroke-width="2.4" stroke-linecap="round"><path d="M9 9l22 22M31 9L9 31"/></g><g fill="#eef3f7" stroke="#1f2b3a" stroke-width="1.6"><circle cx="9" cy="9" r="5"/><circle cx="31" cy="9" r="5"/><circle cx="9" cy="31" r="5"/><circle cx="31" cy="31" r="5"/></g><path d="M20 3l5 9h-10z" fill="#4f9a71" stroke="#1f2b3a" stroke-width="1.4"/><circle cx="20" cy="20" r="4.5" fill="#3f6f9a" stroke="#fff" stroke-width="1.5"/></svg>`

export async function mount(root) {
  root.style.padding = '4px 18px 18px 6px'
  const host = h('div', { id: 'map', style: { position: 'absolute', inset: '0' } })
  let tool = 'pan', wps = JSON.parse(localStorage.getItem('gcs.wps') || '[]'), fencePts = JSON.parse(localStorage.getItem('gcs.fencepoly') || '[]')
  const P = {}                                          // live FENCE_* values
  let airports = [], home = null, vpos = null, centeredOnce = false, nearAirport = null

  // ---------- map + layers
  const map = L.map(host, { zoomControl: false }).setView([23.8103, 90.4125], 15)
  map.attributionControl.setPrefix(false)
  L.control.zoom({ position: 'bottomleft' }).addTo(map)
  const imagery = L.tileLayer(`${ESRI}/World_Imagery/MapServer/tile/{z}/{y}/{x}`, { maxZoom: 19, attribution: 'Imagery © Esri, Maxar, Earthstar Geographics' })
  const labels = L.tileLayer(`${ESRI}/Reference/World_Boundaries_and_Places/MapServer/tile/{z}/{y}/{x}`, { maxZoom: 19, opacity: 0.9 })
  const roads = L.tileLayer(`${ESRI}/Reference/World_Transportation/MapServer/tile/{z}/{y}/{x}`, { maxZoom: 19, opacity: 0.75 })
  const topo = L.tileLayer(`${ESRI}/World_Topo_Map/MapServer/tile/{z}/{y}/{x}`, { maxZoom: 19, attribution: 'Tiles © Esri' })
  const osm = L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 19, attribution: '© OpenStreetMap' })
  const hybrid = L.layerGroup([imagery, roads, labels]).addTo(map)
  const air = L.layerGroup().addTo(map), fenceLayer = L.layerGroup().addTo(map), planLayer = L.layerGroup().addTo(map)
  const key = localStorage.getItem('gcs.openaip') || ''
  const overlays = { 'Airport zones (advisory)': air, 'Geofence': fenceLayer, 'Mission plan': planLayer }
  if (key) overlays['OpenAIP airspace (official data)'] = L.tileLayer(`https://api.tiles.openaip.net/api/data/openaip/{z}/{x}/{y}.png?apiKey=${encodeURIComponent(key)}`, { maxZoom: 18, opacity: 0.85, attribution: '© OpenAIP' }).addTo(map)
  L.control.layers({ 'Satellite + labels': hybrid, 'Satellite': imagery, 'Terrain': topo, 'Streets': osm }, overlays, { position: 'topright' }).addTo(map)
  const vm = L.marker([0, 0], { icon: L.divIcon({ className: '', html: droneSvg(0), iconSize: [40, 40], iconAnchor: [20, 20] }), zIndexOffset: 1000 })
  const track = L.polyline([], { color: '#fff3c4', weight: 3, opacity: 0.9 }).addTo(map)
  const homeM = L.marker([0, 0], { icon: L.divIcon({ className: '', html: '<div style="width:26px;height:26px;border-radius:8px;background:#eef3f7;border:2px solid #1f2b3a;display:grid;place-items:center;font:700 13px system-ui">H</div>', iconSize: [26, 26], iconAnchor: [13, 13] }) })

  // ---------- airspace (advisory rings from OurAirports, optional OpenAIP tiles)
  fetch('/data/airports.json').then(r => r.json()).then(a => { airports = a; nearest(); if (!vpos && nearAirport && km(23.8103, 90.4125, nearAirport[0], nearAirport[1]) < 10) map.fitBounds(L.circle([nearAirport[0], nearAirport[1]], { radius: 8500 }).getBounds()); drawAir() }).catch(() => {})
  function drawAir() {
    air.clearLayers()
    if (map.getZoom() < 8 || !airports.length) return
    const c = map.getCenter(), reach = map.getBounds().getNorthEast().distanceTo(c) / 1000 + 8.5; let n = 0   // a ring matters if any part of it can be on screen
    for (const [lat, lon, t, name, code] of airports) {
      if (km(c.lat, c.lng, lat, lon) > reach || n++ > 160) continue
      L.circle([lat, lon], { radius: 8000, color: '#c79a3a', weight: 1.5, fillColor: '#f1e3bd', fillOpacity: 0.16, interactive: false }).addTo(air)
      L.circle([lat, lon], { radius: 5000, color: '#c25b5b', weight: 2, fillColor: '#f2d2d2', fillOpacity: 0.26 }).bindTooltip(`${name} (${code})\n5 km: drone flight normally needs ATC permission\n8 km: caution`, { sticky: true }).addTo(air)
    }
  }
  map.on('moveend', () => { drawAir(); nearest() })

  // ---------- panels
  const tools = h('div', { class: 'tl' },
    ...[['pan', 'Pan', 'eye'], ['wp', 'Plan waypoints', 'pin'], ['fence', 'Draw fence', 'shield']].map(([id, t, ic]) => h('button', { class: 'tool' + (id === tool ? ' on' : ''), 'data-t': id, onclick: () => setTool(id) }, icon(ic), t)),
    h('button', { class: 'tool', onclick: () => vpos && map.setView(vpos, Math.max(map.getZoom(), 17)) }, icon('gps'), 'Find drone'),
    h('button', { class: 'tool', onclick: () => home && map.setView(home, Math.max(map.getZoom(), 17)) }, icon('home'), 'Home'))
  const hint = h('div', { class: 'glass', style: { position: 'absolute', zIndex: 700, left: '50%', bottom: '14px', transform: 'translateX(-50%)', padding: '8px 14px', fontSize: 'var(--fs-sm)', display: 'none' } })
  const stage = h('div', { class: 'stage', style: { background: '#50647b' } }, host, tools, hint)
  function setTool(t) {
    tool = t; tools.querySelectorAll('[data-t]').forEach(b => b.classList.toggle('on', b.dataset.t === t))
    hint.style.display = t === 'pan' ? 'none' : 'block'
    hint.textContent = t === 'wp' ? 'Click the map to add waypoints. Drag a marker to move it.' : t === 'fence' ? 'Click to add polygon corners (at least 3). Drag to adjust. The drone must stay INSIDE.' : ''
    host.style.cursor = t === 'pan' ? '' : 'crosshair'
  }
  map.on('click', e => {
    if (tool === 'wp') { wps.push({ lat: e.latlng.lat, lon: e.latlng.lng, alt: +altIn.value || 20 }); syncPlan() }
    if (tool === 'fence') { fencePts.push([e.latlng.lat, e.latlng.lng]); syncFence() }
  })

  // vehicle strips
  const sv = { fix: strip('GPS', '–'), pos: strip('Position', '–'), alt: strip('Height', '–'), spd: strip('Speed', '–') }
  const vehicle = h('section', { class: 'bay' }, h('h3', null, icon('gps'), 'Drone'), h('div', { class: 'rack' }, ...Object.values(sv)))

  // airspace card
  const nearEl = h('div', { class: 'strip' }), keyIn = h('input', { class: 'input', placeholder: 'OpenAIP API key (optional)', value: key, style: { width: '100%' } })
  const airCard = h('section', { class: 'bay' }, h('h3', null, icon('radar'), 'Airspace'),
    h('div', { class: 'card' },
      h('div', { class: 'legend' }, h('div', null, h('i', { class: 'swatch', style: { background: '#d9534f' } }), 'Within 5 km of an airport: flying normally needs ATC permission'), h('div', null, h('i', { class: 'swatch', style: { background: '#e8b83a' } }), '5 to 8 km: caution, check local rules')),
      nearEl,
      h('p', { class: 'muted', style: { fontSize: 'var(--fs-xs)', margin: '10px 0 6px' } }, 'Rings are approximate and drawn from public airport positions (OurAirports). They are advisory, not legal airspace. Check the rules of your country (in Bangladesh: CAAB) before flying. For official colored airspace polygons, paste a free OpenAIP key:'),
      h('div', { class: 'row', style: { flexWrap: 'nowrap' } }, keyIn, h('button', { class: 'btn', onclick: () => { localStorage.setItem('gcs.openaip', keyIn.value.trim()); toast('saved, reloading the map layers'); location.reload() } }, 'Save'))))
  function nearest() {
    if (!airports.length) return
    const c = vpos || [map.getCenter().lat, map.getCenter().lng]
    let best = null; for (const a of airports) { const d = km(c[0], c[1], a[0], a[1]); if (!best || d < best.d) best = { d, a } }
    const near = best.d < 5 ? 'bad' : best.d < 8 ? 'warn' : 'ok'
    const brg = (Math.atan2(Math.sin((best.a[1] - c[1]) * Math.PI / 180) * Math.cos(best.a[0] * Math.PI / 180), Math.cos(c[0] * Math.PI / 180) * Math.sin(best.a[0] * Math.PI / 180) - Math.sin(c[0] * Math.PI / 180) * Math.cos(best.a[0] * Math.PI / 180) * Math.cos((best.a[1] - c[1]) * Math.PI / 180)) * 180 / Math.PI + 360) % 360
    const dir = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW'][Math.round(brg / 45) % 8]
    nearAirport = best.a
    nearEl.className = 'strip ' + near
    nearEl.replaceChildren(h('span', { class: 'k' }, `Nearest airport · ${vpos ? 'from the drone' : 'from the map centre'}`), h('span', { class: 'v' }, `${best.d.toFixed(1)} km ${dir}`),
      h('span', { class: 'sub' }, `${best.a[3]} (${best.a[4]}) · ${best.d < 5 ? 'INSIDE the 5 km zone' : best.d < 8 ? 'inside the 8 km caution ring' : 'outside the airport rings'}`),
      h('button', { class: 'btn sm', style: { gridColumn: '1 / -1', justifySelf: 'start', marginTop: '4px' }, onclick: () => map.fitBounds(L.circle([best.a[0], best.a[1]], { radius: 8500 }).getBounds()) }, 'Show that airport zone'))
  }

  // geofence card
  const f = {
    en: h('input', { type: 'checkbox' }), alt: h('input', { class: 'input', type: 'number', style: { width: '90px' } }), min: h('input', { class: 'input', type: 'number', style: { width: '90px' } }),
    rad: h('input', { class: 'input', type: 'number', style: { width: '90px' } }), mar: h('input', { class: 'input', type: 'number', style: { width: '90px' } }),
    act: h('select', { class: 'input' }, ACTIONS.map(([v, t]) => h('option', { value: v }, t))),
    types: TYPES.map(([bit, t]) => ({ bit, el: h('input', { type: 'checkbox', onchange: syncFence }) })),
  }
  ;['alt', 'rad', 'min'].forEach(k => f[k].addEventListener('input', syncFence))
  const fenceInfo = h('div', { class: 'muted', style: { fontSize: 'var(--fs-xs)' } })
  const fenceCard = h('section', { class: 'bay' }, h('h3', null, icon('shield'), 'Geofence'),
    h('div', { class: 'card' },
      h('label', { class: 'check', style: { margin: '0 0 8px' } }, f.en, h('b', null, 'Geofence enabled on the drone')),
      h('div', { class: 'fields' },
        ...TYPES.map(([bit, t], i) => fld(t, f.types[i].el)),
        fld('Max altitude (m)', f.alt), fld('Min altitude (m)', f.min), fld('Circle radius (m)', f.rad), fld('Warning margin (m)', f.mar), fld('When breached', f.act)),
      h('div', { class: 'row', style: { marginTop: '12px' } },
        h('button', { class: 'btn primary', onclick: applyFence }, icon('check'), 'Save settings to drone'),
        h('button', { class: 'btn', onclick: () => { f.alt.value = 60; f.rad.value = 150; f.min.value = -10; f.mar.value = 5; f.act.value = 1; f.types[0].el.checked = f.types[1].el.checked = true; f.en.checked = true; syncFence(); toast('safe starter values loaded: 60 m, 150 m, RTL') } }, 'Starter values')),
      h('h4', { style: { marginTop: '14px' } }, 'Polygon fence'),
      h('div', { class: 'row' }, h('button', { class: 'btn', onclick: () => setTool('fence') }, icon('shield'), 'Draw'), h('button', { class: 'btn', onclick: () => { const ls = fenceLayer.getLayers(); const b = ls.length ? L.featureGroup(ls).getBounds() : null; b && b.isValid() ? map.fitBounds(b.pad(0.2)) : toast('no fence drawn yet', 'warn') } }, icon('eye'), 'Show fence'), h('button', { class: 'btn', onclick: uploadPoly }, icon('upload'), 'Upload to drone'), h('button', { class: 'btn', onclick: loadPoly }, 'Load from drone'),
        h('button', { class: 'btn', onclick: () => { fencePts = []; syncFence() } }, icon('trash'), 'Clear drawing')),
      fenceInfo))

  async function loadParams() {
    try { const r = await api.get('/api/params'); for (const p of r.params) if (p.name.startsWith('FENCE_')) P[p.name] = p.value } catch { /* offline */ }
    f.en.checked = !!P.FENCE_ENABLE; f.alt.value = P.FENCE_ALT_MAX ?? ''; f.min.value = P.FENCE_ALT_MIN ?? ''; f.rad.value = P.FENCE_RADIUS ?? ''; f.mar.value = P.FENCE_MARGIN ?? ''; f.act.value = P.FENCE_ACTION ?? 1
    f.types.forEach(t => (t.el.checked = !!((P.FENCE_TYPE | 0) & t.bit))); syncFence()
  }
  const typeMask = () => f.types.reduce((m, t) => m | (t.el.checked ? t.bit : 0), 0)
  async function applyFence() {
    if (!store.snap || !store.snap.connected) return toast('connect the Pixhawk first', 'warn')
    const mask = typeMask(), want = { FENCE_TYPE: mask, FENCE_ALT_MAX: +f.alt.value, FENCE_ALT_MIN: +f.min.value, FENCE_RADIUS: +f.rad.value, FENCE_MARGIN: +f.mar.value, FENCE_ACTION: +f.act.value, FENCE_ENABLE: f.en.checked ? 1 : 0 }
    if (!(await confirmBox({ title: 'Save geofence settings?', confirm: 'Save', body: h('div', null, h('p', null, f.en.checked ? 'The fence will be ACTIVE: when the drone crosses it, it will ' + ACTIONS.find(a => a[0] === want.FENCE_ACTION)[1].toLowerCase() + '.' : 'The fence will be saved but switched off.'), h('p', { class: 'muted' }, 'A parameter backup is saved first. Fences need a GPS fix to work.')) }))) return
    try { await api.post('/api/params/backup?label=before-fence'); const r = await api.post('/api/params/apply', { values: want }); toast(r.every(x => x.ok) ? 'fence saved to the drone' : 'some values were refused', r.every(x => x.ok) ? 'ok' : 'warn'); await loadParams() } catch (e) { toast(e.message, 'bad') }
  }
  async function uploadPoly() {
    if (fencePts.length < 3) return toast('draw at least 3 corners first', 'warn')
    if (!(await confirmBox({ title: 'Upload polygon fence?', confirm: 'Upload', body: `${fencePts.length} corners become the keep-inside area stored on the Pixhawk. Turn on "Polygon" in the settings and save them to use it.` }))) return
    try { const r = await api.post('/api/fence/polygon', { points: fencePts }); toast(r.ok ? `polygon stored on the drone (${r.count} corners)` : `the drone answered ${r.ack}`, r.ok ? 'ok' : 'warn') } catch (e) { toast(e.message, 'bad') }
  }
  async function loadPoly() {
    try { const r = await api.get('/api/fence'); fencePts = r.polygon; syncFence(); toast(r.polygon.length ? `loaded ${r.polygon.length} corners` : 'the drone has no polygon fence') } catch (e) { toast(e.message, 'bad') }
  }
  function syncFence() {
    localStorage.setItem('gcs.fencepoly', JSON.stringify(fencePts)); fenceLayer.clearLayers()
    const c = home || vpos || [map.getCenter().lat, map.getCenter().lng], tm = typeMask()
    if (tm & 2 && +f.rad.value > 0) L.circle(c, { radius: +f.rad.value, color: '#4f9a71', weight: 3, dashArray: '10 8', fill: false }).bindTooltip(`Fence radius ${f.rad.value} m`, { sticky: true }).addTo(fenceLayer)
    if (fencePts.length >= 3) L.polygon(fencePts, { color: '#4f9a71', weight: 3, dashArray: '10 8', fillColor: '#4f9a71', fillOpacity: 0.12 }).addTo(fenceLayer)
    else if (fencePts.length) L.polyline(fencePts, { color: '#4f9a71', weight: 3, dashArray: '10 8' }).addTo(fenceLayer)
    fencePts.forEach((p, i) => L.marker(p, { draggable: true, icon: L.divIcon({ className: '', html: `<div style="width:20px;height:20px;border-radius:6px;background:#4f9a71;color:#fff;font:700 11px/20px system-ui;text-align:center;border:2px solid #fff">${i + 1}</div>`, iconSize: [20, 20], iconAnchor: [10, 10] }) })
      .on('dragend', e => { const q = e.target.getLatLng(); fencePts[i] = [q.lat, q.lng]; syncFence() }).addTo(fenceLayer))
    fenceInfo.textContent = `${f.en.checked ? 'Enabled' : 'Off'} · ${tm & 1 ? f.alt.value + ' m ceiling · ' : ''}${tm & 2 ? f.rad.value + ' m circle · ' : ''}${tm & 4 ? fencePts.length + '-corner polygon · ' : ''}${ACTIONS.find(a => a[0] === +f.act.value)?.[1] || ''}`
  }

  // mission plan (local; export only)
  const altIn = h('input', { class: 'input', type: 'number', value: 20, style: { width: '70px' } }), wpList = h('div')
  const planCard = h('section', { class: 'bay' }, h('h3', null, icon('pin'), 'Mission plan'),
    h('div', { class: 'card' }, h('p', { class: 'muted', style: { fontSize: 'var(--fs-xs)' } }, 'Plan here, export a .waypoints file for any ground station. Upload to the drone stays off until the first manual flights are done.'),
      h('div', { class: 'row' }, 'Default altitude', altIn, 'm', h('button', { class: 'btn', onclick: () => setTool('wp') }, icon('pin'), 'Add points')), wpList,
      h('div', { class: 'row', style: { marginTop: '8px' } }, h('button', { class: 'btn', onclick: () => { wps = []; syncPlan() } }, icon('trash'), 'Clear'), h('button', { class: 'btn primary', onclick: exportWp }, icon('upload'), 'Export .waypoints'))))
  function syncPlan() {
    localStorage.setItem('gcs.wps', JSON.stringify(wps)); planLayer.clearLayers()
    if (wps.length > 1) L.polyline(wps.map(w => [w.lat, w.lon]), { color: '#ffe9a8', weight: 3, dashArray: '4 6' }).addTo(planLayer)
    wps.forEach((w, i) => L.marker([w.lat, w.lon], { draggable: true, icon: L.divIcon({ className: '', html: `<div style="width:24px;height:24px;border-radius:50%;background:#3f6f9a;color:#fff;font:700 12px/24px system-ui;text-align:center;border:2px solid #fff">${i + 1}</div>`, iconSize: [24, 24], iconAnchor: [12, 12] }) }).on('dragend', e => { const q = e.target.getLatLng(); w.lat = q.lat; w.lon = q.lng; syncPlan() }).addTo(planLayer))
    wpList.replaceChildren(...wps.map((w, i) => h('div', { class: 'row' }, h('span', { style: { width: '22px' } }, i + 1), h('span', { class: 'muted' }, `${w.lat.toFixed(5)}, ${w.lon.toFixed(5)}`), h('input', { class: 'input', type: 'number', value: w.alt, style: { width: '64px' }, onchange: e => { w.alt = +e.target.value; syncPlan() } }), h('button', { class: 'btn sm', onclick: () => { wps.splice(i, 1); syncPlan() } }, icon('x')))))
  }
  function exportWp() {
    if (!wps.length) return toast('add waypoints first', 'warn')
    const lines = ['QGC WPL 110', `0\t1\t0\t16\t0\t0\t0\t0\t${wps[0].lat}\t${wps[0].lon}\t0\t1`]
    wps.forEach((w, i) => lines.push(`${i + 1}\t0\t3\t16\t0\t0\t0\t0\t${w.lat}\t${w.lon}\t${w.alt}\t1`))
    h('a', { href: URL.createObjectURL(new Blob([lines.join('\n') + '\n'])), download: 'x500.waypoints' }).click()
  }

  root.append(h('div', { class: 'mapwrap' }, stage, h('div', { class: 'mapside' }, vehicle, airCard, fenceCard, planCard)))
  syncPlan(); await loadParams(); setTimeout(() => map.invalidateSize(), 120)

  const unsub = subscribe(s => {
    if (!s) return
    const g = s.gps, p = s.pos, up = s.connected
    const ok = up && g && g.fix >= 3 && p && (p.lat || p.lon)
    sv.fix.replaceWith(sv.fix = strip('GPS', up && g ? fix(g.fix) : 'no link', { kind: ok ? 'ok' : 'warn', sub: up && g ? `${g.sats} satellites` : null }))
    if (ok) {
      vpos = [p.lat, p.lon]; vm.setLatLng(vpos); if (!map.hasLayer(vm)) vm.addTo(map)
      vm.getElement() && (vm.getElement().innerHTML = droneSvg(s.hud ? s.hud.heading : 0))
      const pts = track.getLatLngs(); if (!pts.length || Math.abs(pts[pts.length - 1].lat - p.lat) > 1e-6 || Math.abs(pts[pts.length - 1].lng - p.lon) > 1e-6) track.addLatLng(vpos)
      if (!centeredOnce) { map.setView(vpos, 18); centeredOnce = true; nearest(); syncFence() }
    }
    if (s.home && (s.home.lat || s.home.lon)) { home = [s.home.lat, s.home.lon]; homeM.setLatLng(home); if (!map.hasLayer(homeM)) homeM.addTo(map) }
    sv.pos.replaceWith(sv.pos = strip('Position', ok ? `${num(p.lat, 6)}, ${num(p.lon, 6)}` : 'no fix yet'))
    sv.alt.replaceWith(sv.alt = strip('Height above home', up && p ? `${num(p.rel_alt, 1)} m` : '–'))
    sv.spd.replaceWith(sv.spd = strip('Speed · heading', up && s.hud ? `${num(s.hud.groundspeed, 1)} m/s · ${s.hud.heading}°` : '–'))
  })
  return () => { unsub(); map.remove() }
}
