import { h, toast, confirmBox } from '../ui.js'
import { store } from '../store.js'
import { api } from '../api.js'

export async function mount(root) {
  let rows = [], filter = '', onlyDiff = false, base = null, baseName = ''
  const q = h('input', { class: 'input', placeholder: 'search parameter or description…  (e.g. BATT_, compass, SERIAL1)', style: { width: '380px' }, oninput: e => { filter = e.target.value.toLowerCase(); draw() } })
  const info = h('span', { class: 'muted' })
  const bsel = h('select', { class: 'input', onchange: async e => { baseName = e.target.value; base = baseName ? parseText(await api.text('/api/params/backups/' + baseName)) : null; draw() } }, h('option', { value: '' }, 'compare with backup…'))
  const tbody = h('tbody'), diffChk = h('input', { type: 'checkbox', onchange: e => { onlyDiff = e.target.checked; draw() } })
  const file = h('input', { type: 'file', accept: '.param,.parm,.txt', style: { display: 'none' }, onchange: importFile })
  const parseText = t => Object.fromEntries(t.split('\n').map(l => l.trim().split(/[\s,]+/)).filter(a => a.length >= 2 && !a[0].startsWith('#')).map(a => [a[0], +a[1]]))

  async function load(fetchNew) {
    info.textContent = 'loading…'
    if (fetchNew) { try { await api.post('/api/params/fetch') } catch (e) { toast(e.message, 'bad') } }
    const r = await api.get('/api/params'); rows = r.params
    info.textContent = `${r.count} / ${r.expected} parameters`
    const bl = await api.get('/api/params/backups').catch(() => [])
    bsel.replaceChildren(h('option', { value: '' }, 'compare with backup…'), ...bl.map(b => h('option', { value: b.name, selected: b.name === baseName }, b.name)))
    draw()
  }
  function draw() {
    let list = rows
    if (filter) list = list.filter(p => p.name.toLowerCase().includes(filter) || (p.meta && (p.meta.desc || '').toLowerCase().includes(filter)))
    if (onlyDiff && base) list = list.filter(p => base[p.name] === undefined || Math.abs(base[p.name] - p.value) > 1e-5 * Math.max(1, Math.abs(p.value)))
    const shown = list.slice(0, 250)
    tbody.replaceChildren(...shown.map(p => {
      const old = base && base[p.name]; const changed = base && (old === undefined || Math.abs(old - p.value) > 1e-5 * Math.max(1, Math.abs(p.value)))
      const inp = h('input', { class: 'input', value: fmt(p.value), onkeydown: e => { if (e.key === 'Enter') save(p, inp) } })
      const m = p.meta || {}
      const vals = m.values ? Object.entries(m.values).map(([k, v]) => `${k}=${v}`).join('  ·  ') : ''
      return h('tr', { class: changed ? 'chg' : '' },
        h('td', { style: { whiteSpace: 'nowrap' } }, h('code', null, p.name), m.reboot ? h('span', { class: 'warn', title: 'reboot required' }, ' ⟳') : null),
        h('td', null, inp, ' ', h('button', { class: 'btn sm', onclick: () => save(p, inp) }, 'set')),
        h('td', { class: 'muted', style: { fontSize: '12px' } }, changed ? `was ${old === undefined ? '(new)' : fmt(old)} ` : '', m.units || ''),
        h('td', { style: { fontSize: '12px' } }, h('b', null, m.name || ''), ' ', h('span', { class: 'muted' }, m.desc || ''), vals ? h('div', { class: 'muted' }, vals) : null, m.range ? h('div', { class: 'muted' }, `range ${m.range[0]} … ${m.range[1]}`) : null))
    }))
    info.textContent = `${list.length} match${list.length === 1 ? '' : 'es'}` + (list.length > 250 ? ' (showing 250 — refine the search)' : '') + `  ·  ${rows.length} total`
  }
  const fmt = v => (Number.isInteger(v) ? String(v) : String(+v.toPrecision(7)))
  async function save(p, inp) {
    const v = parseFloat(inp.value); if (Number.isNaN(v)) return toast('not a number', 'warn')
    try { const r = await api.post('/api/params/set', { name: p.name, value: v }); p.value = r.value; toast(`${p.name} = ${fmt(r.value)}`, 'ok'); draw() } catch (e) { toast(e.message, 'bad') }
  }
  async function importFile(e) {
    const f = e.target.files[0]; if (!f) return
    const text = await f.text(); const d = await api.post('/api/params/diff', { text })
    const changed = d.filter(r => r.exists && !r.same), missing = d.filter(r => !r.exists)
    if (!changed.length) return toast(`no differences (${d.length} parameters in file${missing.length ? ', ' + missing.length + ' unknown' : ''})`)
    const ok = await confirmBox({ title: `Apply ${changed.length} changed parameters?`, confirm: 'Apply', danger: true,
      body: h('div', { style: { maxHeight: '300px', overflow: 'auto' } }, h('table', null, h('tbody', null, changed.slice(0, 80).map(r => h('tr', null, h('td', null, h('code', null, r.name)), h('td', { class: 'num' }, fmt(r.current)), h('td', null, '→'), h('td', { class: 'num' }, fmt(r.file)))))), changed.length > 80 ? h('p', { class: 'muted' }, `…and ${changed.length - 80} more`) : null, h('p', { class: 'muted' }, 'A backup of the current values is saved first.')) })
    if (!ok) return
    await api.post('/api/params/backup?label=before-import')
    const r = await api.post('/api/params/apply', { values: Object.fromEntries(changed.map(c => [c.name, c.file])) })
    toast(`${r.filter(x => x.ok).length}/${r.length} applied`, r.every(x => x.ok) ? 'ok' : 'warn'); load(true)
  }

  root.append(h('div', { class: 'card', style: { display: 'flex', flexDirection: 'column', height: '100%' } },
    h('div', { class: 'row', style: { marginBottom: '10px' } }, q, bsel, h('label', { class: 'check', style: { margin: 0 } }, diffChk, 'only differences'), h('div', { class: 'grow' }), info,
      h('button', { class: 'btn', onclick: () => load(true) }, '⟳ Re-read'), h('button', { class: 'btn', onclick: async () => { const r = await api.post('/api/params/backup?label=manual'); toast('saved ' + r.name, 'ok'); load(false) } }, 'Backup now'),
      h('a', { class: 'btn', href: '/api/params/export', download: 'x500.param' }, 'Export'), h('button', { class: 'btn', onclick: () => file.click() }, 'Import…'), file,
      h('button', { class: 'btn', onclick: () => api.post('/api/cmd/reboot').then(() => toast('rebooting…')) }, 'Reboot FC')),
    h('div', { class: 'scroll', style: { flex: '1' } }, h('table', { class: 'ptable' }, h('thead', null, h('tr', null, ['Name', 'Value', '', 'Description'].map(x => h('th', null, x)))), tbody))))
  root.style.padding = '12px'; root.style.height = '100%'
  await load(false)
  const exp = +(info.textContent.split('/')[1] || 0)
  if (store.snap && store.snap.connected && (!rows.length || rows.length < 0.95 * (exp || 1000))) await load(true)
}
