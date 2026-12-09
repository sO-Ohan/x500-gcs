import { h, toast, confirmBox, chip } from '../ui.js'
import { api } from '../api.js'
import { num } from '../store.js'

function hwTable(hw) {
  const link = src => (src && src.startsWith('http') ? h('a', { href: src, target: '_blank', rel: 'noopener', style: { fontSize: '12px', color: 'var(--accent)' } }, 'source') : h('span', { class: 'muted', style: { fontSize: '12px' } }, src || ''))
  const row = x => h('tr', null,
    h('td', { class: 'muted', style: { whiteSpace: 'nowrap' } }, x.cat),
    h('td', null, h('b', null, x.name), h('div', { class: 'muted', style: { fontSize: '12px' } }, x.detail), link(x.src)))
  return h('table', null, h('tbody', null, hw.map(row)))
}

export async function mount(root) {
  const el = h('div', { class: 'col', style: { maxWidth: '1200px' } }); root.append(el)
  async function draw() {
    let pf; try { pf = await api.get('/api/profile') } catch (e) { return el.replaceChildren(h('div', { class: 'card' }, e.message)) }
    const { profile, stages } = pf
    el.replaceChildren(
      h('div', { class: 'card' }, h('h3', null, 'Drone profile'), h('div', { class: 'big' }, profile.name), h('div', { class: 'muted' }, `Tested firmware: ${profile.firmware_tested}  ·  profile id ${profile.id}`)),
      h('div', { class: 'card' }, h('h3', null, 'Hardware (researched)'), hwTable(profile.hardware)),
      ...stages.map(st => {
        const ch = st.params.filter(p => p.status === 'change').length, miss = st.params.filter(p => p.status === 'missing').length
        return h('div', { class: 'card' }, h('div', { class: 'row' }, h('h3', { style: { margin: 0 } }, `Stage ${st.id} — ${st.title}`), ch ? chip(`${ch} to change`, 'warn') : miss ? chip(`${miss} not available yet`, 'info') : chip('applied', 'ok'), h('div', { class: 'grow' }),
          h('button', { class: 'btn primary', disabled: !ch, onclick: () => apply(st) }, ch ? `Apply stage ${st.id}` : 'Up to date')),
          h('table', null, h('thead', null, h('tr', null, ['Parameter', 'Now', 'Target', 'Why'].map(x => h('th', null, x)))), h('tbody', null, st.params.map(p => h('tr', { class: p.status === 'change' ? 'chg' : '' },
            h('td', null, h('code', null, p.name), p.status === 'missing' ? h('span', { class: 'muted' }, ' (after reboot)') : null), h('td', { class: 'num' }, p.current == null ? '–' : num(p.current, 3, '–').replace(/\.?0+$/, '')), h('td', { class: 'num' }, p.value), h('td', { class: 'muted', style: { fontSize: '12px' } }, p.why))))))
      }),
      h('div', { class: 'card' }, h('h3', null, 'Still needed from you (not applied)'), h('table', null, h('tbody', null, profile.pending.map(p => h('tr', null, h('td', { style: { whiteSpace: 'nowrap' } }, h('b', null, p.title)), h('td', null, p.why, h('div', { class: 'warn', style: { fontSize: '12px' } }, 'blocked on: ' + p.blocked_on))))))))
  }
  async function apply(st) {
    const ok = await confirmBox({ title: `Apply stage ${st.id}?`, confirm: 'Apply', body: h('div', null, h('p', null, st.title), h('p', { class: 'muted' }, 'A full parameter backup is saved first. Changes are verified by reading each value back.'), st.reboot_after ? h('p', { class: 'warn' }, 'This stage needs a flight-controller reboot afterwards.') : null) })
    if (!ok) return
    try {
      const r = await api.post('/api/profile/apply', { stage: st.id }); toast(`stage ${st.id}: ${r.report.filter(x => x.result === 'set').length} set · backup ${r.backup}`, 'ok')
      if (r.reboot_after && await confirmBox({ title: 'Reboot now?', confirm: 'Reboot', body: 'New parameters appear after a reboot; then re-open this page and apply the next stage.' })) { await api.post('/api/cmd/reboot'); toast('rebooting… wait ~10 s') }
    } catch (e) { toast(e.message, 'bad') }
    setTimeout(draw, 500)
  }
  await draw()
}
