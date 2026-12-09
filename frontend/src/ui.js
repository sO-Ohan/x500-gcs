export function h(tag, attrs, ...kids) {
  const el = document.createElement(tag)
  if (attrs) for (const [k, v] of Object.entries(attrs)) {
    if (v === undefined || v === null || v === false) continue
    if (k === 'class') el.className = v
    else if (k === 'html') el.innerHTML = v
    else if (k.startsWith('on')) el.addEventListener(k.slice(2).toLowerCase(), v)
    else if (k === 'style' && typeof v === 'object') Object.assign(el.style, v)
    else el.setAttribute(k, v === true ? '' : v)
  }
  for (const k of kids.flat(Infinity)) if (k !== null && k !== undefined && k !== false) el.append(k.nodeType ? k : document.createTextNode(String(k)))
  return el
}
export const $ = (sel, root = document) => root.querySelector(sel)

export function toast(msg, kind = 'info', ms = 4200) {
  let box = $('#toasts'); if (!box) { box = h('div', { id: 'toasts' }); document.body.append(box) }
  const t = h('div', { class: 'toast ' + kind }, msg); box.append(t)
  setTimeout(() => { t.classList.add('out'); setTimeout(() => t.remove(), 300) }, ms)
}

/** Modal with arbitrary body; resolves true/false. `typed` = text the user must type to enable confirm. */
export function confirmBox({ title, body, confirm = 'Confirm', danger = false, typed = null, checks = [] }) {
  return new Promise(res => {
    const done = v => { back.remove(); res(v) }
    const ok = h('button', { class: 'btn ' + (danger ? 'danger' : 'primary'), disabled: true, onclick: () => done(true) }, confirm)
    const state = { typed: !typed, checks: checks.map(() => false) }
    const upd = () => { ok.disabled = !(state.typed && state.checks.every(Boolean)) }
    const inp = typed && h('input', { class: 'input', placeholder: `type ${typed}`, oninput: e => { state.typed = e.target.value.trim().toUpperCase() === typed.toUpperCase(); upd() } })
    const chk = checks.map((c, i) => h('label', { class: 'check' }, h('input', { type: 'checkbox', onchange: e => { state.checks[i] = e.target.checked; upd() } }), c))
    const back = h('div', { class: 'modal-back', onclick: e => { if (e.target === back) done(false) } },
      h('div', { class: 'modal' + (danger ? ' danger' : '') }, h('h3', null, title), h('div', { class: 'modal-body' }, body), chk, inp,
        h('div', { class: 'row end' }, h('button', { class: 'btn', onclick: () => done(false) }, 'Cancel'), ok)))
    document.body.append(back); upd(); inp && inp.focus()
  })
}

/** Artificial horizon on a canvas. */
export function drawAttitude(canvas, roll = 0, pitch = 0) {
  const g = canvas.getContext('2d'), W = canvas.width, H = canvas.height, c = W / 2
  g.clearRect(0, 0, W, H); g.save()
  g.beginPath(); g.arc(c, H / 2, c - 2, 0, Math.PI * 2); g.clip()
  g.translate(c, H / 2); g.rotate(-roll * Math.PI / 180)
  const py = pitch * (H / 60)
  g.fillStyle = '#86b0d3'; g.fillRect(-W, -H * 2 + py, W * 2, H * 2)
  g.fillStyle = '#b39a78'; g.fillRect(-W, py, W * 2, H * 2)
  g.strokeStyle = 'rgba(255,255,255,.9)'; g.lineWidth = 2; g.beginPath(); g.moveTo(-W, py); g.lineTo(W, py); g.stroke()
  g.font = '11px system-ui'; g.fillStyle = '#fff'; g.textAlign = 'center'
  for (let p = -30; p <= 30; p += 10) {
    if (!p) continue
    const y = py - p * (H / 60), w = p % 20 ? 14 : 26
    g.beginPath(); g.moveTo(-w, y); g.lineTo(w, y); g.stroke(); g.fillText(Math.abs(p), w + 14, y + 4)
  }
  g.restore()
  g.strokeStyle = 'rgba(31,43,58,.55)'; g.lineWidth = 3; g.beginPath(); g.arc(c, H / 2, c - 2, 0, Math.PI * 2); g.stroke()
  g.strokeStyle = '#2b3a4d'; g.lineWidth = 3
  g.beginPath(); g.moveTo(c - 44, H / 2); g.lineTo(c - 14, H / 2); g.lineTo(c - 14, H / 2 + 8); g.moveTo(c + 44, H / 2); g.lineTo(c + 14, H / 2); g.lineTo(c + 14, H / 2 + 8); g.stroke()
  g.beginPath(); g.arc(c, H / 2, 3, 0, Math.PI * 2); g.fillStyle = '#2b3a4d'; g.fill()
}

export function bar(value, min, max, { color = 'var(--accent)', warnBelow = null } = {}) {
  const pct = Math.max(0, Math.min(100, ((value - min) / (max - min)) * 100))
  return h('div', { class: 'bar' }, h('i', { style: { transform: `scaleX(${pct / 100})`, background: warnBelow !== null && value < warnBelow ? 'var(--bad)' : color } }))
}
export const chip = (text, kind = '') => h('span', { class: 'chip ' + kind }, text)

/** A strip: label left, value right, optional sub line / meter. kind: ok | warn | bad | info | '' */
export function strip(label, value, { kind = '', sub = null, meter = null, big = false } = {}) {
  return h('div', { class: `strip ${kind} ${big ? 'big' : ''}` }, h('span', { class: 'k' }, label), h('span', { class: 'v' }, value), sub ? h('span', { class: 'sub' }, sub) : null, meter)
}
