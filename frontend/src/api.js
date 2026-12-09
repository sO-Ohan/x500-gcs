async function call(method, path, body) {
  const r = await fetch(path, { method, headers: body ? { 'content-type': 'application/json' } : {}, body: body ? JSON.stringify(body) : undefined })
  const text = await r.text()
  let data; try { data = text ? JSON.parse(text) : null } catch { data = text }
  if (!r.ok) throw new Error((data && data.detail) || r.statusText)
  return data
}
export const api = {
  get: p => call('GET', p), post: (p, b) => call('POST', p, b || {}),
  text: async p => (await fetch(p)).text(),
}
