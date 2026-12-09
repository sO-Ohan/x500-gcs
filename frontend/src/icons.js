// One hand-drawn icon set: 24px grid, 1.7 stroke, round caps. Paths are inline so there is no network dependency.
const P = {
  plug: '<path d="M9 2v6M15 2v6M6 8h12v3a6 6 0 0 1-12 0V8zM12 17v5"/>',
  gauge: '<path d="M4.5 18a8.5 8.5 0 1 1 15 0"/><path d="M12 14l4-5"/><circle cx="12" cy="14" r="1.2"/>',
  steps: '<path d="M10 6h10M10 12h10M10 18h10"/><path d="M3.5 6.5l1.5 1.5 3-3.5M3.5 12.5l1.5 1.5 3-3.5M3.5 18.5l1.5 1.5 3-3.5"/>',
  chip: '<rect x="6" y="6" width="12" height="12" rx="2"/><path d="M9.5 2.5v3.5M14.5 2.5v3.5M9.5 18v3.5M14.5 18v3.5M2.5 9.5H6M2.5 14.5H6M18 9.5h3.5M18 14.5h3.5"/>',
  sliders: '<path d="M4 7h9M19 7h1M4 17h3M13 17h7M4 12h13M21 12h-.01"/><circle cx="16" cy="7" r="2.2"/><circle cx="10" cy="17" r="2.2"/><circle cx="19" cy="12" r="1.4"/>',
  map: '<path d="M9 4L3 6.5v13.5l6-2.5 6 2.5 6-2.5V4l-6 2.5L9 4zM9 4v13.5M15 6.5V20"/>',
  activity: '<path d="M2.5 12h4l3-8 5 16 3-8h4"/>',
  battery: '<rect x="2" y="7" width="17" height="10" rx="2.2"/><path d="M22 10.5v3M6 10.5v3M10 10.5v3"/>',
  gps: '<circle cx="12" cy="12" r="3.2"/><circle cx="12" cy="12" r="8"/><path d="M12 1.5v3M12 19.5v3M1.5 12h3M19.5 12h3"/>',
  shield: '<path d="M12 3l8 3v6c0 4.6-3.3 8-8 9.2C7.300 20 4 16.600 4 12V6l8-3z"/>',
  shieldok: '<path d="M12 3l8 3v6c0 4.6-3.3 8-8 9.2C7.300 20 4 16.600 4 12V6l8-3z"/><path d="M8.5 12l2.5 2.5 4.5-5"/>',
  alert: '<path d="M12 3.5l9.500 16.500h-19L12 3.500z"/><path d="M12 10v4.500M12 17.200v.01"/>',
  check: '<path d="M4.5 12.500l5 5L19.500 7"/>',
  play: '<path d="M7 4.500l12 7.500-12 7.500V4.500z"/>',
  pause: '<path d="M8 5v14M16 5v14"/>',
  rotate: '<path d="M20 12a8 8 0 1 1-2.800-6.100M20 4v5h-5"/>',
  zap: '<path d="M13 2.500L4.500 13.500H11l-1 8 8.500-11H12l1-8z"/>',
  home: '<path d="M3 11.500L12 4l9 7.500M5.500 10v10h13V10"/>',
  layers: '<path d="M12 3l9 5-9 5-9-5 9-5zM3 12.500l9 5 9-5M3 16.500l9 5 9-5"/>',
  x: '<path d="M6 6l12 12M18 6L6 18"/>',
  radar: '<circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="4.500"/><path d="M12 12l6.500-6.500"/>',
  lock: '<rect x="5" y="11" width="14" height="10" rx="2.200"/><path d="M8 11V7.500a4 4 0 0 1 8 0V11"/>',
  signal: '<path d="M4 19v-3M9 19v-7M14 19V9M19 19V4.500"/>',
  motor: '<circle cx="12" cy="12" r="3.200"/><path d="M12 8.800V3M12 21v-5.800M8.800 12H3M21 12h-5.800"/>',
  wrench: '<path d="M14.500 6.500a4 4 0 0 0 4.800 4.800l-9.600 9.600a2.300 2.300 0 0 1-3.300-3.300l9.600-9.600a4 4 0 0 0-1.500-1.500z" transform="rotate(-12 12 12)"/>',
  arrow: '<path d="M5 12h14M13 6l6 6-6 6"/>',
  down: '<path d="M12 4v15M6 13l6 6 6-6"/>',
  trash: '<path d="M4 7h16M9 7V4h6v3M6.500 7l1 13h9l1-13M10 11v6M14 11v6"/>',
  upload: '<path d="M12 16V4M6 10l6-6 6 6M4 20h16"/>',
  pin: '<path d="M12 21s7-6.200 7-12a7 7 0 1 0-14 0c0 5.800 7 12 7 12z"/><circle cx="12" cy="9" r="2.500"/>',
  list: '<path d="M8 6h13M8 12h13M8 18h13M3.500 6h.01M3.500 12h.01M3.500 18h.01"/>',
  bolt: '<path d="M13 2.500L4.500 13.500H11l-1 8 8.500-11H12l1-8z"/>',
  clock: '<circle cx="12" cy="12" r="9"/><path d="M12 7v5l3 2"/>',
  cube: '<path d="M12 3l8 4.500v9L12 21l-8-4.500v-9L12 3zM12 12l8-4.500M12 12v9M12 12L4 7.500"/>',
  rig: '<circle cx="12" cy="5" r="2.200"/><path d="M12 7.200V14M12 14l-6 7M12 14l6 7M12 14v7"/>',
  eye: '<path d="M2 12s3.500-7 10-7 10 7 10 7-3.500 7-10 7S2 12 2 12z"/><circle cx="12" cy="12" r="3"/>',
}
export const icon = (name, cls = '') => {
  const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg')
  s.setAttribute('viewBox', '0 0 24 24'); s.setAttribute('class', 'icon ' + cls); s.setAttribute('aria-hidden', 'true')
  s.innerHTML = P[name] || ''
  return s
}
