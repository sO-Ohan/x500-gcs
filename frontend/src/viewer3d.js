// Live 3D model of THIS airframe: CAD frame (Holybro X500 V1) + procedural T-Motor V3115 motors,
// 3-blade 10.5" props, Pixhawk 6C, M9N GPS, MTF-01P, 6S pack, AT75A ESCs.
// Viewer axes: Y up, forward = -Z, right = +X (ArduPilot NED attitude is converted in setAttitude()).
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'

const M = 0.1765                                       // motor axis offset (m), 500 mm wheelbase
export const MOTORS = [                                // ArduPilot quad-X numbering = MAIN OUT n
  { n: 1, pos: 'front-right', dir: 'CCW', x: +M, z: -M },
  { n: 2, pos: 'rear-left',   dir: 'CCW', x: -M, z: +M },
  { n: 3, pos: 'front-left',  dir: 'CW',  x: -M, z: -M },
  { n: 4, pos: 'rear-right',  dir: 'CW',  x: +M, z: +M },
]
export const COL = { ccw: 0x4f93c4, cw: 0xd49a33, ok: 0x4f9a71, bad: 0xc25b5b }

// body-frame rotation quaternions (NED euler, degrees) used by the calibration guides
export const POSES = {
  level: [0, 0, 0], left: [-90, 0, 0], right: [90, 0, 0], nosedown: [0, -90, 0], noseup: [0, 90, 0], back: [180, 0, 0],
}

function nedQuat(rollDeg, pitchDeg, yawDeg) {
  const d = Math.PI / 180
  const qn = new THREE.Quaternion().setFromEuler(new THREE.Euler(rollDeg * d, pitchDeg * d, yawDeg * d, 'ZYX'))
  // NED (n,e,d) -> viewer (x=e, y=-d, z=-n): proper rotation, so the quaternion vector part maps directly
  return new THREE.Quaternion(qn.y, -qn.z, -qn.x, qn.w)
}

function label(text, { color = '#1f2b3a', bg = 'rgba(241,245,249,.94)', size = 64, w = 256, border = '#8fa3b8' } = {}) {
  const c = document.createElement('canvas'); c.width = w; c.height = 96
  const g = c.getContext('2d')
  g.font = `600 ${size * 0.5}px system-ui, sans-serif`
  const tw = Math.min(w - 8, g.measureText(text).width + 36)
  g.fillStyle = bg; g.strokeStyle = border; g.lineWidth = 5
  const x = (w - tw) / 2, r = 22
  g.beginPath(); g.roundRect(x, 14, tw, 68, r); g.fill(); g.stroke()
  g.fillStyle = color; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(text, w / 2, 49)
  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }))
  s.scale.set(w / 1700, 96 / 1700, 1); s.renderOrder = 10
  return s
}

function propGeometry(radius, hubR) {
  // one blade: simple tapered, slightly swept outline, extruded 2 mm, pitched 18 deg about its span axis
  const L = radius - hubR, sh = new THREE.Shape()
  sh.moveTo(0, -0.0045); sh.bezierCurveTo(L * 0.25, -0.0075, L * 0.6, -0.011, L * 0.9, -0.0075)
  sh.quadraticCurveTo(L * 1.0, -0.002, L, 0.0035); sh.bezierCurveTo(L * 0.6, 0.012, L * 0.25, 0.010, 0, 0.0075); sh.closePath()
  const g = new THREE.ExtrudeGeometry(sh, { depth: 0.0018, bevelEnabled: false })
  g.rotateX(Math.PI / 2)                               // shape plane -> XZ
  g.translate(hubR, 0, 0)
  const pos = g.attributes.position
  for (let i = 0; i < pos.count; i++) {                // twist: pitch angle drops from 30 deg (root) to 12 deg (tip)
    const t = (pos.getX(i) - hubR) / L, a = THREE.MathUtils.degToRad(30 - 18 * t)
    const z = pos.getZ(i), y = pos.getY(i)
    pos.setY(i, y * Math.cos(a) - z * Math.sin(a)); pos.setZ(i, y * Math.sin(a) + z * Math.cos(a))
  }
  g.computeVertexNormals()
  return g
}

export async function createViewer(container, opts = {}) {
  const w0 = container.clientWidth || 600, h0 = container.clientHeight || 400
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true })
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2)); renderer.setSize(w0, h0)
  renderer.outputColorSpace = THREE.SRGBColorSpace
  container.appendChild(renderer.domElement)
  const scene = new THREE.Scene()
  const camera = new THREE.PerspectiveCamera(38, w0 / h0, 0.01, 20)
  camera.position.set(0.7, 0.5, 0.95)
  const controls = new OrbitControls(camera, renderer.domElement)
  controls.enableDamping = true; controls.target.set(0, -0.1, 0); controls.minDistance = 0.4; controls.maxDistance = 3
  scene.add(new THREE.HemisphereLight(0xeef4fb, 0x6a7c92, 1.55))
  const sun = new THREE.DirectionalLight(0xfff6ea, 2.0); sun.position.set(0.8, 1.6, 0.9); scene.add(sun)
  const rim = new THREE.DirectionalLight(0xdfe9f5, 0.9); rim.position.set(-1, 0.5, -1); scene.add(rim)
  const grid = new THREE.GridHelper(2, 20, 0xa9b9cc, 0x8497ae); grid.position.y = -0.26; grid.material.transparent = true; grid.material.opacity = 0.45; scene.add(grid)

  const pivot = new THREE.Group(); scene.add(pivot)      // attitude is applied here (rotates about the rig ball head when a rig is shown)
  const root = new THREE.Group(); pivot.add(root)
  const body = new THREE.Group(); root.add(body)
  const parts = {}                                      // name -> Object3D (for highlight)
  const mat = (c, o = {}) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.55, metalness: 0.2, ...o })


  // ---- tuning rig: tripod leg + ball head the drone pivots on
  const rigG = new THREE.Group(); rigG.visible = false; scene.add(rigG)
  const rigMat = new THREE.MeshStandardMaterial({ color: 0x27303b, roughness: 0.5, metalness: 0.4 })
  // A-frame: two legs joined by a horizontal rod, ball socket in the middle of the rod
  const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, 1, 20), rigMat); rod.rotation.z = Math.PI / 2; rigG.add(rod)
  const ball = new THREE.Mesh(new THREE.SphereGeometry(0.026, 24, 16), new THREE.MeshStandardMaterial({ color: 0x8794a3, roughness: 0.3, metalness: 0.7 })); rigG.add(ball)
  const socket = new THREE.Mesh(new THREE.CylinderGeometry(0.034, 0.024, 0.03, 24), rigMat); rigG.add(socket)
  const legs = [-1, 1].map(() => { const l = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.011, 1, 14), rigMat); rigG.add(l); return l })
  const feet = [-1, 1].map(() => { const f = new THREE.Mesh(new THREE.SphereGeometry(0.016, 14, 10), rigMat); rigG.add(f); return f })
  const limit = new THREE.Mesh(new THREE.ConeGeometry(1, 1, 48, 1, true), new THREE.MeshBasicMaterial({ color: 0xd8a02a, transparent: true, opacity: 0.16, side: THREE.DoubleSide, depthWrite: false })); limit.rotation.x = Math.PI; rigG.add(limit)
  const limitRing = new THREE.Mesh(new THREE.TorusGeometry(1, 0.003, 8, 64), new THREE.MeshBasicMaterial({ color: 0xd8a02a })); limitRing.rotation.x = Math.PI / 2; rigG.add(limitRing)

  // ---- CAD frame
  try {
    const buf = await (await fetch('/models/x500_frame.bin')).arrayBuffer()
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(buf), 3))
    geo.computeVertexNormals()
    const frame = new THREE.Mesh(geo, mat(0x3b4757, { roughness: 0.55, metalness: 0.25 }))
    body.add(frame); parts.frame = frame
  } catch (e) { console.warn('frame model failed', e) }

  // ---- forward marker
  const fwd = new THREE.Mesh(new THREE.ConeGeometry(0.012, 0.045, 16), mat(0x3ddc84, { emissive: 0x145a35 }))
  fwd.rotation.x = -Math.PI / 2; fwd.position.set(0, 0.03, -0.14); body.add(fwd)

  // ---- motors + props + direction rings
  const props = [], motorMeshes = [], rings = [], numberSprites = []
  const hubR = 0.014, R = 0.1334
  const blade = propGeometry(R, hubR)
  for (const m of MOTORS) {
    const g = new THREE.Group(); g.position.set(m.x, 0.022, m.z); body.add(g)
    const col = m.dir === 'CCW' ? COL.ccw : COL.cw
    const stator = new THREE.Mesh(new THREE.CylinderGeometry(0.0155, 0.0155, 0.012, 32), mat(0x161b22, { metalness: 0.7 }))
    stator.position.y = 0.006
    const bell = new THREE.Mesh(new THREE.CylinderGeometry(0.0186, 0.0186, 0.034, 40), mat(0x232a33, { metalness: 0.8, roughness: 0.35 }))
    bell.position.y = 0.029
    const ringAcc = new THREE.Mesh(new THREE.TorusGeometry(0.0186, 0.0014, 8, 40), mat(col, { emissive: col, emissiveIntensity: 0.5 }))
    ringAcc.rotation.x = Math.PI / 2; ringAcc.position.y = 0.043
    const top = new THREE.Mesh(new THREE.CylinderGeometry(0.0186, 0.0186, 0.002, 40), mat(0x0e1218, { metalness: 0.7 }))
    top.position.y = 0.047
    g.add(stator, bell, ringAcc, top)
    const spin = new THREE.Group(); spin.position.y = 0.052; g.add(spin)
    const mirror = m.dir === 'CW' ? -1 : 1               // CW props are mirror images of CCW props
    for (let b = 0; b < 3; b++) {
      const mesh = new THREE.Mesh(blade, mat(0x22272e, { roughness: 0.4, metalness: 0.05, transparent: true, opacity: 0.93, side: THREE.DoubleSide }))
      mesh.rotation.y = b * 2 * Math.PI / 3; mesh.scale.z = mirror; spin.add(mesh)
    }
    spin.add(new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.013, 0.01, 24), mat(0x9aa6b4, { metalness: 0.9, roughness: 0.25 })))
    const nose = new THREE.Mesh(new THREE.ConeGeometry(0.007, 0.012, 16), mat(0xd23a3a)); nose.position.set(0, 0.011, 0); spin.add(nose)
    props.push({ spin, dir: m.dir === 'CW' ? -1 : 1 })  // visual: CCW seen from above = +Y rotation
    motorMeshes.push(bell)
    parts['motor' + m.n] = g
    // rotation arrow ring
    const arc = new THREE.Group(); arc.position.y = 0.075; g.add(arc)
    const torus = new THREE.Mesh(new THREE.TorusGeometry(0.152, 0.0016, 8, 64, Math.PI * 1.55), mat(col, { emissive: col, emissiveIntensity: 0.9 }))
    torus.rotation.x = Math.PI / 2
    const head = new THREE.Mesh(new THREE.ConeGeometry(0.008, 0.02, 12), mat(col, { emissive: col, emissiveIntensity: 0.9 }))
    const endA = Math.PI * 1.55
    head.position.set(0.152 * Math.cos(endA), 0, -0.152 * Math.sin(endA))
    // tangent direction at the arc end (torus is rotated into XZ plane)
    const tan = new THREE.Vector3(-Math.sin(endA), 0, -Math.cos(endA)).normalize()
    head.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), tan)
    arc.add(torus, head)
    if (m.dir === 'CW') arc.scale.x = -1                 // mirrored arc
    rings.push(arc)
    const sp = label(String(m.n), { size: 90, w: 128, border: '#' + col.toString(16).padStart(6, '0') })
    sp.position.set(m.x * 1.0, 0.16, m.z * 1.0); body.add(sp); numberSprites.push(sp)
  }

  // ---- electronics
  const add = (name, mesh, pos, rot) => { mesh.position.set(...pos); if (rot) mesh.rotation.set(...rot); body.add(mesh); parts[name] = mesh; return mesh }
  add('fc', new THREE.Mesh(new THREE.BoxGeometry(0.0485, 0.0158, 0.085), mat(0x1b2733, { metalness: 0.3 })), [0, 0.0335, 0.0])
  const fcLabel = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.0008, 0.05), mat(0xff7a1a, { emissive: 0x7a3000 })); fcLabel.position.set(0, 0.0087, 0); parts.fc.add(fcLabel)
  const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.003, 0.003, 0.075, 12), mat(0x111418)); mast.position.set(0, 0.062, 0.095); body.add(mast)
  const gps = new THREE.Group(); gps.position.set(0, 0.105, 0.095); body.add(gps); parts.gps = gps
  gps.add(new THREE.Mesh(new THREE.CylinderGeometry(0.0165, 0.0165, 0.011, 32), mat(0x1c2630, { roughness: 0.3 })))
  const gpsTop = new THREE.Mesh(new THREE.CylinderGeometry(0.0155, 0.0155, 0.002, 32), mat(0xe8eef5)); gpsTop.position.y = 0.0065; gps.add(gpsTop)
  const gArrow = new THREE.Mesh(new THREE.ConeGeometry(0.006, 0.012, 3), mat(0x3ddc84)); gArrow.rotation.x = -Math.PI / 2; gArrow.position.set(0, 0.0078, -0.004); gps.add(gArrow)
  add('flow', new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.005, 0.016), mat(0x0f5c2e, { emissive: 0x04200f })), [0, -0.0045, -0.05])
  add('battery', new THREE.Mesh(new THREE.BoxGeometry(0.045, 0.036, 0.135), mat(0x1d2b52, { roughness: 0.4 })), [0, -0.072, 0.0])
  const battLabel = new THREE.Mesh(new THREE.BoxGeometry(0.046, 0.012, 0.06), mat(0xe9c21a)); battLabel.position.set(0, 0, 0); parts.battery.add(battLabel)
  for (const m of MOTORS) {                              // AT75A ESC on each arm, ~half way out
    const ang = Math.atan2(m.x, m.z)                     // arm direction in XZ
    const esc = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.012, 0.068), mat(0x101418, { roughness: 0.7 }))
    const f = 0.52; esc.position.set(m.x * f, 0.034, m.z * f); esc.rotation.y = ang
    const stripe = new THREE.Mesh(new THREE.BoxGeometry(0.027, 0.002, 0.03), mat(0xd23a3a)); stripe.position.y = 0.007; esc.add(stripe)
    body.add(esc); parts['esc' + m.n] = esc
  }
  add('telem', new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.006, 0.05), mat(0x232a33)), [0.045, 0.0345, 0.03])

  // ---- component labels
  const compLabels = []
  for (const [key, text, y] of [['fc', 'Pixhawk 6C', 0.07], ['gps', 'M9N GPS', 0.06], ['flow', 'MTF-01P flow+range', -0.05], ['battery', '6S battery', -0.06], ['esc1', 'AT75A ESC', 0.06], ['telem', 'SiK 433', 0.06]]) {
    const s = label(text, { w: 300, size: 52, border: '#8fa3b8' }); s.scale.multiplyScalar(0.8)
    const p = new THREE.Vector3(); parts[key].getWorldPosition(p); body.worldToLocal(p); p.y += y
    s.position.copy(p); s.visible = false; body.add(s); compLabels.push(s)
  }


  // ---- guidance helpers: world-space spin arrow and gravity arrow
  const guideTone = new THREE.MeshStandardMaterial({ color: 0x4f9a71, emissive: 0x2f6a4c, emissiveIntensity: 0.6, roughness: 0.4 })
  const spinRing = new THREE.Group(); spinRing.position.y = 0.0; spinRing.visible = false; scene.add(spinRing)
  const arcR = 0.27, arcA = Math.PI * 1.6
  spinRing.add(new THREE.Mesh(new THREE.TorusGeometry(arcR, 0.006, 10, 96, arcA), guideTone).rotateX(Math.PI / 2))
  const sHead = new THREE.Mesh(new THREE.ConeGeometry(0.03, 0.07, 16), guideTone)
  sHead.position.set(arcR * Math.cos(arcA), 0, -arcR * Math.sin(arcA))
  sHead.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(-Math.sin(arcA), 0, -Math.cos(arcA)).normalize())
  spinRing.add(sHead)
  const gravity = new THREE.Group(); gravity.position.set(-0.46, 0.05, 0); gravity.scale.setScalar(0.7); gravity.visible = false; scene.add(gravity)
  gravity.add(new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.22, 12), guideTone))
  const gHead = new THREE.Mesh(new THREE.ConeGeometry(0.035, 0.08, 16), guideTone); gHead.position.y = -0.15; gHead.rotation.x = Math.PI; gravity.add(gHead)
  const gLab = label('gravity', { w: 220, size: 52, border: '#4f9a71' }); gLab.position.set(0, 0.17, 0); gLab.scale.multiplyScalar(0.8); gravity.add(gLab)
  const floorRing = new THREE.Mesh(new THREE.RingGeometry(0.2, 0.215, 64).rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({ color: 0xeef4fb, transparent: true, opacity: 0.5 }))
  floorRing.position.y = -0.255; scene.add(floorRing)
  const script = { steps: null, i: 0, t0: 0, paused: false, onStep: null, tPaused: 0 }
  const yAxis = new THREE.Vector3(0, 1, 0)

  // ---- state
  const state = { pose: null, auto: null, att: new THREE.Quaternion(), spin: [0, 0, 0, 0], hl: new Set(), hlColor: {}, mode: 'live', t0: performance.now() }
  const origMat = new Map()
  function setHighlight(names) {
    for (const [obj, m] of origMat) obj.material = m
    origMat.clear(); state.hl = new Set(names || [])
    for (const n of state.hl) {
      const root = parts[n]; if (!root) continue
      root.traverse(o => { if (o.isMesh) { origMat.set(o, o.material); const c = o.material.clone(); c.emissive = new THREE.Color(0x5a93bf); c.emissiveIntensity = 0.55; o.material = c } })
    }
  }

  const api = {
    scene, camera, controls, parts, MOTORS,
    /** live attitude from ArduPilot, degrees (roll/pitch/yaw NED) */
    setAttitude(r, p, y) { if (state.mode === 'live') state.att.copy(nedQuat(r, p, y)) },
    /** guide the model into a named pose (level/left/right/nosedown/noseup/back) or null for live */
    setPose(name) { state.pose = name ? nedQuat(...POSES[name]) : null; state.mode = name ? 'pose' : 'live' },
    /** slow tumble used to demonstrate the compass-calibration motion */
    setTumble(on) { state.auto = on ? performance.now() : null; state.mode = on ? 'auto' : (state.pose ? 'pose' : 'live') },
    /** 0..1 per motor (visual spin) */
    setMotors(vals) { for (let i = 0; i < 4; i++) state.spin[i] = vals[i] || 0 },
    showDirections(on) { rings.forEach(r => (r.visible = on)); numberSprites.forEach(s => (s.visible = on)) },
    showLabels(on) { compLabels.forEach(s => (s.visible = on)) },
    highlight: setHighlight,
    view(name) {
      const t = { iso: [0.7, 0.5, 0.95], top: [0, 1.15, 0.001], front: [0, 0.1, -1.0], side: [1.0, 0.1, 0], rear: [0, 0.2, 1.0] }[name]
      if (t) { camera.position.set(...t); controls.target.set(0, -0.1, 0) }
    },
    setSpinSpeed(rads) { state.maxSpin = rads },
    /** guided motion: steps = [{pose:[roll,pitch,yaw]|name, spin:bool, secs:n}] ; onStep(i) fires on every change */
    playScript(steps, onStep) { script.steps = steps; script.onStep = onStep; script.paused = false; api.gotoStep(0); state.mode = 'script' },
    gotoStep(i) { if (!script.steps) return; script.i = (i + script.steps.length) % script.steps.length; script.t0 = performance.now(); script.tPaused = 0; if (script.onStep) script.onStep(script.i, script.steps[script.i]) },
    pauseScript(p) { if (p && !script.paused) script.tPaused = performance.now(); if (!p && script.paused) script.t0 += performance.now() - script.tPaused; script.paused = !!p },
    stopScript() { script.steps = null; spinRing.visible = false; gravity.visible = false; state.mode = state.pose ? 'pose' : 'live' },
    showGravity(on) { gravity.visible = !!on },
    /** tripod rig: the drone pivots about a ball head `pivotY` below the frame centre; the cone shows the allowed lean (deg) */
    setRig(on, { pivotY = -0.13, tiltMax = 15 } = {}) {
      rigG.visible = on; pivot.position.y = on ? pivotY : 0; root.position.y = on ? -pivotY : 0
      if (!on) return
      const floor = -0.26, rodLen = 0.5
      rod.scale.y = rodLen; rod.position.set(0, pivotY, 0); ball.position.set(0, pivotY, 0); socket.position.set(0, pivotY - 0.026, 0)
      legs.forEach((l, i) => { const sx = i ? 1 : -1, top = new THREE.Vector3(sx * rodLen / 2, pivotY, 0), bot = new THREE.Vector3(sx * (rodLen / 2 + 0.07), floor, 0), d = bot.clone().sub(top); l.scale.y = d.length(); l.position.copy(top.clone().add(bot).multiplyScalar(0.5)); l.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.clone().normalize()); feet[i].position.copy(bot) })
      const H = 0.42, R = Math.tan(tiltMax * Math.PI / 180) * H
      limit.scale.set(R, H, R); limit.position.set(0, pivotY + H / 2, 0); limitRing.scale.set(R, R, R); limitRing.position.set(0, pivotY + H, 0)
    },
    dispose() { cancelAnimationFrame(raf); ro.disconnect(); renderer.dispose(); renderer.domElement.remove() },
  }
  state.maxSpin = 26
  api.showDirections(opts.directions !== false)
  if (opts.view) api.view(opts.view)

  const ro = new ResizeObserver(() => {
    const w = container.clientWidth, h = container.clientHeight
    if (!w || !h) return
    renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix()
  })
  ro.observe(container)

  let last = performance.now(), raf = 0
  const tmpQ = new THREE.Quaternion()
  function tick(now) {
    raf = requestAnimationFrame(tick)
    const dt = Math.min(0.05, (now - last) / 1000); last = now
    let target = state.att
    if (state.mode === 'pose' && state.pose) target = state.pose
    if (state.mode === 'auto' && state.auto) {                       // figure-8 style tumble through all faces
      const t = (now - state.auto) / 1000
      target = tmpQ.setFromEuler(new THREE.Euler(Math.sin(t * 0.9) * 1.6, Math.sin(t * 0.6 + 1) * 1.3, t * 0.7, 'YXZ'))
    }
    if (state.mode === 'script' && script.steps) {
      const st = script.steps[script.i], el = ((script.paused ? script.tPaused : now) - script.t0) / 1000
      const base = typeof st.pose === 'string' ? nedQuat(...POSES[st.pose]) : nedQuat(...st.pose)
      spinRing.visible = !!st.spin; spinRing.rotation.y = now / 1400
      target = base
      if (st.spin) target = new THREE.Quaternion().setFromAxisAngle(yAxis, (st.loop ? (el / st.secs) % 1 : Math.min(1, el / st.secs)) * Math.PI * 2).multiply(base)
      if (!st.loop && !script.paused && el > st.secs + (st.hold ?? 0.9)) api.gotoStep(script.i + 1)
    }
    pivot.quaternion.slerp(target, 1 - Math.exp(-dt * (state.mode === 'live' ? 22 : state.mode === 'script' ? 3.2 : 5)))
    for (let i = 0; i < 4; i++) props[i].spin.rotation.y += props[i].dir * state.spin[i] * state.maxSpin * dt
    if (state.hl.size) { const k = 0.3 + 0.3 * Math.sin(now / 320); for (const o of origMat.keys()) o.material.emissiveIntensity = k }
    controls.update(); renderer.render(scene, camera)
  }
  raf = requestAnimationFrame(tick)
  return api
}
