// Glove v9e live viewer. Every link mesh is stored in the CAD pose, in the glove's own frame (mm).
// A joint turns its child link about a fixed axis (point p, unit u, in that frame) by (q - q0) * ratio,
// where q is the orca_core angle from the glove and q0 the angle the CAD is drawn in. Chains multiply
// parent-first, so each link's matrix is parent matrix * rotation about the CAD-pose axis.
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const JOINT_ORDER = ['thumb_cmc', 'thumb_abd', 'thumb_mcp', 'thumb_dip',
  'index_abd', 'index_mcp', 'index_pip', 'middle_abd', 'middle_mcp', 'middle_pip',
  'ring_abd', 'ring_mcp', 'ring_pip', 'pinky_abd', 'pinky_mcp', 'pinky_pip'];
const FORCES = ['thumb', 'index', 'middle', 'ring', 'pinky'];

const model = await (await fetch('model/model.json')).json();
const ROM = model.orca_roms;
const Q0 = {};                       // CAD pose, orca_core degrees
for (const j of model.glove.joints) Q0[j.joint] = j.q0;

// ---- scene ----
const view = document.getElementById('view');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
view.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xeef0f3);
const camera = new THREE.PerspectiveCamera(35, 1, 1, 5000);
camera.up.set(0, 0, 1);              // glove frame: +y toward the fingertips, +z out of the back of the hand
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(-5, 185, 45);
scene.add(new THREE.HemisphereLight(0xffffff, 0x8890a0, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.8); sun.position.set(150, -100, 300); scene.add(sun);
const fill = new THREE.DirectionalLight(0xffffff, 0.7); fill.position.set(-200, 300, -150); scene.add(fill);

let viewDist = 520;
function setView(dir, up) {
  const d = new THREE.Vector3(...dir).normalize().multiplyScalar(viewDist);
  camera.position.copy(controls.target).add(d); camera.up.set(...up); controls.update();
}
const views = { iso: [[-0.3, -0.75, 0.7], [0, 0, 1]], back: [[0.1, -0.3, 1], [0, 1, 0]],
                side: [[-1, -0.15, 0.1], [0, 0, 1]], palm: [[0.1, -0.3, -1], [0, 1, 0]] };
setView(...views.iso);
document.getElementById('viewIso').onclick = () => setView(...views.iso);
document.getElementById('viewBack').onclick = () => setView(...views.back);
document.getElementById('viewSide').onclick = () => setView(...views.side);
document.getElementById('viewPalm').onclick = () => setView(...views.palm);

function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix();
}
window.addEventListener('resize', resize); resize();

// ---- models ----
const loader = new GLTFLoader();
async function loadLinks(url, material) {
  const gltf = await loader.loadAsync(url);
  const links = {};
  gltf.scene.traverse(o => {
    if (!o.isMesh) return;
    if (!o.geometry.attributes.normal) o.geometry.computeVertexNormals();
    o.material = material(o.material);
    o.matrixAutoUpdate = false;
    links[o.name] = o;
  });
  const group = new THREE.Group();
  for (const m of Object.values(links)) { m.removeFromParent(); m.matrix.identity(); group.add(m); }
  scene.add(group);
  return { group, links };
}
const glove = await loadLinks('model/glove.glb', () => new THREE.MeshStandardMaterial({
  vertexColors: true, roughness: 0.55, metalness: 0.05, side: THREE.DoubleSide }));
// one material for all ORCA links, switched between solid (next to the glove) and ghost (on top of it)
const orcaMat = new THREE.MeshStandardMaterial({ color: 0xf0a060, roughness: 0.6, side: THREE.DoubleSide });
const orca = await loadLinks('model/orca.glb', () => orcaMat);
const ORCA_SIDE_OFFSET = 175;        // mm toward the glove's pinky side, clear of both thumbs
const cameraMesh = glove.links.camera;
if (cameraMesh) cameraMesh.visible = false;
// GLTF node names can lose characters such as ':'; match by the name the exporter kept.
const byName = (links, n) => links[n] || links[n.replace(/:/g, '')] || links[n.replace(/:/g, '_')];

function makeChain(def, links) {
  return def.joints.map(j => ({
    ...j,
    childMesh: byName(links, j.child),
    p: new THREE.Vector3(...j.p), u: new THREE.Vector3(...j.u).normalize(),
  }));
}
const chains = [
  { chain: makeChain(model.glove, glove.links), links: glove.links, root: 'palm' },
  { chain: makeChain(model.orca, orca.links), links: orca.links, root: 'orca:right_carpals' },
];

const tmpR = new THREE.Matrix4(), tmpT = new THREE.Matrix4(), tmpTi = new THREE.Matrix4();
function applyPose(q) {
  for (const { chain } of chains) {
    const world = {};
    for (const j of chain) {
      const parent = world[j.parent] || new THREE.Matrix4();
      // ORCA ghost meshes are stored at orca q = 0, the glove at its CAD pose (q0)
      const base = j.child.startsWith('orca:') ? 0 : Q0[j.joint];
      const a = THREE.MathUtils.degToRad(((q[j.joint] ?? Q0[j.joint]) - base) * j.ratio);
      tmpT.makeTranslation(j.p.x, j.p.y, j.p.z); tmpTi.makeTranslation(-j.p.x, -j.p.y, -j.p.z);
      tmpR.makeRotationAxis(j.u, a);
      const m = parent.clone().multiply(tmpT).multiply(tmpR).multiply(tmpTi);
      world[j.child] = m;
      if (j.childMesh) j.childMesh.matrix.copy(m);
    }
  }
}

// ---- panel ----
const jointRows = {}, forceRows = {};
const jdiv = document.getElementById('joints');
for (const n of JOINT_ORDER) {
  const [lo, hi] = ROM[n];
  const row = document.createElement('div'); row.className = 'row na';
  row.innerHTML = `<span>${n}</span><span class="bar"><span class="zero" style="left:${100 * (0 - lo) / (hi - lo)}%"></span><span class="dot"></span></span><span class="val">–</span>`;
  const slider = document.createElement('input');
  Object.assign(slider, { type: 'range', min: lo, max: hi, step: 0.1, value: Q0[n] });
  slider.style.display = 'none';
  slider.oninput = () => { manualQ[n] = +slider.value; };
  jdiv.appendChild(row); jdiv.appendChild(slider);
  jointRows[n] = { row, dot: row.querySelector('.dot'), val: row.querySelector('.val'), slider, lo, hi };
}
const fdiv = document.getElementById('forces');
for (const n of FORCES) {
  const row = document.createElement('div'); row.className = 'row na';
  row.innerHTML = `<span>${n}</span><span class="bar"><div class="fbar" style="width:0%"></div></span><span class="val">–</span>`;
  fdiv.appendChild(row);
  forceRows[n] = { row, bar: row.querySelector('.fbar'), val: row.querySelector('.val') };
}

const manualQ = { ...Q0 };
let liveQ = {}, liveF = {};
const manualBox = document.getElementById('manual');
manualBox.onchange = () => {
  for (const r of Object.values(jointRows)) r.slider.style.display = manualBox.checked ? '' : 'none';
};
document.getElementById('showGlove').onchange = e => { glove.group.visible = e.target.checked; };
document.getElementById('showCamera').onchange = e => { if (cameraMesh) cameraMesh.visible = e.target.checked; };
function setOrcaMode(mode) {
  orca.group.visible = mode !== 'off';
  const side = mode === 'side';
  orca.group.position.x = side ? ORCA_SIDE_OFFSET : 0;
  Object.assign(orcaMat, side ? { transparent: false, opacity: 1, depthWrite: true }
                              : { transparent: true, opacity: 0.35, depthWrite: false });
  orcaMat.color.set(side ? 0xf0a060 : 0xff8a3d);
  orcaMat.needsUpdate = true;
  controls.target.set(side ? ORCA_SIDE_OFFSET / 2 - 5 : -5, 185, side ? 30 : 45);
  viewDist = side ? 700 : 520;
  setView(...views.iso);
}
const orcaModeEl = document.getElementById('orcaMode');
orcaModeEl.onchange = () => setOrcaMode(orcaModeEl.value);
setOrcaMode(orcaModeEl.value);
document.getElementById('resetPose').onclick = () => {
  Object.assign(manualQ, Q0);
  for (const [n, r] of Object.entries(jointRows)) r.slider.value = Q0[n];
};

function updatePanel(q, avail) {
  for (const [n, r] of Object.entries(jointRows)) {
    const has = avail.has(n), v = q[n] ?? Q0[n];
    r.row.classList.toggle('na', !has);
    r.dot.style.left = `${100 * Math.min(1, Math.max(0, (v - r.lo) / (r.hi - r.lo)))}%`;
    r.val.textContent = has ? v.toFixed(1) : '–';
  }
  for (const [n, r] of Object.entries(forceRows)) {
    const v = liveF[n];
    r.row.classList.toggle('na', v === undefined);
    r.bar.style.width = `${Math.min(100, (v || 0) / 10)}%`;    // full bar at 1000 counts
    r.val.textContent = v === undefined ? '–' : v.toFixed(0);
  }
}

// ---- live data ----
const statusEl = document.getElementById('status');
function setStatus(text, cls) { statusEl.textContent = text; statusEl.className = cls || ''; }
setStatus('waiting for hand_live.py…');
let lastMsg = 0, rate = 0, count = 0, rateT = performance.now();
const es = new EventSource('stream');
es.onmessage = ev => {
  const s = JSON.parse(ev.data);
  liveQ = s.joints || {}; liveF = s.forces || {};
  lastMsg = performance.now(); count++;
  const cls = s.status === 'live' ? 'live' : s.status === 'demo' ? 'demo' : /error|disconnected/.test(s.status) ? 'err' : '';
  const txt = s.status === 'live' ? `live from the glove on ${s.port}` : s.status === 'demo' ? 'demo motion (no glove)' : s.status;
  setStatus(`${txt}${rate ? ` · ${rate.toFixed(0)} Hz` : ''}${s.note ? ' · ' + s.note : ''}`, cls);
};
es.onerror = () => setStatus('no connection to hand_live.py (is it running?)', 'err');

function frame() {
  const now = performance.now();
  if (now - rateT > 1000) { rate = count * 1000 / (now - rateT); count = 0; rateT = now; }
  const q = manualBox.checked ? manualQ : liveQ;
  const avail = new Set(manualBox.checked ? JOINT_ORDER : Object.keys(liveQ));
  applyPose(q);
  updatePanel(q, avail);
  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}
applyPose({});
frame();
