// WeldBot 디지털 트윈 UI — three.js(z-up) + WebSocket 상태 스트림 + REST.
// 같은 MuJoCo 모델의 메시/바디 포즈를 서버가 그대로 내려주므로 시뮬과 화면이 1:1 로 일치한다.
import * as THREE from 'three';
import { OrbitControls } from '/static/vendor/OrbitControls.js';

const $ = (s) => document.querySelector(s);
const api = async (path, opt = {}) => {
  const r = await fetch(path, { headers: { 'Content-Type': 'application/json' }, ...opt });
  const t = await r.text();
  let js; try { js = JSON.parse(t); } catch { js = { detail: t }; }
  if (!r.ok) throw new Error(js.detail || r.statusText);
  return js;
};
const post = (path, body) => api(path, { method: 'POST', body: JSON.stringify(body || {}) });

// ------------------------------------------------------------------ three.js 기본
const host = $('#three');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
host.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0d1014);
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);
const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20);
camera.up.set(0, 0, 1);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
const VIEWS = {
  // 필릿 수직판이 로봇을 마주 보므로 비드는 로봇 쪽(-x)에 쌓인다 → 로봇 쪽 사선에서 본다
  iso: [[0.02, -0.62, 0.42], [0.2, 0, 0.05]],
  top: [[0.27, 0.0001, 0.75], [0.27, 0, 0]],
  side: [[0.22, -0.75, 0.15], [0.2, 0, 0.08]],
  close: [[0.17, -0.2, 0.11], [0.27, 0.0, 0.01]],
};
function setView(k) { const [p, t] = VIEWS[k]; camera.position.set(...p); controls.target.set(...t); controls.update(); }
setView('iso');
document.querySelectorAll('[data-view]').forEach((b) => (b.onclick = () => setView(b.dataset.view)));

scene.add(new THREE.HemisphereLight(0xffffff, 0x334455, 0.9));
const sun = new THREE.DirectionalLight(0xffffff, 1.4);
sun.position.set(0.6, -0.8, 1.4); sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -0.6, right: 0.8, top: 0.6, bottom: -0.6, near: 0.1, far: 4 });
scene.add(sun);

function resize() {
  const w = host.clientWidth, h = host.clientHeight;
  renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(host);

// ------------------------------------------------------------------ 모델 빌드
const b64 = (s, T) => { const bin = atob(s); const u = new Uint8Array(bin.length); for (let i = 0; i < bin.length; i++) u[i] = bin.charCodeAt(i); return new T(u.buffer); };
const qwxyz = (q) => new THREE.Quaternion(q[1], q[2], q[3], q[0]);
let robots = {};      // name -> {group, bodies[]}
let wpGroup = null, seamGroup = null, pathLine = null;
let model = null;

function geomMesh(g, mat) {
  let geo;
  if (g.type === 'mesh') {
    geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(b64(g.v, Float32Array), 3));
    geo.setIndex(new THREE.BufferAttribute(b64(g.f, Uint32Array), 1));
    geo.computeVertexNormals();
  } else if (g.type === 'capsule') {
    geo = new THREE.CapsuleGeometry(g.size[0], g.size[1] * 2, 6, 12); geo.rotateX(Math.PI / 2);
  } else if (g.type === 'cylinder') {
    geo = new THREE.CylinderGeometry(g.size[0], g.size[0], g.size[1] * 2, 16); geo.rotateX(Math.PI / 2);
  } else if (g.type === 'box') {                       // 손목 카메라 몸체 등
    geo = new THREE.BoxGeometry(g.size[0] * 2, g.size[1] * 2, g.size[2] * 2);
  } else return null;
  const m = new THREE.Mesh(geo, mat(g));
  m.position.set(...g.pos); m.quaternion.copy(qwxyz(g.quat));
  m.castShadow = true; m.receiveShadow = true;
  return m;
}

// 재구성 때 GPU 버퍼 해제(공구 교체·트윈 동기화가 반복되면 기하 버퍼가 쌓임). 재사용되는 재질은 three 가 다시 올림
function disposeGroup(g) {
  if (!g) return;
  scene.remove(g);
  g.traverse((o) => {
    if (o.geometry) o.geometry.dispose();
    if (o.material) (Array.isArray(o.material) ? o.material : [o.material]).forEach((mt) => mt.dispose());
  });
}
function buildRobot(name, matFn, visible = true) {
  if (robots[name]) { visible = robots[name].group.visible; disposeGroup(robots[name].group); }   // 공구 교체 시 재생성
  const group = new THREE.Group(); group.visible = visible;
  const bodies = model.bodies.map((b) => {
    const bg = new THREE.Group();
    b.geoms.forEach((g) => { const m = geomMesh(g, matFn); if (m) bg.add(m); });
    group.add(bg); return bg;
  });
  scene.add(group);
  robots[name] = { group, bodies, matFn };
}
// 공구(용접봉) 교체·공작물 변경(트윈 동기화 포함) → 서버 scene_version 이 바뀌면 3D 모델을 다시 받아 재구성
let sceneSeen = null;
async function rebuildScene() {
  model = await api('/api/model');
  Object.entries(robots).forEach(([n, r]) => buildRobot(n, r.matFn));
  buildWorkpiece(model.workpiece);
}
$('#nt-add') && ($('#nt-add').onclick = async () => {
  try {
    const r = await post('/api/tools/add', { name: $('#nt-name').value.trim(), label: $('#nt-label').value.trim(), type: $('#nt-type').value,
      length_mm: Number($('#nt-len').value), diameter_mm: Number($('#nt-dia').value) });
    sys(`용접봉 등록: ${r.tool.label} (${Math.round(r.tool.length * 1000)} mm) — ${r.tool.length_note}. 목록에서 선택하면 적용됩니다.`);
    await loadTools();
  } catch (err) { sys(`등록 실패: ${err.message}`); }
});
async function loadTools() {
  try {
    const t = await api('/api/tools'), sel = $('#tool-sel');
    sel.innerHTML = t.tools.map((x) => `<option value="${escapeHtml(x.name)}">${escapeHtml(x.label)} · ${Math.round(x.length * 1000)} mm</option>`).join('');
    sel.value = t.active;
    sel.onchange = async () => {
      try {
        const r = await post('/api/tool', { name: sel.value }), d = r.tool.defaults || {};
        if (d.standoff_mm != null) $('#p-standoff').value = d.standoff_mm;
        if (d.travel_angle_deg != null) $('#p-travel').value = d.travel_angle_deg;
        if (d.technique) $('#p-tech').value = d.technique;
        sys(`공구 교체: ${r.tool.label} — IK·충돌·시뮬 검증이 새 치수(${Math.round(r.tool.length * 1000)} mm)로 자동 적용, 이전 계획은 무효`);
      } catch (err) { sys(`공구 교체 실패: ${err.message}`); sel.value = (state && state.tool && state.tool.name) || sel.value; }
    };
  } catch { /* 구버전 서버 */ }
}

function setPoses(name, poses) {
  const r = robots[name]; if (!r || !poses) return;
  poses.forEach((p, i) => { const b = r.bodies[i]; if (!b) return; b.position.set(p[0], p[1], p[2]); b.quaternion.set(p[4], p[5], p[6], p[3]); });
}

function buildTable(t) {
  const w = t.x[1] - t.x[0], d = t.y[1] - t.y[0];
  const tex = (() => { const c = document.createElement('canvas'); c.width = c.height = 256; const g = c.getContext('2d');
    g.fillStyle = '#3a3530'; g.fillRect(0, 0, 256, 256); g.strokeStyle = '#4a443d'; g.lineWidth = 2;
    for (let i = 0; i <= 256; i += 32) { g.beginPath(); g.moveTo(i, 0); g.lineTo(i, 256); g.stroke(); g.beginPath(); g.moveTo(0, i); g.lineTo(256, i); g.stroke(); }
    const tx = new THREE.CanvasTexture(c); tx.wrapS = tx.wrapT = THREE.RepeatWrapping; tx.repeat.set(w / 0.1, d / 0.1); return tx; })();
  const m = new THREE.Mesh(new THREE.BoxGeometry(w, d, 0.03), new THREE.MeshStandardMaterial({ map: tex, roughness: 0.9 }));
  m.position.set((t.x[0] + t.x[1]) / 2, (t.y[0] + t.y[1]) / 2, -0.015); m.receiveShadow = true; scene.add(m);
  // 대회 제한 영역(180x75cm) 외곽선
  const e = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(w, d, 0.0005)),
    new THREE.LineBasicMaterial({ color: 0xff8a1f }));
  e.position.set(m.position.x, m.position.y, 0.0005); scene.add(e);
  const grid = new THREE.GridHelper(4, 40, 0x222831, 0x1a1f26); grid.rotateX(Math.PI / 2); grid.position.z = -0.75; scene.add(grid);
}

// ArUco 마커(카메라 스캔별 재보정용) — 흰 여백 + 검은 사각형 + ID
function buildMarkers(list) {
  (list || []).forEach((mk) => {
    const c = document.createElement('canvas'); c.width = c.height = 128; const g = c.getContext('2d');
    g.fillStyle = '#fff'; g.fillRect(0, 0, 128, 128); g.fillStyle = '#111'; g.fillRect(16, 16, 96, 96);
    g.fillStyle = '#fff'; g.font = 'bold 40px sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(String(mk.id), 64, 66);
    const side = mk.size * 128 / 96;
    const m = new THREE.Mesh(new THREE.PlaneGeometry(side, side), new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(c) }));
    m.position.set(mk.x, mk.y, 0.0006); m.rotation.z = Math.PI / 2; scene.add(m);
  });
}

let wpSig = null;
function buildWorkpiece(wp) {
  // 공작물(배치)이 바뀌면 이전 계획 표시(용접선·용접점 경로)를 지운다 — 옛 배치의 선이 남아 보이던 문제(10-26)
  const sig = JSON.stringify([wp.name, (wp.boxes || []).map((b) => [b.center, b.half, b.yaw || 0])]);
  if (wpSig !== null && sig !== wpSig && pathLine) { disposeGroup(pathLine); pathLine = null; seamLines = []; }
  wpSig = sig;
  disposeGroup(wpGroup);
  disposeGroup(seamGroup);
  wpGroup = new THREE.Group(); seamGroup = new THREE.Group();
  const steel = (rgba) => new THREE.MeshStandardMaterial({ color: new THREE.Color(rgba[0], rgba[1], rgba[2]), metalness: 0.75, roughness: 0.35 });
  wp.boxes.forEach((b) => {
    const m = new THREE.Mesh(new THREE.BoxGeometry(b.half[0] * 2, b.half[1] * 2, b.half[2] * 2), steel(b.rgba));
    m.position.set(...b.center); if (b.yaw) m.rotation.z = b.yaw; m.castShadow = m.receiveShadow = true; wpGroup.add(m);
  });
  (wp.jig || []).forEach((g) => {                     // PAC 시연 지그(타공판·받침) — 무광 메시
    const m = geomMesh(g, (x) => new THREE.MeshStandardMaterial({ color: new THREE.Color(x.rgba[0], x.rgba[1], x.rgba[2]), roughness: 0.8, metalness: 0.05 }));
    if (m) wpGroup.add(m);
  });
  (wp.cameras || []).forEach((cm) => {               // 고정 카메라: 시야 사각뿔(받침면까지) — 본체는 jig 메시
    const R = cm.xmat, p = new THREE.Vector3(...cm.pos), ty = Math.tan(cm.fovy * Math.PI / 360), tx = ty * cm.aspect;
    const zPlane = 0.0143, pts = [];
    [[1, 1], [1, -1], [-1, -1], [-1, 1]].forEach(([sx, sy]) => {
      const v = [sx * tx, sy * ty, -1], d = new THREE.Vector3(R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[3] * v[0] + R[4] * v[1] + R[5] * v[2], R[6] * v[0] + R[7] * v[1] + R[8] * v[2]);
      const k = (p.z - zPlane) / Math.max(-d.z, 1e-3); pts.push(p.clone().add(d.multiplyScalar(k)));
    });
    const seg = []; pts.forEach((q, i) => { seg.push(p, q, q, pts[(i + 1) % 4]); });
    const lines = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(seg), new THREE.LineBasicMaterial({ color: 0x4fc3ff, transparent: true, opacity: 0.55 }));
    wpGroup.add(lines);
  });
  wp.cyls.forEach((c) => {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(c.radius, c.radius, c.half_h * 2, 48), steel(c.rgba));
    m.rotateX(Math.PI / 2); m.position.set(...c.center); m.castShadow = m.receiveShadow = true; wpGroup.add(m);
  });
  wp.seams.forEach((s) => seamGroup.add(seamLine(s.points, 0x3fd2ff)));
  scene.add(wpGroup); scene.add(seamGroup);
}

function seamLine(points, color, dashed = true) {
  const geo = new THREE.BufferGeometry().setFromPoints(points.map((p) => new THREE.Vector3(p[0], p[1], p[2] + 0.0006)));
  const mat = dashed ? new THREE.LineDashedMaterial({ color, dashSize: 0.004, gapSize: 0.003 }) : new THREE.LineBasicMaterial({ color });
  const l = new THREE.Line(geo, mat); if (dashed) l.computeLineDistances(); return l;
}

// ------------------------------------------------------------------ 비드(냉각 색 변화)
const MAX_BEAD = 6000;
const beadMesh = new THREE.InstancedMesh(new THREE.SphereGeometry(1, 10, 8),
  new THREE.MeshStandardMaterial({ roughness: 0.45, metalness: 0.4, emissive: 0xffffff, emissiveIntensity: 0.0 }), MAX_BEAD);
beadMesh.frustumCulled = false;   // 경계구가 count=0 일 때 계산돼(radius -1) 영구 컬링되는 문제 방지
beadMesh.count = 0; beadMesh.instanceColor = new THREE.InstancedBufferAttribute(new Float32Array(MAX_BEAD * 3), 3);
scene.add(beadMesh);
let beadT = [];
const _m4 = new THREE.Matrix4(), _c = new THREE.Color();
function beadReset() { beadMesh.count = 0; beadT = []; beadMesh.instanceMatrix.needsUpdate = true; }
function beadAdd(pts) {
  const now = performance.now();
  pts.forEach((p) => {
    if (beadMesh.count >= MAX_BEAD) return;
    const i = beadMesh.count++;
    _m4.makeScale(0.0024, 0.0024, 0.0014); _m4.setPosition(p[0], p[1], p[2] + 0.0003);
    beadMesh.setMatrixAt(i, _m4); beadT[i] = now;
  });
  beadMesh.instanceMatrix.needsUpdate = true;
}
// 비드 색: 백열(노랑) → 적열(주황) → 냉각 후 청동/산화 색 (회색 강판과 구분되게)
const HOT = new THREE.Color(1.0, 0.9, 0.45), WARM = new THREE.Color(1.0, 0.35, 0.05), COLD = new THREE.Color(0.72, 0.5, 0.26);
function beadCool() {
  const now = performance.now();
  for (let i = 0; i < beadMesh.count; i++) {
    const a = (now - beadT[i]) / 1000;
    if (a < 1.0) _c.copy(HOT).lerp(WARM, a); else _c.copy(WARM).lerp(COLD, Math.min(1, (a - 1.0) / 15));
    beadMesh.setColorAt(i, _c);
  }
  if (beadMesh.instanceColor) beadMesh.instanceColor.needsUpdate = true;
}

// 아크 효과
const arcLight = new THREE.PointLight(0xffa040, 0, 0.12, 2); scene.add(arcLight);
const arcGlow = new THREE.Mesh(new THREE.SphereGeometry(0.003, 12, 12), new THREE.MeshBasicMaterial({ color: 0xfff6d8 }));
arcGlow.visible = false; scene.add(arcGlow);

// ------------------------------------------------------------------ 상태 스트림
let state = null, lastPlan = null, preview = null;
let autoSeen = Infinity;   // 첫 상태 수신 때 현재 개수로 맞춤(이전 임무 보고는 다시 띄우지 않음)
function connectWS() {
  const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onmessage = (ev) => {
    const s = JSON.parse(ev.data); state = s;
    setPoses('twin', s.poses);
    if (s.poses_real) { robots.real.group.visible = true; setPoses('real', s.poses_real); } else robots.real.group.visible = false;
    if (s.bead_reset) beadReset();
    if (s.bead_new) beadAdd(s.bead_new);
    const ex = s.exec;
    const arc = !!(ex && ex.arc);
    $('#hud-arc').className = 'arc ' + (arc ? 'on' : 'off'); $('#hud-arc').textContent = arc ? 'ARC ON' : 'ARC OFF';
    $('#hud-phase').textContent = ex ? PHASE[ex.phase] || ex.phase : (preview ? '미리보기' : '대기');
    $('#hud-target').textContent = ex ? (ex.target === 'real' ? '실기 실행' : ex.then === 'real' ? '시뮬 미리보기 → 이어서 실기' : '시뮬 실행') : '';
    $('#hud-bar').style.width = ex ? `${(100 * ex.k / ex.n).toFixed(1)}%` : '0%';
    // 물리 단위 조명(1/d²): 1 cm 에서도 과포화되지 않게 아주 작은 값
    arcLight.intensity = arc ? 0.0005 + Math.random() * 0.0005 : 0; arcGlow.visible = arc;
    if (arc && s.tip) { arcLight.position.set(...s.tip); arcGlow.position.set(s.tip[0], s.tip[1], s.tip[2] - 0.004); }
    $('#chip-sim').className = 'chip on'; $('#chip-sim').textContent = ex ? `SIM ${ex.phase}` : 'SIM 대기';
    const rc = s.real || {};
    $('#chip-real').className = 'chip ' + (rc.estop ? 'bad' : rc.connected ? 'on' : '');
    $('#chip-real').textContent = rc.estop ? 'REAL 비상정지' : rc.connected ? `REAL ${rc.bus || ''}` : rc.teleop ? 'REAL 텔레옵' : 'REAL 미연결';
    if (rc.mirror != null) $('#teleop-mirror').checked = rc.mirror;
    if (s.real_colors != null) $('#cam-realcol').checked = s.real_colors;
    updateJoints(s);
    if (s.tool) { $('#chip-tool').textContent = `공구 ${s.tool.label.split(' (')[0]} ${s.tool.length_mm}mm`; }
    if (s.scene_version != null) {
      if (sceneSeen !== null && s.scene_version !== sceneSeen) rebuildScene().catch(() => {});
      sceneSeen = s.scene_version;
    }
    const au = s.auto || 'idle', ba = $('#btn-auto');
    if (autoSeen === Infinity) autoSeen = s.auto_n || 0;
    ba.textContent = au === 'idle' ? '▶ 자율 모드' : au === 'running' ? '● 자율 임무 수행 중' : '● 자율 감시 중 (끄기)';
    ba.classList.toggle('danger', au !== 'idle');
    // 자율 임무가 끝날 때마다 에이전트 보고서를 채팅 창에 표시(청중이 '스스로 판단한 근거'를 볼 수 있게)
    if ((s.auto_n || 0) > autoSeen) {
      autoSeen = s.auto_n;
      api('/api/auto/status').then((a) => {
        const m = a.last; if (!m) return;
        bubble('msg sys', escapeHtml(`자율 임무 #${m.n} 보고 (${m.target}, ${m.wall_s}s)`));
        bubble('msg bot', md(m.reply || m.error || ''));
      }).catch(() => {});
    }
    // 실기 실행 버튼: 연결·비상정지·계획 검증 상태가 바뀔 때마다 갱신(안전 리뷰 L6; 서버 게이트가 최종 보장)
    const canReal = !!(lastPlan && (lastPlan.report || {}).sim_verified && (lastPlan.report || {}).approved && rc.connected && !rc.estop && !ex);
    const btnReal = $('#btn-exec-real'); if (btnReal.textContent !== '…') btnReal.disabled = !canReal;
    onState(s, ex);
    if (s.events) renderEvents(s.events);
  };
  ws.onclose = () => { $('#chip-sim').className = 'chip bad'; $('#chip-sim').textContent = 'SIM 끊김'; setTimeout(connectWS, 1500); };
}
const PHASE = { move: '이동', approach: '접근', preflow: '가스 프리플로우', arc_start: '아크 시작', weld: '용접 중', crater: '크레이터 필', retract: '후퇴', home: '홈 복귀' };

const seenEv = new Set();
function renderEvents(evs) {
  const box = $('#events');
  evs.forEach((e) => {
    const k = `${e.t}|${e.msg}`; if (seenEv.has(k)) return; seenEv.add(k);
    const d = document.createElement('div');
    d.innerHTML = `${new Date(e.t * 1000).toLocaleTimeString()} <b>[${e.kind}]</b> ${escapeHtml(e.msg)}`;
    box.prepend(d);
  });
  while (box.children.length > 80) box.lastChild.remove();
}
const escapeHtml = (s) => String(s).replace(/[&<>]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[c]));

const DEG = 180 / Math.PI;
function updateJoints(s) {
  const tb = $('#joints tbody'); if (!model) return;
  if (!tb.children.length) model.joints.forEach((j) => { const tr = document.createElement('tr'); tr.innerHTML = `<td>${j}</td><td></td><td></td><td></td>`; tb.appendChild(tr); });
  const rq = s.real && s.real.q;
  model.joints.forEach((j, i) => {
    const tds = tb.children[i].children;
    tds[1].textContent = (s.q[i] * DEG).toFixed(1);
    tds[2].textContent = rq ? (rq[i] * DEG).toFixed(1) : '—';
    tds[3].textContent = rq ? ((rq[i] - s.q[i]) * DEG).toFixed(2) : '—';
  });
}

// ------------------------------------------------------------------ 계획 미리보기(고스트)
async function loadPlan(pid) {
  const js = await api(`/api/plan/${pid}?stride=2`);
  lastPlan = js;
  if (pathLine) disposeGroup(pathLine);
  pathLine = new THREE.Group();
  // 용접점 경로(토치 끝 + 축·standoff = 용접선 위) — 토치 끝 경로는 용접선에서 12 mm 떠 보여 헷갈렸음. 용접선 사이 이동은 끊어서
  const so = ((js.params || {}).standoff_mm || 12) / 1000;
  let run = [];
  const flush = () => { if (run.length > 1) pathLine.add(seamLine(run, 0xffb35c, false)); run = []; };
  js.tip.forEach((tp, i) => {
    if (!js.arc[i]) { flush(); return; }
    const a = js.axis ? js.axis[i] : [0, 0, 0];
    run.push([tp[0] + a[0] * so, tp[1] + a[1] * so, tp[2] + a[2] * so]);
  });
  flush();
  seamLines = js.seams.map((s) => { const l = seamLine(s.points, SEAM_COL.pending); pathLine.add(l); return l; });
  // 진행할 수 없어 뺀 면(블록, report.faces) — 빨간 점선
  ((js.report || {}).faces || []).filter((f) => f.status === 'skipped' && f.points).forEach((f) => pathLine.add(seamLine(f.points, SEAM_COL.fail)));
  if (seamGroup) seamGroup.visible = false;          // 계획이 있으면 공작물 정의 선(로봇 쪽 면 하나) 대신 계획한 면들을 보인다
  scene.add(pathLine);
  renderReport(js);
  onPlanLoaded(js);
  return js;
}
function startPreview(js) {
  preview = { js, t0: performance.now() };
  robots.ghost.group.visible = true;
}
function stepPreview() {
  if (!preview) return;
  const { js, t0 } = preview;
  const k = Math.floor((performance.now() - t0) / 1000 / js.dt * 1.5);   // 1.5배속
  if (k >= js.poses.length) { preview = null; robots.ghost.group.visible = false; return; }
  setPoses('ghost', js.poses[k]);
  $('#hud-bar').style.width = `${(100 * k / js.poses.length).toFixed(1)}%`;
}

function renderReport(js) {
  const r = js.report || {}, sim = js.sim || {}, s0 = (r.seams || [])[0] || {};
  const cls = (v, g, w) => (v >= g ? 'ok' : v >= w ? 'warn' : 'bad');
  const dep = sim.deposit_err_mm || {};
  $('#report').innerHTML = `
    <div>계획 <b>${js.plan_id}</b> · ${({ vision_sim: '가상 카메라 검출 용접선(시뮬)', vision_camera: '실물 카메라 검출 용접선', cad_jig: '지그(CAD) 좌표 — 실물 카메라 없음', cad: 'CAD 용접선' })[r.seam_source] || r.seam_source || 'CAD 용접선'} ·
      <b class="${r.sim_verified ? 'ok' : 'bad'}">${r.sim_verified ? '시뮬 검증 통과' : '시뮬 검증 실패'}</b></div>
    <div class="kpis">
      <div class="kpi"><span>품질 점수</span><b class="${cls(r.quality_score, 85, 70)}">${r.quality_score ?? '—'}</b></div>
      <div class="kpi"><span>작업각 실제/목표</span><b>${s0.work_angle_deg ? `${s0.work_angle_deg.mean}° / ${s0.work_angle_deg.target}°` : '—'}</b></div>
      <div class="kpi"><span>진행각 실제/목표</span><b>${s0.travel_angle_deg ? `${s0.travel_angle_deg.mean}° / ${s0.travel_angle_deg.target}°` : '—'}</b></div>
      <div class="kpi"><span>증착 오차(시뮬)</span><b>${dep.mean ?? '—'} mm</b></div>
      <div class="kpi"><span>추종오차 최대</span><b>${sim.track_err_mm ? sim.track_err_mm.weld_max : '—'} mm</b></div>
      <div class="kpi"><span>소요 시간</span><b>${r.duration_s ?? '—'} s</b></div>
    </div>
    ${r.wps ? `<div class="wps" title="${escapeHtml((r.wps.notes || '') + '\n' + (r.wps.sources || []).join('\n'))}">근거 WPS <b>${escapeHtml(r.wps.id)}</b> · ${escapeHtml(r.wps.title)}
      ${(r.wps.deviations || []).length ? `<span class="warn"> · 벗어남: ${r.wps.deviations.map(escapeHtml).join(', ')}</span>` : '<span class="ok"> · 범위 내</span>'}
      <div class="wps-src">${(r.wps.sources || []).map((x) => { const [t, u] = x.split(' — https://'); return u ? `<a href="https://${escapeHtml(u)}" target="_blank" rel="noopener">${escapeHtml(t)}</a>` : escapeHtml(x); }).join(' · ')}</div></div>` : ''}
    ${(r.issues || []).length ? `<ul class="issues bad">${r.issues.map((x) => `<li>${escapeHtml(x)}</li>`).join('')}</ul>` : ''}
    ${(r.warnings || []).length ? `<ul class="issues warn">${r.warnings.map((x) => `<li>${escapeHtml(x)}</li>`).join('')}</ul>` : ''}`;
  $('#btn-exec-real').disabled = !(r.sim_verified && r.approved && state && state.real && state.real.connected);
}

function params() {
  const v = (id) => $(id).value;
  const p = { travel_angle_deg: +v('#p-travel'), technique: v('#p-tech'), travel_speed_mm_s: +v('#p-speed'),
    standoff_mm: +v('#p-standoff'), weave: v('#p-weave'), weave_amp_mm: +v('#p-amp'), weave_freq_hz: +v('#p-freq') };
  if (v('#p-work') !== '') p.work_angle_deg = +v('#p-work');
  const st = v('#p-stitch').split('/').map(Number);
  if (st.length === 2 && st[0] > 0) { p.stitch_len_mm = st[0]; p.stitch_pitch_mm = st[1]; }
  p.sequence = v('#p-seq');
  if (v('#p-segmode') !== 'none') { p.segment_mode = v('#p-segmode'); p.segments = +v('#p-segs'); }
  return p;
}

const busy = async (btn, fn) => { btn.disabled = true; const t = btn.textContent; btn.textContent = '…'; try { await fn(); } catch (e) { sys(`오류: ${e.message}`); } finally { btn.textContent = t; btn.disabled = btn.id === 'btn-exec-real'; if (btn.id === 'btn-next') renderFlow(); } };
$('#btn-wp').onclick = (e) => busy(e.target, async () => {
  const kind = $('#wp-kind').value;
  const js = kind === 'layout' ? await post('/api/layout', {}) : await post('/api/workpiece', { kind, yaw_deg: +$('#wp-yaw').value });
  if (kind === 'layout') { $('#p-seq').value = 'nearest'; sys(`여러 판 배치: ${js.workpiece.title} — 용접선 ${js.workpiece.seams.length}개, 순서 '가까운 순' 권장`); }
  buildWorkpiece(js.workpiece); beadReset();
});
$('#btn-scan').onclick = (e) => busy(e.target, async () => { const js = await post('/api/scan?source=sim'); showScan(js); });
$('#btn-scan-wrist').onclick = (e) => busy(e.target, async () => {
  sys('손목 스캔: 스캔 자세로 이동 → 손목 카메라로 이음 종류(VLM)·위치(모델 정합) 인식');
  const js = await post('/api/scan?source=wrist'); showScan(js);
  const p = (js.info || {}).pose || {};
  sys(`손목 스캔 결과: ${js.info.joint_type} (${js.info.type_source}) · x0 ${(p.x0 * 1000).toFixed(1)} mm, y0 ${(p.y0 * 1000).toFixed(1)} mm, yaw ${p.yaw_deg}° · 정합 ${p.match_score}${js.twin_sync ? ' · 트윈 동기화' : ''}${js.info.rejected ? ' · 보류: ' + js.info.rejected : ''}`);
});
$('#btn-plan').onclick = (e) => busy(e.target, async () => { const js = await post('/api/plan', { params: params(), source: 'auto' }); const full = await loadPlan(js.plan_id); startPreview(full); });
$('#btn-preview').onclick = () => lastPlan && startPreview(lastPlan);
$('#btn-exec-sim').onclick = (e) => busy(e.target, async () => { if (lastPlan) await post('/api/execute', { plan_id: lastPlan.plan_id, target: 'sim' }); });
$('#btn-exec-real').onclick = (e) => busy(e.target, async () => {
  const sp = +$('#real-speed').value;
  if (lastPlan && confirm(`시뮬 검증된 계획을 실제 로봇으로 실행합니다(속도 ${sp * 100}%, 시뮬 미리보기 후 자동 시작). 작업 영역이 비어 있습니까?`))
    await post('/api/execute', { plan_id: lastPlan.plan_id, target: 'real', speed: sp });
});
$('#btn-home').onclick = (e) => busy(e.target, () => post('/api/home?target=sim'));
$('#btn-home-real').onclick = (e) => busy(e.target, () => post('/api/home?target=real'));
$('#btn-stop').onclick = () => post('/api/stop');
window.addEventListener('keydown', (e) => { if (e.code === 'Space' && e.target.tagName !== 'INPUT') { e.preventDefault(); post('/api/stop'); } });
// 키보드 조종(트윈 전용): Q/A 어깨 회전, W/S 어깨 들기, E/D 팔꿈치, R/F 손목 굽힘, T/G 손목 요, Y/H 손목 롤.
// e.code 기준이라 한글 입력 상태에서도 동작. 누르고 있는 동안 30°/s, Shift 는 90°/s.
const JOG_KEYS = { KeyQ: [0, 1], KeyA: [0, -1], KeyW: [1, 1], KeyS: [1, -1], KeyE: [2, 1], KeyD: [2, -1],
  KeyR: [3, 1], KeyF: [3, -1], KeyT: [4, 1], KeyG: [4, -1], KeyY: [5, 1], KeyH: [5, -1] };
const jogHeld = new Set();
let jogFast = false, jogRunning = false;
const typing = (t) => ['INPUT', 'TEXTAREA', 'SELECT'].includes(t.tagName) && t.type !== 'checkbox' || t.isContentEditable;
async function jogLoop() {
  if (jogRunning) return;
  jogRunning = true;
  let last = performance.now();
  while (jogHeld.size) {
    const now = performance.now(), dt = Math.min((now - last) / 1000, 0.1); last = now;
    const dq = [0, 0, 0, 0, 0, 0];
    jogHeld.forEach((k) => { const [j, s] = JOG_KEYS[k]; dq[j] += s * (jogFast ? 90 : 30) / DEG * dt; });
    const r = await fetch('/api/sim/jog', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ dq }) });
    if (!r.ok) { sys(`키보드 조종 불가: ${(await r.json().catch(() => ({}))).detail || r.status}`); jogHeld.clear(); break; }
    await new Promise((ok) => setTimeout(ok, 40));
  }
  jogRunning = false;
}
window.addEventListener('keydown', (e) => {
  if (!JOG_KEYS[e.code] || typing(e.target) || e.ctrlKey || e.altKey || e.metaKey) return;
  e.preventDefault(); jogFast = e.shiftKey; jogHeld.add(e.code); jogLoop();
});
window.addEventListener('keyup', (e) => { jogHeld.delete(e.code); jogFast = e.shiftKey; });
window.addEventListener('blur', () => jogHeld.clear());
$('#btn-connect').onclick = (e) => busy(e.target, async () => { const js = await post('/api/real/connect', { bus: $('#real-bus').value, port: $('#real-port').value || null }); sys(`실기 연결: ${JSON.stringify(js)}`); });
// 실물 팔로워 바로 연결: feetech 버스 + 포트 자동(serial_ports.json 일련번호 / udev 별칭)
$('#teleop-mirror').onchange = (e) => post(`/api/teleop/mirror?on=${e.target.checked}`);
// 트윈만 URDF q=0 자세로(표시용, 실물 명령 없음) — 실물 영점 자세 확인용
$('#btn-urdf-zero').onclick = (e) => busy(e.target, () => post('/api/sim/pose', { q: [0, 0, 0, 0, 0, 0, 0] }));
$('#btn-connect-real').onclick =(e) => busy(e.target, async () => { const js = await post('/api/real/connect', { bus: 'feetech', port: $('#real-port').value || null }); sys(`실기 연결: ${JSON.stringify(js)}`); });
$('#btn-disconnect').onclick = (e) => busy(e.target, () => post('/api/real/disconnect'));
$('#btn-estop-reset').onclick = (e) => busy(e.target, () => post('/api/real/reset_estop'));
$('#contest-mode').onchange = (e) => document.body.classList.toggle('contest', e.target.checked);
// 완전 자율 모드: 켜면 자율 감시 — 새 공작물이 놓이면 스스로 임무 수행(실기 연결 시 실물, 아니면 시뮬)
$('#btn-auto').onclick = async () => {
  const st = (state && state.auto) || 'idle';
  try {
    if (st === 'idle') {
      const r = await post('/api/auto/start', { loop: true, target: 'auto', backend: $('#backend').value });
      sys(r && r.ok === false ? `자율 모드를 시작하지 못함: ${r.detail || ''} (진행 중 임무가 끝나면 다시 누르세요)` : '자율 모드 시작 — 공작물을 놓으면 스스로 용접합니다');
    }
    else { await post('/api/auto/stop'); sys('자율 모드 정지 요청(진행 중 임무는 마무리 후 종료)'); }
  } catch (err) { sys(`오류: ${err.message}`); }
};

// 탭
document.querySelectorAll('.tab').forEach((t) => (t.onclick = () => {
  document.querySelectorAll('.tab').forEach((x) => x.classList.toggle('active', x === t));
  document.querySelectorAll('.pane').forEach((p) => p.classList.toggle('active', p.id === `pane-${t.dataset.tab}`));
}));

// 카메라
function showScan(js) {
  flow.scanned = true; flow.confirmed = false; renderFlow();
  $('#cam-img').src = `/api/camera/scan.jpg?overlay=1&t=${Date.now()}`;
  const i = js.info || {}, ex = i.extrinsics || {}, q = i.image_quality || {};
  const head = [`용접선 ${js.n}개 · 이음 ${i.joint_type || '?'}${i.type_source === 'cad_hint' ? ' (지정 공작물)' : i.type_source === 'vlm_oblique' ? ' (경사 카메라 VLM)' : i.fusion ? ` (${i.fusion})` : ''}`,
    `카메라 재보정: ${ex.ok ? `OK · 재투영 ${ex.reproj_px}px · 보정값 대비 ${ex.shift_mm}mm/${ex.rot_deg}°` : (ex.reason || '마커 없음')}`,
    `영상 품질: 잡음 σ${q.noise_sigma ?? '-'} · 포화 ${q.saturated_pct ?? '-'}% · 마커 경계 ${q.edge_width_px ?? '-'}px${q.denoised ? ' · 잡음 제거 적용' : ''}`,
    ...(q.warnings || []).map((w) => `⚠ ${w}`),
    js.error_vs_truth_mm ? `정답 대비 횡오차 ${js.error_vs_truth_mm.mean} mm (시뮬)` : ''].filter(Boolean);
  $('#cam-info').textContent = head.join('\n') + '\n\n' + JSON.stringify({ seams: js.seams }, null, 1);
}
// YOLO 용접선 겹쳐 보기 + 실시간 갱신(앞 프레임이 끝나면 다음 요청 → 서버 속도에 맞춰 자동 조절)
const SIM_CAMS = ['top_cam', 'demo_cam', 'wrist_cam_real'];
let curCam = 'top_cam', camBusy = false;
async function refreshCam() {
  const c = curCam;
  if (c === 'scan') { $('#cam-img').src = `/api/camera/scan.jpg?overlay=1&t=${Date.now()}`; return; }
  if (!$('#cam-yolo').checked || !SIM_CAMS.includes(c)) {
    $('#cam-img').src = `/api/camera/${c}.jpg?t=${Date.now()}`; $('#cam-yolo-info').textContent = ''; return;
  }
  const r = await fetch(`/api/seam/${c}.jpg?t=${Date.now()}`);
  if (!r.ok) { $('#cam-yolo-info').textContent = `YOLO 오류: ${(await r.json().catch(() => ({}))).detail || r.status}`; return; }
  const old = $('#cam-img').src;
  $('#cam-img').src = URL.createObjectURL(await r.blob());
  if (old.startsWith('blob:')) URL.revokeObjectURL(old);
  $('#cam-yolo-info').textContent = `용접선 ${r.headers.get('X-Seam-N')}개 · ${r.headers.get('X-Seam-Ms')} ms · ${r.headers.get('X-Seam-List')}`;
}
const camVisible = () => $('#pane-cam').classList.contains('active') && !document.hidden;
async function camLoop() {
  if (!$('#cam-live').checked || camBusy || !camVisible()) return;    // 카메라 탭이 안 보이면 멈춤(탭 전환 시 다시 시작)
  camBusy = true;
  try { await refreshCam(); await new Promise((ok) => { const im = $('#cam-img'); if (im.complete) ok(); else im.onload = im.onerror = ok; }); }
  catch (err) { $('#cam-yolo-info').textContent = `오류: ${err.message}`; }
  camBusy = false;
  if ($('#cam-live').checked && camVisible()) setTimeout(camLoop, $('#cam-yolo').checked ? 30 : 150);
}
document.querySelectorAll('[data-cam]').forEach((b) => (b.onclick = () => { curCam = b.dataset.cam; refreshCam(); }));
$('#cam-yolo').onchange = () => refreshCam();
$('#cam-live').onchange = () => camLoop();
$('#cam-realcol').onchange = async (e) => { await post(`/api/sim/colors?real=${e.target.checked}`); refreshCam(); };
document.querySelector('.tab[data-tab="cam"]')?.addEventListener('click', () => setTimeout(camLoop, 0));
document.addEventListener('visibilitychange', () => camLoop());

// ------------------------------------------------------------------ 에이전트 채팅
const chat = $('#chat');
function bubble(cls, html) { const d = document.createElement('div'); d.className = cls; d.innerHTML = html; chat.appendChild(d); chat.scrollTop = chat.scrollHeight; return d; }
const sys = (t) => bubble('msg sys', escapeHtml(t));
// 에이전트 답의 최소 마크다운(제목·굵게·글머리표·인라인 코드·표) — 발표 화면에 ** ### | 가 그대로 보이지 않게
const mdInline = (t) => t
  .replace(/\*\*(.+?)\*\*/g, '<b>$1</b>')
  .replace(/`([^`]+)`/g, '<code>$1</code>');
function md(text) {
  const out = [], lines = escapeHtml(text).split('\n');
  for (let i = 0; i < lines.length; i++) {
    if (/^\s*\|.*\|\s*$/.test(lines[i])) {          // 연속된 | 줄 → 표(구분선 |---| 은 건너뜀)
      const rows = [];
      for (; i < lines.length && /^\s*\|.*\|\s*$/.test(lines[i]); i++) {
        if (/^\s*\|?[\s:|-]+\|?\s*$/.test(lines[i]) && lines[i].includes('-')) continue;
        rows.push(lines[i].trim().slice(1, -1).split('|').map((c) => mdInline(c.trim())));
      }
      i--;
      out.push('<table class="mdt">' + rows.map((r, k) => '<tr>' + r.map((c) => (k ? `<td>${c}</td>` : `<th>${c}</th>`)).join('') + '</tr>').join('') + '</table>');
      continue;
    }
    out.push(mdInline(lines[i].replace(/^#{1,4}\s*(.+)$/, '<b>$1</b>').replace(/^(\s*)[*-]\s+/, '$1• ')));
  }
  return out.join('\n').replace(/<\/table>\n/g, '</table>');
}
function summarizeResult(name, r) {
  if (r.error) return `<span class="bad">${escapeHtml(r.error).slice(0, 200)}</span>`;
  if (name === 'plan_weld') { const rp = r.report || {}; const d = (r.sim || {}).deposit_err_mm || {};
    return `계획 <code>${r.plan_id}</code> · 점수 <b>${rp.quality_score}</b> · ${rp.sim_verified ? '<span class="ok">검증 통과</span>' : '<span class="bad">검증 실패</span>'} · 증착오차 ${d.mean ?? '—'}mm`; }
  if (name === 'detect_seams') return `용접선 ${r.n}개 · ${(r.info || {}).joint_type || ''}${r.error_vs_truth_mm ? ` · 정답대비 ${r.error_vs_truth_mm.mean}mm` : ''}`;
  if (name === 'execute_plan') return `실행 ${r.target} · ${r.duration_s}s`;
  if (name === 'inspect_weld') return `검사 <b class="${r.verdict === 'pass' ? 'ok' : 'bad'}">${escapeHtml(String(r.verdict))}</b> · 피복 ${r.coverage_pct}% (계획 ${r.planned_cov_pct ?? '—'}%) · 횡편차 ${(r.lateral_mm || {}).mean ?? '—'}mm · VLM ${escapeHtml(String((r.vlm || {}).verdict ?? '—'))}`;
  return escapeHtml(JSON.stringify(r)).slice(0, 160);
}
async function onPlanFromAgent(steps) {
  const pl = steps.filter((s) => s.type === 'tool_result' && s.name === 'plan_weld' && s.result.plan_id).pop();
  if (pl) { const js = await loadPlan(pl.result.plan_id); const ex = steps.some((s) => s.type === 'tool_call' && s.name === 'execute_plan'); if (!ex) startPreview(js); }
  if (steps.some((s) => s.name === 'set_workpiece' || s.name === 'detect_seams')) { const m = await api('/api/model'); buildWorkpiece(m.workpiece); }
  if (steps.some((s) => s.type === 'tool_result' && s.name === 'detect_seams' && !s.result.error)) { flow.scanned = flow.confirmed = true; }
  const ins = steps.filter((s) => s.type === 'tool_result' && s.name === 'inspect_weld' && !s.result.error).pop();
  if (ins) applyInspect(ins.result);
  renderFlow();
}
function renderStep(s) {
  if (s.type === 'tool_call') bubble('step', `🔧 <code>${escapeHtml(String(s.name))}</code> ${escapeHtml(JSON.stringify(s.args))}`);
  else if (s.type === 'tool_result') bubble('step result', `↳ ${summarizeResult(s.name, s.result)}`);
  else if (s.type === 'thought') bubble('step thought', escapeHtml(s.text).slice(0, 400));
  else if (s.type === 'event') bubble('step result', `⚙️ [${escapeHtml(String(s.kind))}] ${escapeHtml(s.text)}`);
  else if (s.type === 'status') bubble('msg sys', escapeHtml(s.text));
}
// 에이전트 진행 스트리밍(SSE): 툴 호출·서버 이벤트가 실시간으로 채팅에 표시된다
$('#chat-form').onsubmit = async (e) => {
  e.preventDefault();
  const text = $('#chat-in').value.trim(); if (!text) return;
  $('#chat-in').value = '';
  bubble('msg user', escapeHtml(text));
  const wait = bubble('msg sys wait', '에이전트가 생각 중… 0.0s');
  const t0 = performance.now();
  const steps = [];
  let done = null;
  let stage = '에이전트가 생각 중…';               // 마지막 진행 단계(툴 호출 이름) — 시계와 함께 표시
  const STAGE = { get_status: '상태 확인 중', set_workpiece: '공작물 설정 중', detect_seams: '용접선 인식 중', plan_weld: '계획 + 시뮬 검증 중',
    execute_plan: '실행 시작 중', inspect_weld: '용접 검사 중', stop: '정지 중', go_home: '홈 복귀 중', wait_idle: '실행 대기 중' };
  const tick = () => { wait.textContent = `${stage} ${((performance.now() - t0) / 1000).toFixed(1)}s`; };
  const timer = setInterval(tick, 100);            // 이벤트가 없어도(OpenClaw·LLM 생각 중) 경과 시간이 계속 올라가게
  try {
    const r = await fetch('/api/agent/chat_stream', { method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ message: text, session: 'webui', backend: $('#backend').value }) });
    const rd = r.body.getReader(); const dec = new TextDecoder(); let buf = '';
    for (;;) {
      const { value, done: end } = await rd.read(); if (end) break;
      buf += dec.decode(value, { stream: true });
      let i;
      while ((i = buf.indexOf('\n\n')) >= 0) {
        const chunk = buf.slice(0, i); buf = buf.slice(i + 2);
        const line = chunk.split('\n').find((l) => l.startsWith('data: '));
        if (!line) continue;
        let ev;
        try { ev = JSON.parse(line.slice(6)); } catch { continue; }   // 손상된 항목은 건너뜀(스트림은 유지)
        if (ev.type === 'done') { done = ev; continue; }
        steps.push(ev); renderStep(ev);
        if (ev.type === 'tool_call') stage = STAGE[ev.name] || `${ev.name} 실행 중`;
        else if (ev.type === 'tool_result') stage = '결과 확인·다음 판단 중';
        tick(); chat.appendChild(wait); chat.scrollTop = chat.scrollHeight;
        if (ev.type === 'tool_result' && ev.name === 'plan_weld' && ev.result.plan_id) loadPlan(ev.result.plan_id).catch(() => {});
      }
    }
    clearInterval(timer); wait.remove();
    if (!done) throw new Error('스트림 종료(응답 없음)');
    bubble('msg bot', md(done.reply || done.error || ''));
    const st = done.stats || {};
    sys(`${done.backend} · ${((performance.now() - t0) / 1000).toFixed(1)}s${st.llm_calls ? ` · LLM ${st.llm_calls}회 · 툴 ${st.tool_calls}회` : ''}`);
    await onPlanFromAgent(steps);
    if (done.backend === 'openclaw') { const st2 = await api('/api/status'); const pl = (st2.plans || []).slice(-1)[0]; if (pl) await loadPlan(pl.plan_id); }
  } catch (err) { clearInterval(timer); wait.remove(); sys(`오류: ${err.message}`); }
};
document.querySelectorAll('.presets button').forEach((b) => (b.onclick = () => { $('#chat-in').value = b.textContent; $('#chat-in').focus(); }));


// ------------------------------------------------------------------ 작업 흐름 · 용접선 신호등 · 추종 그래프 · 히트맵 · 보고서
// 참고(출처는 docs/ROADMAP.md): 단계 흐름+승인 = Abagy 6단계(abagy.com/step-by-step-process)·Kranendonk RinasWeld·Yaskawa Weld Builder,
// 용접선 신호등·진행률·PDF 보고서 = Fronius WeldCube Premium, 허용 띠 그래프·경보 = FANUC Arc Production Monitor·Lincoln CheckPoint,
// 진행 표시(용접선 k/n·남은 시간) = Inrotech Crawler HMI, 비드 열 색 = Path Robotics 시각 언어.
const STEPS = ['적재', '스캔', '스캔 확인', '경로 검토(시뮬)', '승인', '용접', '검사'];
const SEAM_COL = { pending: 0x3fd2ff, active: 0xffcc4d, pass: 0x3ddc84, fail: 0xff5468 };
const TOL_MM = 1.0;
const flow = { scanned: false, confirmed: false, executed: null, inspected: null, inspect: null };
let seamLines = [];
const basePid = (id) => String(id || '').replace(/x\d+$/, '');
const isMotionOnly = (id) => /^(home|scan|watch)/.test(String(id || ''));

function flowStatus() {
  const r = (lastPlan && lastPlan.report) || {};
  const pid = lastPlan && basePid(lastPlan.plan_id);
  const cadPlan = !!lastPlan && /^cad/.test(r.seam_source || '');      // CAD/지그 좌표 계획: 스캔 단계 없음
  const st = [
    'done',
    flow.scanned || cadPlan ? 'done' : '',
    flow.confirmed || cadPlan || (lastPlan && flow.scanned) ? 'done' : '',
    !lastPlan ? '' : r.sim_verified ? 'done' : 'fail',
    r.approved ? 'done' : '',
    pid && flow.executed === pid ? 'done' : '',
    pid && flow.inspected === pid ? (flow.inspect && flow.inspect.verdict === 'pass' ? 'done' : 'fail') : '',
  ];
  const cur = st.findIndex((x) => x !== 'done');
  return { st, cur };
}
function renderFlow() {
  const { st, cur } = flowStatus();
  $('#steps').innerHTML = STEPS.map((n, i) => `<li class="${st[i] === 'done' ? 'done' : st[i] === 'fail' ? 'fail' : i === cur ? 'cur' : ''}">${i + 1}. ${n}</li>`).join('');
  const lbl = ['', '스캔 ▶', '스캔 확인 ▶', '계획 + 시뮬 검증 ▶', '승인 ▶', '용접 ▶', '검사 ▶'];
  $('#btn-next').textContent = cur < 0 ? '새 작업 ↺' : (lbl[cur] || '다음 단계 ▶');
  const r = (lastPlan && lastPlan.report) || {};
  const ca = $('#chip-appr');
  ca.className = 'chip ' + (r.approved ? 'on' : r.sim_verified ? 'warn' : '');
  ca.textContent = !lastPlan ? '승인 —' : r.approved ? `승인됨 ${r.approved.by}` : r.sim_verified ? '승인 대기' : '검증 전';
}
async function approvePlan() {
  if (!lastPlan) return sys('승인할 계획이 없습니다');
  const r = await post(`/api/plan/${lastPlan.plan_id}/approve`, { by: 'operator' });
  lastPlan.report.approved = r.approved;
  sys(`계획 ${lastPlan.plan_id} 승인 (${r.approved.at}) — 이제 실기 실행 가능`);
  renderReport(lastPlan); renderFlow();
}
async function doInspect() {
  const res = await post('/api/inspect?vlm=1');
  applyInspect(res);
  sys(`검사: ${res.verdict} · 피복 ${res.coverage_pct}% · 계획 대비 편차 ${((res.track_mm || res.lateral_mm) || {}).mean ?? '—'} mm` +
      (res.seams ? ` · 용접선 ${res.seams.filter((x) => x.verdict === 'pass').length}/${res.seams.length} 통과` : ''));
}
function applyInspect(res) {
  flow.inspect = res; flow.inspected = basePid(res.plan_id);
  if (res.heat) showHeat(res.heat);
  renderSeams(); renderFlow();
}
$('#btn-approve').onclick = (e) => busy(e.target, approvePlan);
$('#btn-inspect').onclick = (e) => busy(e.target, doInspect);
$('#btn-report').onclick = () => { if (lastPlan) window.open(`/api/report/${lastPlan.plan_id}.html`, '_blank'); else sys('보고서를 만들 계획이 없습니다'); };
$('#btn-learn').onclick = (e) => busy(e.target, async () => {
  if (!lastPlan) return sys('먼저 계획을 만드세요');
  sys('반복 학습(ILC): 같은 경로를 시뮬로 반복 실행하며 계통 오차(백래시·처짐)를 학습합니다…');
  const r = await post(`/api/plan/${lastPlan.plan_id}/learn`, { iters: 5 });
  const h = r.history || [];
  sys(`반복 학습 ${r.improved ? '완료' : '— 개선 없음(원래 계획 유지)'}: 토치 끝 오차 평균 ${h.map((x) => x.tip_err_mean_mm.toFixed(2) + (x.best ? '★' : '')).join(' → ')} mm · 최대 ${h.map((x) => x.tip_err_max_mm.toFixed(2)).join(' → ')} mm`);
  if (r.improved) { const js = await loadPlan(r.plan_id); startPreview(js); }
});
$('#btn-heat').onclick = () => { if (heatMesh.count) setHeat(!heatMesh.visible); else sys('검사 후 히트맵을 볼 수 있습니다'); };
$('#btn-next').onclick = (e) => busy(e.target, async () => {
  const { cur } = flowStatus();
  if (cur < 0) { Object.assign(flow, { scanned: false, confirmed: false, executed: null, inspected: null, inspect: null }); lastPlan = null; setHeat(false); renderSeams(); renderFlow(); return; }
  if (cur === 1) { const js = await post('/api/scan?source=auto'); showScan(js); sys('스캔 완료 — 카메라 탭에서 검출 용접선을 확인하고 "스캔 확인"을 누르세요'); }
  else if (cur === 2) { flow.confirmed = true; sys('스캔 확인(사람)'); }
  else if (cur === 3) { const js = await post('/api/plan', { params: params(), source: 'auto' }); const full = await loadPlan(js.plan_id); startPreview(full); }
  else if (cur === 4) await approvePlan();
  else if (cur === 5) {
    const rc = (state && state.real) || {};
    if (rc.connected && !rc.estop) {
      const sp = +$('#real-speed').value;
      if (confirm(`승인된 계획을 실제 로봇으로 실행합니다(속도 ${sp * 100}%, 시뮬 미리보기 후 자동 시작). 작업 영역이 비어 있습니까?`))
        await post('/api/execute', { plan_id: lastPlan.plan_id, target: 'real', speed: sp });
    } else await post('/api/execute', { plan_id: lastPlan.plan_id, target: 'sim' });
  } else if (cur === 6) await doInspect();
  renderFlow();
});

// 용접선 목록(신호등) — 대기 회색 · 진행 노랑 · 통과 초록 · 실패 빨강, 3D 용접선 색도 같이
function seamStates(ex) {
  if (!lastPlan) return [];
  const pid = basePid(lastPlan.plan_id), ins = flow.inspected === pid && flow.inspect ? flow.inspect : null;
  const byId = {}; ((ins && ins.seams) || []).forEach((x) => (byId[x.id] = x));
  const si = lastPlan.seam_idx || [];
  const live = ex && basePid(ex.plan_id) === pid && ex.seam != null ? ex.seam : null;
  return lastPlan.seams.map((sm, j) => {
    let stt = 'pending', frac = 0;
    if (byId[sm.id]) stt = byId[sm.id].verdict === 'pass' ? 'pass' : 'fail';
    else if (ins && lastPlan.seams.length === 1) stt = ins.verdict === 'pass' ? 'pass' : 'fail';
    else if (flow.executed === pid) stt = 'pass';
    if (live !== null && ex) {
      const f = Math.floor(ex.k / ex.n * si.length), first = si.indexOf(j), last = si.lastIndexOf(j);
      if (live === j) { stt = 'active'; frac = first >= 0 && last > first ? Math.min(1, Math.max(0, (f - first) / (last - first))) : 0; }
      else if (first >= 0 && f > last) { stt = byId[sm.id] ? stt : 'pass'; frac = 1; }
    }
    if (stt === 'pass' || stt === 'fail') frac = 1;
    return { sm, stt, frac, ins: byId[sm.id], rep: ((lastPlan.report || {}).seams || [])[j] || {} };
  });
}
function renderSeams(ex) {
  const box = $('#seamlist'); const rows = seamStates(ex);
  if (!rows.length) { box.innerHTML = ''; box._html = ''; return; }
  const done = rows.filter((r) => r.stt === 'pass' || r.stt === 'fail').length;
  const LBL = { pending: '대기', active: '용접 중', pass: '통과', fail: '실패' };
  const html = `<div class="seamhead"><span>용접선 ${rows.length}개 · 완료 ${done}</span><span>${lastPlan.plan_id}</span></div>` +
    `<div class="seamprog"><i style="width:${(100 * rows.reduce((a, r) => a + r.frac, 0) / rows.length).toFixed(1)}%"></i></div>` +
    rows.map((r, j) => `<div class="seamrow ${r.stt}" data-j="${j}"><span class="dot"></span><b>${escapeHtml(r.sm.id)}</b>` +
      `<span>${escapeHtml(r.sm.joint_type || r.rep.joint_type || '')} · ${r.rep.length_mm ?? '—'} mm · 작업각 ${r.rep.work_angle_deg ? r.rep.work_angle_deg.mean + '°' : '—'}` +
      `${r.ins ? ` · 피복 ${r.ins.coverage_pct}% · 편차 ${(r.ins.track_mm || {}).mean ?? '—'} mm` : ''}</span>` +
      `<span class="st">${LBL[r.stt]}${r.stt === 'active' ? ` ${(100 * r.frac).toFixed(0)}%` : ''}</span></div>`).join('');
  if (html !== box._html) {                          // 상태 스트림(25 Hz)마다 DOM 을 다시 만들지 않게
    box._html = html; box.innerHTML = html;
    box.querySelectorAll('.seamrow').forEach((el) => (el.onclick = () => focusSeam(+el.dataset.j)));
  }
  rows.forEach((r, j) => { if (seamLines[j]) seamLines[j].material.color.setHex(SEAM_COL[r.stt]); });
}
function focusSeam(j) {
  const pts = lastPlan && lastPlan.seams[j] && lastPlan.seams[j].points; if (!pts) return;
  const c = pts.reduce((a, p) => [a[0] + p[0] / pts.length, a[1] + p[1] / pts.length, a[2] + p[2] / pts.length], [0, 0, 0]);
  controls.target.set(...c); camera.position.set(c[0] - 0.12, c[1] - 0.16, c[2] + 0.12); controls.update();
}
function onPlanLoaded() { setHeat(false); renderSeams(); renderFlow(); }

// 실시간 추종 오차 그래프 + 경보(허용 1 mm 를 아크 중 0.5 s 넘게 벗어나면)
const trk = [], TRK_N = 300, trkMax = { pid: null, v: 0 }; let trkOver = 0, trkAlarmPid = null, prevEx = null;
function drawTrk() {
  const cv = $('#trk'), g = cv.getContext('2d'), W = cv.width, H = cv.height, MAX = 3.0;
  g.clearRect(0, 0, W, H);
  const y = (v) => H - Math.min(v, MAX) / MAX * (H - 4) - 2;
  g.fillStyle = 'rgba(61,220,132,.18)'; g.fillRect(0, y(TOL_MM), W, y(0) - y(TOL_MM));
  g.strokeStyle = 'rgba(61,220,132,.7)'; g.setLineDash([4, 3]); g.beginPath(); g.moveTo(0, y(TOL_MM)); g.lineTo(W, y(TOL_MM)); g.stroke(); g.setLineDash([]);
  for (let i = 1; i < trk.length; i++) {
    const a = trk[i - 1], b = trk[i];
    g.strokeStyle = b.v > TOL_MM && b.arc ? '#ff5468' : b.arc ? '#ff8a1f' : 'rgba(200,210,220,.6)'; g.lineWidth = b.arc ? 2 : 1;
    g.beginPath(); g.moveTo((i - 1) * W / TRK_N, y(a.v)); g.lineTo(i * W / TRK_N, y(b.v)); g.stroke();
  }
}
function onState(s, ex) {
  if (ex && !isMotionOnly(ex.plan_id) && ex.track_mm != null) {
    trk.push({ v: ex.track_mm, arc: !!ex.arc }); if (trk.length > TRK_N) trk.shift();
    trkOver = ex.arc && ex.track_mm > TOL_MM ? trkOver + 1 : 0;
    if (ex.arc) {                                   // 수치·칩은 아크 중(용접 품질 구간)만 — 빠른 관절 이동 중 오차는 회색 선으로만
      if (trkMax.pid !== ex.plan_id) Object.assign(trkMax, { pid: ex.plan_id, v: 0 });
      trkMax.v = Math.max(trkMax.v, ex.track_mm);
      $('#trk-val').textContent = `${ex.track_mm.toFixed(2)} mm${ex.speed_mm_s != null ? ` · ${ex.speed_mm_s} mm/s` : ''}`;
      const ct = $('#chip-track'); ct.textContent = `추종 ${ex.track_mm.toFixed(2)} mm`;
      ct.className = 'chip ' + (ex.track_mm > TOL_MM ? 'bad' : 'on');
    }
    if (trkOver > 12 && trkAlarmPid !== ex.plan_id) { trkAlarmPid = ex.plan_id; sys(`⚠ 추종 오차 경보: 아크 중 ${ex.track_mm.toFixed(2)} mm (허용 ${TOL_MM} mm) — 계획 ${ex.plan_id}`); }
    if (ex.seam != null && ex.seam >= 0) $('#hud-target').textContent += ` · 용접선 ${ex.seam + 1}/${ex.n_seams} · 남은 ${ex.remain_s}s`;
    drawTrk();
  } else if (!ex && trkMax.pid) { const ct = $('#chip-track'); ct.textContent = `추종 최대 ${trkMax.v.toFixed(2)} mm`; ct.className = 'chip ' + (trkMax.v > TOL_MM ? 'warn' : ''); $('#trk-val').textContent = `아크 중 최대 ${trkMax.v.toFixed(2)} mm`; }
  if (prevEx && !ex && !isMotionOnly(prevEx.plan_id) && prevEx.k >= prevEx.n - 5) { flow.executed = basePid(prevEx.plan_id); renderFlow(); }
  prevEx = ex;
  if (lastPlan && (ex || prevEx === null)) renderSeams(ex);
}

// 비드 히트맵: 검사의 비드 점별 '계획 대비 편차'를 초록(0) → 노랑(0.5) → 빨강(≥1 mm)
const heatMesh = new THREE.InstancedMesh(new THREE.SphereGeometry(1, 8, 6), new THREE.MeshBasicMaterial(), 1000);
heatMesh.count = 0; heatMesh.visible = false; heatMesh.frustumCulled = false;
heatMesh.instanceColor = new THREE.InstancedBufferAttribute(new Float32Array(1000 * 3), 3);
scene.add(heatMesh);
const _hc = new THREE.Color(), H0 = new THREE.Color(0x3ddc84), H1 = new THREE.Color(0xffcc4d), H2 = new THREE.Color(0xff5468);
function showHeat(heat) {
  heatMesh.count = Math.min(heat.length, 1000);
  for (let i = 0; i < heatMesh.count; i++) {
    const [x, y, z, d] = heat[i], t = Math.min(1, d / TOL_MM);
    if (t < 0.5) _hc.copy(H0).lerp(H1, t * 2); else _hc.copy(H1).lerp(H2, (t - 0.5) * 2);
    _m4.makeScale(0.0021, 0.0021, 0.0021); _m4.setPosition(x, y, z + 0.0006);
    heatMesh.setMatrixAt(i, _m4); heatMesh.setColorAt(i, _hc);
  }
  heatMesh.instanceMatrix.needsUpdate = true; heatMesh.instanceColor.needsUpdate = true;
  setHeat(true);
}
function setHeat(on) { heatMesh.visible = !!on && heatMesh.count > 0; beadMesh.visible = !heatMesh.visible; $('#heat-legend').hidden = !heatMesh.visible; }
renderFlow();

window.__wb = { scene, beadMesh, robots: () => robots, camera };   // 디버그/자동 테스트용

// LLM 상태
async function pollLLM() {
  try { const s = await api('/api/llm/health'); $('#chip-llm').className = 'chip ' + (s.ok ? 'on' : 'bad'); $('#chip-llm').textContent = s.ok ? `LLM ${s.model || ''}` : 'LLM 꺼짐'; }
  catch { $('#chip-llm').className = 'chip warn'; $('#chip-llm').textContent = 'LLM ?'; }
}

// ------------------------------------------------------------------ 시작
(async () => {
  model = await api('/api/model');
  buildTable(model.table);
  buildMarkers(model.markers);
  const solid = (g) => new THREE.MeshStandardMaterial({ color: new THREE.Color(g.rgba[0], g.rgba[1], g.rgba[2]), roughness: 0.55, metalness: 0.1 });
  const real = () => new THREE.MeshStandardMaterial({ color: 0x4f8cff, transparent: true, opacity: 0.45, depthWrite: false });
  const ghost = () => new THREE.MeshStandardMaterial({ color: 0xff8a1f, transparent: true, opacity: 0.32, depthWrite: false, emissive: 0x552200 });
  buildRobot('twin', solid);
  buildRobot('real', real, false);
  buildRobot('ghost', ghost, false);
  buildWorkpiece(model.workpiece);
  try {                                               // 새로 열어도 현재 배치의 마지막 계획(면별 용접선·제외 면)을 보인다
    const st0 = await api('/api/status');
    const pl0 = (st0.plans || []).filter((p) => p.wp_version === st0.wp_version).slice(-1)[0];
    if (pl0) await loadPlan(pl0.plan_id);
  } catch { /* 계획 없음 */ }
  resize(); connectWS(); pollLLM(); setInterval(pollLLM, 10000); loadTools();
  sys('WeldBot 준비 완료. 용접 작업을 자연어로 지시하세요.');
})();

(function loop() {
  requestAnimationFrame(loop);
  stepPreview(); beadCool(); controls.update(); renderer.render(scene, camera);
})();
