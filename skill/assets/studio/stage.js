// Scene bounds & meshes ---------------------------------------------------------------------
let minB = [Infinity, Infinity, Infinity], maxB = [-Infinity, -Infinity, -Infinity];
const partMeshes = DATA.parts.map(p => {
  // Cutouts are hidden at first and must not move the camera.
  if (p.layer !== 'cut') for (let i = 0; i < p.v.length; i += 3)
    for (let k = 0; k < 3; k++) { minB[k] = Math.min(minB[k], p.v[i+k]); maxB[k] = Math.max(maxB[k], p.v[i+k]); }
  return {
    part: p,
    gpu: buildTriMesh(p.v, p.f, hexRgb(p.color)),
    edgesDark: p.ec ? buildEdgeVao(p.e, [0.10, 0.10, 0.09]) : null,
    edgesTerra: p.ec ? buildEdgeVao(p.e, [0.85, 0.47, 0.34]) : null,
  };
});
if (!Number.isFinite(minB[0])) { minB = [-30,-30,0]; maxB = [30,30,25]; }
const center = [0,1,2].map(k => (minB[k] + maxB[k]) / 2);
// Height of the desk in CAD coordinates: the lowest real part, as in the physics engine.
const solidParts = DATA.parts.filter(p => p.process !== 'reference');
const floorZ = Math.min(...(solidParts.length ? solidParts : DATA.parts).map(p => p.bounds[0][2]), Infinity);
const deskShift = Number.isFinite(floorZ) ? -floorZ : 0;
const radius = Math.max(20, Math.hypot(maxB[0]-minB[0], maxB[1]-minB[1], maxB[2]-minB[2]) * 0.62);

// Claude-style dark architectural grid + warm terracotta X/Y axes with tick marks
function buildClaudeGrid(halfSize, step) {
  const pts = [], cols = [];
  const n = Math.ceil(halfSize / step), lim = n * step;
  for (let i = -n; i <= n; i++) {
    const p = i * step;
    const isAxis = i === 0;
    const c = isAxis ? [0.78, 0.42, 0.30] : [0.22, 0.22, 0.21];
    pts.push(-lim, p, 0, lim, p, 0, p, -lim, 0, p, lim, 0);
    for (let k=0;k<4;k++) cols.push(...c);
    if (!isAxis) {
      // Subtle axis tick marks
      const tk = step * 0.14;
      pts.push(p, -tk, 0, p, tk, 0, -tk, p, 0, tk, p, 0);
      for (let k=0;k<4;k++) cols.push(0.78, 0.42, 0.30);
    }
  }
  return makeVao(new Float32Array(pts), new Float32Array(pts.length).fill(1), new Float32Array(cols));
}
const gridStep = Math.max(10, Math.pow(10, Math.floor(Math.log10(radius / 2.2))));
const claudeGrid = buildClaudeGrid(radius * 3.2, gridStep);

// Sunlit wood desk plane & Ø22.6mm scale reference coin (Try it tab)
function buildQuad(x0, y0, x1, y1, z, rgb) {
  const pos = new Float32Array([x0,y0,z, x1,y0,z, x1,y1,z, x0,y0,z, x1,y1,z, x0,y1,z]);
  const nor = new Float32Array([0,0,1, 0,0,1, 0,0,1, 0,0,1, 0,0,1, 0,0,1]);
  const col = new Float32Array(18);
  for (let i=0;i<6;i++){ col[i*3]=rgb[0]; col[i*3+1]=rgb[1]; col[i*3+2]=rgb[2]; }
  return makeVao(pos, nor, col);
}
const deskPlane = buildQuad(center[0]-radius*9, center[1]-radius*9, center[0]+radius*9, center[1]+radius*9, 0, [0.7,0.58,0.44]);

// Ø22.6mm metallic reference coin placed next to the object
function buildCoin(cx, cy, r = 11.3, h = 1.75) {
  const segs = 36, verts = [], faces = [];
  verts.push(cx, cy, 0, cx, cy, h);
  for (let i=0;i<segs;i++) {
    const a = i * Math.PI * 2 / segs;
    verts.push(cx + r*Math.cos(a), cy + r*Math.sin(a), 0, cx + r*Math.cos(a), cy + r*Math.sin(a), h);
  }
  for (let i=0;i<segs;i++) {
    const b0 = 2 + i*2, t0 = b0+1, b1 = 2 + ((i+1)%segs)*2, t1 = b1+1;
    faces.push(1, t0, t1, 0, b1, b0, b0, b1, t1, b0, t1, t0);
  }
  return buildTriMesh(new Float32Array(verts), new Uint16Array(faces), [0.68, 0.70, 0.72]);
}
const refCoinPos = [minB[0] - 20, minB[1] + 14, 3.0];
const refCoin = buildCoin(refCoinPos[0], refCoinPos[1]);

// Detect 3D gadget touchscreen part (e.g., `tft_screen`) and build live textured display quad
// The plug that a display is wired to carries its name too (comp_J_TFT), and so does what holds the display.
const NO_DISPLAY = /(^|_)J[_0-9]|^(port|cut)_|header|hdr|conn|socket|jst|fpc|bezel|frame|holder|bracket|mount|stand|case|cover|screw/i;
const DISPLAY_MIN_MM = [10, 5]; // long and short side. The smallest common OLED module (0.49") has 14 × 8
const isDisplay = p => {
  if (!/tft|screen|oled|lcd|display/i.test(p.id) || NO_DISPLAY.test(p.id) || /header|connector|socket|pin.?hdr/i.test(p.label || '') || !p.bounds) return false;
  const [long, short] = [0, 1].map(k => p.bounds[1][k] - p.bounds[0][k]).sort((a, b) => b - a);
  return long >= DISPLAY_MIN_MM[0] && short >= DISPLAY_MIN_MM[1];
};
const screenPart = DATA.parts.find(isDisplay) || null;
const screenQuad = (() => {
  if (!screenPart?.bounds) return null;
  const [[x0, y0, _z0], [x1, y1, z1]] = screenPart.bounds;
  const inset = Math.min(0.7, (x1 - x0) * 0.03, (y1 - y0) * 0.03);
  const ax = x0 + inset, bx = x1 - inset, ay = y0 + inset, by = y1 - inset, z = z1 + 0.14;
  const pos = new Float32Array([ax,ay,z, bx,ay,z, bx,by,z, ax,ay,z, bx,by,z, ax,by,z]);
  const uv = new Float32Array([0,1, 1,1, 1,0, 0,1, 1,0, 0,0]);
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  const pb = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, pb); gl.bufferData(gl.ARRAY_BUFFER, pos, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
  const ub = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, ub); gl.bufferData(gl.ARRAY_BUFFER, uv, gl.STATIC_DRAW);
  gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1, 2, gl.FLOAT, false, 0, 0);
  gl.bindVertexArray(null);
  return { vao, count: 6, ax, bx, ay, by, z };
})();

// Markers of an external trajectory: one unit sphere, drawn once per marker with its own place, radius and color.
const markerSphere = (() => {
  const around = 12, up = 8, verts = [], faces = [];
  for (let i = 0; i <= up; i++) for (let k = 0; k < around; k++) {
    const lat = Math.PI * i / up, lon = 2 * Math.PI * k / around;
    verts.push(Math.sin(lat) * Math.cos(lon), Math.sin(lat) * Math.sin(lon), -Math.cos(lat));
  }
  for (let i = 0; i < up; i++) for (let k = 0; k < around; k++) {
    const a = i * around + k, b = i * around + (k + 1) % around;
    faces.push(a, b, b + around, a, b + around, a + around);
  }
  const pos = new Float32Array(faces.flatMap(n => verts.slice(n * 3, n * 3 + 3)));
  const sphere = makeVao(pos, pos, new Float32Array(pos.length));
  // Without its own array the color comes from gl.vertexAttrib3f.
  gl.bindVertexArray(sphere.vao); gl.disableVertexAttribArray(2); gl.bindVertexArray(null);
  return sphere;
})();
const MARKER_COLOR = '#f59e0b';
const markerRgb = new Map();
function markerColor(hex) {
  const key = /^#[0-9a-f]{6}$/i.test(hex) ? hex : MARKER_COLOR;
  if (!markerRgb.has(key)) markerRgb.set(key, hexRgb(key));
  return markerRgb.get(key);
}
function drawMarkers(vp, markers) {
  gl.uniform1i(U.mode, 0); gl.uniform1f(U.alpha, 1); gl.uniform1f(U.boost, 0); gl.uniform4f(U.tint, 0, 0, 0, 0);
  gl.bindVertexArray(markerSphere.vao);
  for (const { pos: [x, y, z], r, c } of markers) {
    const model = new Float32Array([r,0,0,0, 0,r,0,0, 0,0,r,0, x,y,z + deskShift,1]);
    gl.uniformMatrix4fv(U.model, false, model);
    gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, model));
    gl.vertexAttrib3f(2, ...markerColor(c));
    gl.drawArrays(gl.TRIANGLES, 0, markerSphere.count);
  }
  gl.bindVertexArray(null);
}
// Where a part is while an external trajectory plays.
function extMatrix(p) {
  const { origin, quat } = extPose(p.id);
  return M4.fromPose([origin[0], origin[1], origin[2] + deskShift], quat);
}

// PEI 3D Print Bed (Build it tab)
const bedW = DATA.machine?.bed?.[0] || 256, bedD = DATA.machine?.bed?.[1] || 256;
const peiBed = buildQuad(0, 0, bedW, bedD, -0.2, [0.74, 0.66, 0.50]);
const peiFrame = buildQuad(-8, -8, bedW + 8, bedD + 8, -1.6, [0.18, 0.19, 0.21]);

// Dynamic line buffer (Measure / Tether / Multi-plate filament paths)
let dynLineCap = 48 * 3;
const dynLineVao = gl.createVertexArray();
gl.bindVertexArray(dynLineVao);
const dynPosBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, dynPosBuf);
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap), gl.DYNAMIC_DRAW);
gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
const dynNorBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, dynNorBuf);
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap).fill(1), gl.STATIC_DRAW);
gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 0, 0);
const dynColBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, dynColBuf);
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap), gl.DYNAMIC_DRAW);
gl.enableVertexAttribArray(2); gl.vertexAttribPointer(2, 3, gl.FLOAT, false, 0, 0);
gl.bindVertexArray(null);

// Stress GPU cache --------------------------------------------------------------------------
const stressCache = new Map();
let exaggerateBending = true;
// Cap exaggerated deflection to ~15% of part diagonal so large deflections stay legible instead of looking snapped.
const bendFactor = (st) => {
  if (!st || !st.v || !st.d || !st.v.length) return 6.0;
  if (st._maxBendScale == null) {
    let mnX = 1e9, mnY = 1e9, mnZ = 1e9, mxX = -1e9, mxY = -1e9, mxZ = -1e9, maxD = 0;
    for (let i = 0; i < st.v.length; i += 3) {
      const x = st.v[i], y = st.v[i + 1], z = st.v[i + 2];
      if (x < mnX) mnX = x; if (x > mxX) mxX = x;
      if (y < mnY) mnY = y; if (y > mxY) mxY = y;
      if (z < mnZ) mnZ = z; if (z > mxZ) mxZ = z;
      const dm = Math.hypot(st.d[i], st.d[i + 1], st.d[i + 2]);
      if (dm > maxD) maxD = dm;
    }
    const span = Math.hypot(mxX - mnX, mxY - mnY, mxZ - mnZ) || 1;
    st._maxBendScale = maxD > 1e-6 ? Math.min(6.0, (span * 0.15) / maxD) : 6.0;
  }
  return st._maxBendScale;
};
const bendScale = (st) => exaggerateBending ? bendFactor(st) : 0.0;
// Stress of the reddest color. It is below the peak, so that a single hot corner does not leave everything else blue.
const colorTop = st => Math.max(st.p95 * 1.35, st.peak * 0.55, 0.01);
function getStressGpu(st) {
  const key = st.id + ':' + (exaggerateBending ? '6' : '0');
  if (stressCache.has(key)) return stressCache.get(key);
  const scale = bendScale(st);
  const vmax = colorTop(st);
  const def = new Float32Array(st.v.length);
  for (let i=0;i<st.v.length;i++) def[i] = st.v[i] + st.d[i] * scale;
  const fCols = Array.from(st.s, val => jetColor(val / vmax));
  const gpu = buildTriMesh(def, st.f, fCols);
  const edges = st.ec ? buildEdgeVao(st.e, [0.12, 0.14, 0.18]) : null;
  const entry = { gpu, edges };
  stressCache.set(key, entry);
  return entry;
}

// Web Audio mechanical gear tick (Try it) ---------------------------------------------------
let audioCtx = null, soundOn = true, lastTickIdx = 0;
function playClick() {
  if (!soundOn) return;
  try {
    if (!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)();
    if (audioCtx.state === 'suspended') audioCtx.resume();
    const osc = audioCtx.createOscillator(), g = audioCtx.createGain();
    osc.type = 'triangle';
    osc.frequency.setValueAtTime(520 + Math.random() * 90, audioCtx.currentTime);
    osc.frequency.exponentialRampToValueAtTime(160, audioCtx.currentTime + 0.018);
    g.gain.setValueAtTime(0.035, audioCtx.currentTime);
    g.gain.exponentialRampToValueAtTime(0.0001, audioCtx.currentTime + 0.02);
    osc.connect(g); g.connect(audioCtx.destination);
    osc.start(); osc.stop(audioCtx.currentTime + 0.022);
  } catch {}
}

