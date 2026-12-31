'use strict';
const DATA = JSON.parse(document.getElementById('scene-data').textContent);
const canvas = document.getElementById('gl');
const gl = canvas.getContext('webgl2', { antialias: true, alpha: false, preserveDrawingBuffer: true });
if (!gl) {
  document.getElementById('stage').innerHTML = '<div style="padding:32px;text-align:center">WebGL 2 is not available.</div>';
  throw new Error('No WebGL 2');
}

// Decode compact Base64 typed arrays
function b64Bytes(s) {
  const bin = atob(s), u8 = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return u8.buffer;
}
function decF32(s) { return s ? new Float32Array(b64Bytes(s)) : new Float32Array(0); }
function decIdx(s, bytes) {
  const buf = b64Bytes(s);
  return bytes === 2 ? new Uint16Array(buf) : new Uint32Array(buf);
}

for (const p of DATA.parts) {
  p.v = decF32(p.vb);
  p.f = decIdx(p.fb, p.fi);
  p.e = decF32(p.eb);
}
for (const st of DATA.studies || []) {
  st.v = decF32(st.vb);
  st.d = decF32(st.db);
  st.f = decIdx(st.fb, st.fi);
  st.s = decF32(st.sb);
  st.e = decF32(st.eb);
}

document.getElementById('ver-pill').textContent = DATA.version || 'v1';
document.getElementById('doc-title').textContent = document.getElementById('doc-title').title = DATA.title;
const JAPANESE = document.documentElement.lang === 'ja';
const T = (ja, en) => JAPANESE ? ja : en;
// Short words that several places show or replace while the page runs.
const WORDS_JA = {
  Travel: '移動量', Angle: '角度', Speed: '速さ', Force: '力', Torque: 'トルク', Grab: 'つかむ力', Drive: '入力', Driven: '出力',
  Tilt: '傾き', Contact: '接触', Impact: '衝撃', Gravity: '重力', Auto: '自動', Stop: '停止', Flick: 'はじく', Drop: '落とす',
  Pause: '一時停止', Resume: '再開', Restart: '戻す',
};
const ui = word => T(WORDS_JA[word] || word, word);
const count = (n, one, ja) => T(`${n} ${ja}`, `${n} ${one}${n === 1 ? '' : 's'}`);
if (JAPANESE) {
  for (const [id, text] of [['ann-text', 'タップでピン、なぞって線を描く'], ['btn-ann-done', '完了'], ['np-cancel', 'やめる'], ['np-send', '保存'], ['np-keys', 'Enter で保存']]) document.getElementById(id).textContent = text;
  document.getElementById('np-input').placeholder = '例: ここの角を丸く';
  document.getElementById('np-input').setAttribute('aria-label', '修正メモ');
  document.getElementById('pin-clear').title = 'ピンを隠す（メモは残ります）';
  document.getElementById('pin-clear').setAttribute('aria-label', 'ピンを隠す');
}
if (!DATA.liveServer) {
  document.getElementById('np-send').textContent = T('メモをコピー', 'Copy note');
  document.getElementById('np-keys').textContent = T('Enter でコピー', 'Enter copies');
}

// Per visit and per project. Private windows and embedded pages may refuse the storage.
const STORE_SCOPE = DATA.projectId || DATA.title;
function recall(key, fallback) {
  try { return JSON.parse(sessionStorage.getItem(`${key}:${STORE_SCOPE}`)) ?? fallback; } catch { return fallback; }
}
function remember(key, value) {
  try { sessionStorage.setItem(`${key}:${STORE_SCOPE}`, JSON.stringify(value)); } catch { /* It is only lost after a reload. */ }
}

const ESC = { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' };
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ESC[c]);
const REDUCED = window.matchMedia('(prefers-reduced-motion: reduce)');

// Reference layers, shared by every tab --------------------------------------------------------
const LAYERS = [['pcb', 'PCB'], ['comp', 'Components'], ['port', 'Ports'], ['cut', 'Cutouts'], ['other', 'Other references']];
const layerOn = { pcb: true, comp: true, port: true, cut: false, other: true };
function layerOf(p) {
  if (p.process !== 'reference') return null;
  if (p.id === 'pcb') return 'pcb';
  for (const k of ['comp', 'port', 'cut']) if (p.id.startsWith(k + '_')) return k;
  return 'other';
}
for (const p of DATA.parts) {
  p.layer = layerOf(p);
  if (p.layer === 'cut') p.color = '#d97757';
}

// Vector / Quaternion / Matrix math ---------------------------------------------------------
const V3 = {
  add: (a, b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]],
  sub: (a, b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]],
  scale: (a, s) => [a[0]*s, a[1]*s, a[2]*s],
  dot: (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2],
  cross: (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]],
  len: a => Math.hypot(a[0], a[1], a[2]),
  norm: a => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0]/l, a[1]/l, a[2]/l]; },
};
const Q = {
  norm: q => { const l = Math.hypot(q[0],q[1],q[2],q[3]) || 1; return [q[0]/l,q[1]/l,q[2]/l,q[3]/l]; },
  mul: (a, b) => [
    a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
    a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0],
  ],
  conj: q => [q[0], -q[1], -q[2], -q[3]],
  rot(q, v) {
    const [w,x,y,z] = q;
    const tx=2*(y*v[2]-z*v[1]), ty=2*(z*v[0]-x*v[2]), tz=2*(x*v[1]-y*v[0]);
    return [v[0]+w*tx+(y*tz-z*ty), v[1]+w*ty+(z*tx-x*tz), v[2]+w*tz+(x*ty-y*tx)];
  },
  tiltDeg: q => Math.acos(Math.max(-1, Math.min(1, 1 - 2*(q[1]*q[1] + q[2]*q[2])))) * 180 / Math.PI,
};
const M4 = {
  ident: () => new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]),
  mul(a, b) {
    const o = new Float32Array(16);
    for (let c=0;c<4;c++) for (let r=0;r<4;r++)
      o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];
    return o;
  },
  persp(fov, aspect, near, far) {
    const f=1/Math.tan(fov/2), nf=1/(near-far);
    return new Float32Array([f/aspect,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
  },
  lookAt(eye, tgt, up) {
    const z=V3.norm(V3.sub(eye,tgt)), x=V3.norm(V3.cross(up,z)), y=V3.cross(z,x);
    return new Float32Array([x[0],y[0],z[0],0, x[1],y[1],z[1],0, x[2],y[2],z[2],0, -V3.dot(x,eye),-V3.dot(y,eye),-V3.dot(z,eye),1]);
  },
  fromPose(pos, quat) {
    const [w,x,y,z] = quat;
    const x2=x+x,y2=y+y,z2=z+z, xx=x*x2,xy=x*y2,xz=x*z2, yy=y*y2,yz=y*z2,zz=z*z2, wx=w*x2,wy=w*y2,wz=w*z2;
    return new Float32Array([1-(yy+zz),xy+wz,xz-wy,0, xy-wz,1-(xx+zz),yz+wx,0, xz+wy,yz-wx,1-(xx+yy),0, pos[0],pos[1],pos[2],1]);
  },
  fromRowMajor(rows) {
    // Convert 4x4 row-major matrix (report.json placement) to column-major Float32Array
    const o = new Float32Array(16);
    for (let r=0;r<4;r++) for (let c=0;c<4;c++) o[c*4+r] = rows[r][c];
    return o;
  },
  rotAxis(axis, deg) {
    const a=V3.norm(axis), rad=deg*Math.PI/180, s=Math.sin(rad/2), c=Math.cos(rad/2);
    return M4.fromPose([0,0,0], [c, a[0]*s, a[1]*s, a[2]*s]);
  },
  translate: (x, y, z) => new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, x,y,z,1]),
};
function hexRgb(hex) {
  const c=(hex||'#247572').replace('#','');
  return [parseInt(c.slice(0,2),16)/255, parseInt(c.slice(2,4),16)/255, parseInt(c.slice(4,6),16)/255];
}
function jetColor(t) {
  t = Math.max(0, Math.min(1, t));
  const s = [[0,[0.18,0.34,0.78]],[0.25,[0.08,0.68,0.82]],[0.5,[0.2,0.78,0.42]],[0.75,[0.94,0.74,0.1]],[1,[0.93,0.28,0.25]]];
  for (let i=1;i<s.length;i++) if (t<=s[i][0]) {
    const u=(t-s[i-1][0])/(s[i][0]-s[i-1][0]), a=s[i-1][1], b=s[i][1];
    return [a[0]+(b[0]-a[0])*u, a[1]+(b[1]-a[1])*u, a[2]+(b[2]-a[2])*u];
  }
  return s[4][1];
}
const JET_CSS = `linear-gradient(90deg, ${[0, 0.25, 0.5, 0.75, 1].map(t => `rgb(${jetColor(t).map(c => Math.round(c * 255))})`).join(', ')})`;

// Motion kinematics -------------------------------------------------------------------------
function motionTransform(m, t) {
  if (!m || (!m.degrees && !m.frames && !(m.slide && m.slide.some(x => x !== 0)))) return M4.ident();
  let deg = 0, shift = [0, 0, 0];
  if (m.frames && m.frames.length >= 2) {
    const f = m.frames; let i = 1;
    while (i < f.length - 1 && f[i][0] < t) i++;
    const u = Math.max(0, Math.min(1, (t - f[i-1][0]) / Math.max(1e-6, f[i][0] - f[i-1][0])));
    const mix = k => f[i-1][k] + (f[i][k] - f[i-1][k]) * u;
    deg = mix(1); shift = [mix(2), mix(3), mix(4)];
  } else {
    deg = (m.degrees || 0) * t;
    shift = (m.slide || [0,0,0]).map(x => x * t);
  }
  const pv = m.pivot || [0,0,0], ax = m.axis || [0,0,1];
  return M4.mul(
    M4.translate(shift[0]+pv[0], shift[1]+pv[1], shift[2]+pv[2]),
    M4.mul(M4.rotAxis(ax, deg), M4.translate(-pv[0], -pv[1], -pv[2]))
  );
}
function matPt(m, p) {
  return [m[0]*p[0]+m[4]*p[1]+m[8]*p[2]+m[12], m[1]*p[0]+m[5]*p[1]+m[9]*p[2]+m[13], m[2]*p[0]+m[6]*p[1]+m[10]*p[2]+m[14]];
}
function invRigidPt(mat, p) {
  const dx=p[0]-mat[12], dy=p[1]-mat[13], dz=p[2]-mat[14];
  return [mat[0]*dx+mat[1]*dy+mat[2]*dz, mat[4]*dx+mat[5]*dy+mat[6]*dz, mat[8]*dx+mat[9]*dy+mat[10]*dz];
}
function invRigidDir(mat, d) {
  return [mat[0]*d[0]+mat[1]*d[1]+mat[2]*d[2], mat[4]*d[0]+mat[5]*d[1]+mat[6]*d[2], mat[8]*d[0]+mat[9]*d[1]+mat[10]*d[2]];
}

// WebGL 2 Matte Industrial Shader + Wood Tabletop / PEI Bed Shader --------------------------
const VS = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNor;
layout(location=2) in vec3 aCol;
uniform mat4 uMVP;
uniform mat4 uModel;
out vec3 vNor; out vec3 vCol; out vec3 vWorld;
void main() {
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorld = wp.xyz;
  gl_Position = uMVP * vec4(aPos, 1.0);
  vNor = normalize(mat3(uModel) * aNor);
  vCol = aCol;
}`;
const FS = `#version 300 es
precision highp float;
in vec3 vNor; in vec3 vCol; in vec3 vWorld;
uniform float uAlpha;
uniform int uMode; // 0=matte CAD, 1=unlit line, 2=sunlit wood desk, 3=PEI print bed
uniform float uBoost;
uniform vec4 uTint; // xyz=override RGB, w=blend factor (for live 3D emissive RGB LEDs)
uniform vec3 uEye;
uniform vec3 uObjCenter;
uniform float uObjRad;
uniform float uClipZ; // world height in mm above which nothing is drawn; 1e9 = off
uniform float uHand;   // how much of the hand of Try it is there; 0 = no shadow
uniform vec4 uStickA[13], uStickB[13]; // that hand as rounded sticks: place and radius of both ends
out vec4 frag;

float hash(vec2 p){ return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
float noise(vec2 p){
  vec2 i=floor(p), f=fract(p); f=f*f*(3.0-2.0*f);
  return mix(mix(hash(i), hash(i+vec2(1,0)), f.x), mix(hash(i+vec2(0,1)), hash(i+vec2(1,1)), f.x), f.y);
}

const vec3 SUN = normalize(vec3(0.48, -0.58, 0.88));
// Share of the sunlight that gets past the hand. The edge of the shadow gets softer with the distance.
float pastHand(vec3 p) {
  float light = 1.0;
  if (uHand > 0.01) for (int i = 0; i < 13; i++) {
    vec3 a = uStickA[i].xyz - p, ab = uStickB[i].xyz - uStickA[i].xyz;
    float along = dot(ab, SUN), t = clamp((along * dot(a, SUN) - dot(ab, a)) / max(dot(ab, ab) - along * along, 1e-3), 0.0, 1.0);
    vec3 q = a + ab * t;
    float away = max(dot(q, SUN), 0.0), r = mix(uStickA[i].w, uStickB[i].w, t), soft = 2.5 + 0.17 * away;
    light *= 1.0 - (1.0 - smoothstep(-soft, soft, length(q - SUN * away) - r)) * min(1.0, 1.5 * r / soft);
  }
  return mix(1.0, light, uHand);
}

void main() {
  if (vWorld.z > uClipZ) discard;
  if (uMode == 1) { frag = vec4(vCol, uAlpha); return; }
  if (uMode == 4) {
    // Architectural grid with smooth radial depth fade (keeps major axes legible without clutter)
    float r = length(vWorld.xy - uObjCenter.xy) / max(uObjRad * 3.0, 40.0);
    float fade = smoothstep(1.05, 0.25, r);
    frag = vec4(vCol, uAlpha * fade);
    return;
  }
  if (uMode == 5) {
    // Workbench dark charcoal-teal cutting mat with subtle 10mm grid & dot markers
    vec2 p = vWorld.xy;
    vec3 mat = vec3(0.11, 0.14, 0.15);
    vec2 g = abs(fract(p / 10.0 - 0.5) - 0.5) / 0.045;
    float line = 1.0 - min(min(g.x, g.y), 1.0);
    vec2 dg = abs(fract(p / 50.0 - 0.5) - 0.5) / 0.06;
    float major = 1.0 - min(min(dg.x, dg.y), 1.0);
    mat = mix(mat, vec3(0.20, 0.27, 0.28), line * 0.35 + major * 0.35);
    float d = length(vWorld.xy - uObjCenter.xy) / max(uObjRad * 1.15, 10.0);
    mat *= mix(0.76, 1.0, smoothstep(0.35, 1.15, d));
    frag = vec4(mat, 1.0);
    return;
  }
  // Behind a cut only back faces are visible. One flat color makes them read as a solid section.
  if (uMode == 0 && uClipZ < 1e8 && !gl_FrontFacing) { frag = vec4(vCol * 0.72 + 0.12, uAlpha); return; }
  if (uMode == 2) {
    // Procedural sunlit warm oak desk + softer window-blind light + soft object AO shadow
    vec2 p = vWorld.xy * 0.013;
    float grain = noise(vec2(p.x * 1.3, p.y * 12.0 + noise(p * 2.5) * 1.8));
    float plank = smoothstep(0.0, 0.018, abs(fract(p.y * 1.6) - 0.5));
    vec3 wood = mix(vec3(0.60, 0.49, 0.38), vec3(0.72, 0.61, 0.48), grain) * (0.96 + 0.04 * plank);
    // Gentle sunlit streaks (quieter contrast so dark gears & fins stand out sharply)
    float blind = smoothstep(-0.30, 0.60, sin((vWorld.x * 0.024 + vWorld.y * 0.038) * 1.5));
    wood *= mix(0.84, 1.05, blind);
    // Soft contact shadow under the CAD assembly
    float d = length(vWorld.xy - uObjCenter.xy) / max(uObjRad * 1.12, 10.0);
    float shadow = smoothstep(0.42, 1.25, d);
    wood *= mix(0.72, 1.0, shadow) * mix(vec3(0.62, 0.55, 0.51), vec3(1.0), pastHand(vWorld));
    float edgeFade = smoothstep(uObjRad * 6.8, uObjRad * 2.0, length(vWorld.xy - uObjCenter.xy));
    frag = vec4(mix(vec3(0.22, 0.18, 0.15), wood, edgeFade), 1.0);
    return;
  }
  if (uMode == 3) {
    // Textured golden-tan PEI 3D printer build plate
    vec2 p = vWorld.xy;
    float speck = hash(floor(p * 2.5)) * 0.04;
    vec3 pei = vec3(0.74, 0.66, 0.50) + speck;
    vec2 g = abs(fract(p / 20.0 - 0.5) - 0.5) / 0.045;
    float gridLine = 1.0 - min(min(g.x, g.y), 1.0);
    pei = mix(pei, vec3(0.48, 0.43, 0.34), gridLine * 0.22);
    frag = vec4(pei, 1.0);
    return;
  }
  // Matte industrial CAD shading (soft key + cool fill + rim + warm bounce; dark parts stay legible)
  vec3 n = normalize(vNor);
  vec3 view = normalize(uEye - vWorld);
  vec3 l2 = normalize(vec3(-0.72, 0.45, 0.42));
  float sun = mix(0.35, 1.0, pastHand(vWorld));
  float diff1 = (max(dot(n, SUN), 0.0) * 0.54 + max(dot(-n, SUN), 0.0) * 0.14) * sun;
  float diff2 = max(dot(n, l2), 0.0) * 0.26;
  float hemi = 0.37 + 0.15 * n.z;
  vec3 h = normalize(SUN + view);
  float spec = pow(max(dot(n, h), 0.0), 28.0) * 0.09 * sun;
  vec3 baseCol = mix(vCol, uTint.rgb, uTint.a);
  vec3 col = baseCol * (hemi + diff1 + diff2) + vec3(spec + uBoost) + uTint.rgb * (uTint.a * 0.42);
  if (uClipZ < 1e8) {
    float layerBand = 0.96 + 0.04 * sin(vWorld.z * 9.0);
    col = col * layerBand;
    col = mix(col, vec3(1.0, 0.62, 0.42), 0.78 * step(uClipZ - vWorld.z, 0.55));
  }
  frag = vec4(pow(clamp(col, 0.0, 1.0), vec3(0.96)), uAlpha);
}`;

function compile(type, src) {
  const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s);
  if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(s));
  return s;
}
const prog = gl.createProgram();
gl.attachShader(prog, compile(gl.VERTEX_SHADER, VS));
gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, FS));
gl.linkProgram(prog);
const U = {
  mvp: gl.getUniformLocation(prog, 'uMVP'),
  model: gl.getUniformLocation(prog, 'uModel'),
  alpha: gl.getUniformLocation(prog, 'uAlpha'),
  mode: gl.getUniformLocation(prog, 'uMode'),
  boost: gl.getUniformLocation(prog, 'uBoost'),
  tint: gl.getUniformLocation(prog, 'uTint'),
  eye: gl.getUniformLocation(prog, 'uEye'),
  oc: gl.getUniformLocation(prog, 'uObjCenter'),
  orad: gl.getUniformLocation(prog, 'uObjRad'),
  clip: gl.getUniformLocation(prog, 'uClipZ'),
  hand: gl.getUniformLocation(prog, 'uHand'),
  stickA: gl.getUniformLocation(prog, 'uStickA'),
  stickB: gl.getUniformLocation(prog, 'uStickB'),
};

// Dedicated WebGL 2 Textured Quad Shader for Live 3D Gadget Touchscreen / OLED Display
const SCREEN_VS = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec2 aUv;
uniform mat4 uMVP;
out vec2 vUv;
void main(){ vUv = aUv; gl_Position = uMVP * vec4(aPos, 1.0); }`;
const SCREEN_FS = `#version 300 es
precision highp float;
in vec2 vUv;
uniform sampler2D uTex;
uniform float uBright;
out vec4 frag;
void main(){
  vec3 c = texture(uTex, vUv).rgb * uBright;
  // Subtle anti-glare glass specular diagonal sweep
  float sheen = smoothstep(0.62, 0.96, vUv.x * 0.55 + (1.0 - vUv.y) * 0.45) * 0.045;
  frag = vec4(clamp(c + vec3(sheen), 0.0, 1.0), 1.0);
}`;
const screenProg = gl.createProgram();
gl.attachShader(screenProg, compile(gl.VERTEX_SHADER, SCREEN_VS));
gl.attachShader(screenProg, compile(gl.FRAGMENT_SHADER, SCREEN_FS));
gl.linkProgram(screenProg);
const SU = {
  mvp: gl.getUniformLocation(screenProg, 'uMVP'),
  tex: gl.getUniformLocation(screenProg, 'uTex'),
  bright: gl.getUniformLocation(screenProg, 'uBright'),
};
const screenTex = gl.createTexture();
let screenTexReady = false;
function upload3dScreenPng(dataUrl) {
  if (!dataUrl) return;
  const img = new Image();
  img.onload = () => {
    gl.bindTexture(gl.TEXTURE_2D, screenTex);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, img);
    screenTexReady = true;
  };
  img.src = dataUrl;
}

function makeVao(pos, nor, col) {
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  const mk = (loc, arr) => {
    const b = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, b);
    gl.bufferData(gl.ARRAY_BUFFER, arr, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, 3, gl.FLOAT, false, 0, 0);
    return b;
  };
  mk(0, pos); mk(1, nor); mk(2, col);
  gl.bindVertexArray(null);
  return { vao, count: pos.length / 3 };
}

function buildTriMesh(verts, faces, faceColsOrRgb) {
  const nTri = faces.length / 3;
  const pos = new Float32Array(nTri * 9), nor = new Float32Array(nTri * 9), col = new Float32Array(nTri * 9);
  const perFace = Array.isArray(faceColsOrRgb[0]);
  for (let i = 0; i < nTri; i++) {
    const i0 = faces[i*3]*3, i1 = faces[i*3+1]*3, i2 = faces[i*3+2]*3;
    const ax=verts[i0],ay=verts[i0+1],az=verts[i0+2], bx=verts[i1],by=verts[i1+1],bz=verts[i1+2], cx=verts[i2],cy=verts[i2+1],cz=verts[i2+2];
    let nx=(by-ay)*(cz-az)-(bz-az)*(cy-ay), ny=(bz-az)*(cx-ax)-(bx-ax)*(cz-az), nz=(bx-ax)*(cy-ay)-(by-ay)*(cx-ax);
    const l = Math.hypot(nx, ny, nz) || 1; nx/=l; ny/=l; nz/=l;
    const rgb = perFace ? faceColsOrRgb[i] : faceColsOrRgb;
    const o = i * 9;
    pos[o]=ax;pos[o+1]=ay;pos[o+2]=az; pos[o+3]=bx;pos[o+4]=by;pos[o+5]=bz; pos[o+6]=cx;pos[o+7]=cy;pos[o+8]=cz;
    for (let k=0;k<3;k++) {
      nor[o+k*3]=nx;nor[o+k*3+1]=ny;nor[o+k*3+2]=nz;
      col[o+k*3]=rgb[0];col[o+k*3+1]=rgb[1];col[o+k*3+2]=rgb[2];
    }
  }
  return makeVao(pos, nor, col);
}

function buildEdgeVao(edgeFloats, rgb) {
  const n = edgeFloats.length / 3;
  const nor = new Float32Array(n * 3).fill(1);
  const col = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) { col[i*3]=rgb[0]; col[i*3+1]=rgb[1]; col[i*3+2]=rgb[2]; }
  return makeVao(edgeFloats, nor, col);
}

