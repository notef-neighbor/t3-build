// Mesh, bones and skin of the hand in Try it. The asset comes from scripts/hand_sculptor. Its origin is the middle
// between the pads of thumb and index finger, +z points out of the model, lengths are mm of a life-size hand.
const HAND = JSON.parse(document.getElementById('hand-mesh').textContent);
const HAND_BONES = 17, HAND_FOREARM = 1;
const HAND_WIDEST = HAND.rig.gaps[HAND.rig.gaps.length - 1];
// Small models get a slightly smaller hand, so that it does not hide them. Life size is 1.
const handScale = Math.max(0.74, Math.min(0.96, 0.58 + radius / 420));

// Its lists, decoded once for the 3D kernel, which keeps the hand and moves its joints: scripts/t3_kernel/src/hand.rs, rig.rs.
let handMesh = null;
function openHand() {
  const i16 = s => new Int16Array(b64Bytes(s)), u8 = s => new Uint8Array(b64Bytes(s));
  const { count, points, index } = T3Kernel.openHand({ n: HAND.n, vs: HAND.vs, rig: HAND.rig, pos: i16(HAND.vb), nor: i16(HAND.nb), weights: u8(HAND.wb), tones: u8(HAND.cb),
    faces: decIdx(HAND.fb, HAND.fi), poses: i16(HAND.rig.poses), probes: decF32(HAND.rig.probes) }, handScale, radius, minB);
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, points, gl.STATIC_DRAW);
  // Place, normal, tone, nail and shares as floats, then four bones as bytes: 72 bytes per point.
  for (const [loc, size, at] of [[0, 3, 0], [1, 3, 12], [2, 4, 24], [3, 3, 40], [5, 4, 52]]) { gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, size, gl.FLOAT, false, 72, at); }
  gl.enableVertexAttribArray(4); gl.vertexAttribIPointer(4, 4, gl.UNSIGNED_BYTE, 72, 68);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, index, gl.STATIC_DRAW);
  gl.bindVertexArray(null);
  const floats = new Float32Array(points.buffer), each = f => Array.from({ length: count }, (_, i) => f(i));
  handMesh = { vao, index: [...index], get pos() { return each(i => [...floats.subarray(i * 18, i * 18 + 3)]).flat(); },
    get bones() { return each(i => [0, 1, 2, 3].map(k => [points[i * 72 + 68 + k], floats[i * 18 + 13 + k]]).filter(b => b[1] > 0)); } };
}

const glVec = v => `vec3(${v.map(x => Number(x).toFixed(4)).join(', ')})`;
// The joints of the fingers in the sculpted hand: where the skin folds, along the finger, and out of its back.
const HAND_FOLDS = [2, 5, 8, 11, 14].flatMap((first, f) => [1, 2].map(k => {
  const at = HAND.rig.joints, nail = HAND.rig.nails[f].frame, here = at[first + k], before = V3.norm(V3.sub(here, at[first + k - 1]));
  const dir = V3.norm(V3.add(before, k < 2 ? V3.norm(V3.sub(at[first + 2], here)) : nail.slice(3, 6))), back = nail.slice(6, 9);
  return { here, dir, back: V3.norm(V3.sub(back, V3.scale(dir, V3.dot(back, dir)))) };
}));
const glList = key => `vec3[${HAND_FOLDS.length}](${HAND_FOLDS.map(j => glVec(j[key])).join(', ')})`;
const HAND_VS = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNor;
layout(location=2) in vec4 aTone;
layout(location=3) in vec3 aNail;
layout(location=4) in uvec4 aBone;
layout(location=5) in vec4 aShare;
uniform mat4 uVP;
uniform mat4 uModel;
uniform mat4x3 uBones[${HAND_BONES}];
out vec3 vNor; out vec3 vWorld; out vec3 vRest; out vec4 vTone; out vec3 vNail; out float vArm;
void main() {
  mat4x3 m = aShare.x * uBones[aBone.x] + aShare.y * uBones[aBone.y] + aShare.z * uBones[aBone.z] + aShare.w * uBones[aBone.w];
  vec4 wp = uModel * vec4(m * vec4(aPos, 1.0), 1.0);
  vWorld = wp.xyz;
  vNor = mat3(uModel) * (mat3(m) * aNor);
  vTone = aTone; vNail = aNail; vRest = aPos;
  vArm = dot(aPos - ${glVec(HAND.rig.wrist)}, ${glVec(HAND.rig.arm)}) / ${HAND.rig.armLength.toFixed(1)};
  gl_Position = uVP * wp;
}`;
const HAND_FS = `#version 300 es
precision highp float;
in vec3 vNor; in vec3 vWorld; in vec3 vRest; in vec4 vTone; in vec3 vNail; in float vArm;
uniform vec3 uEye;
uniform float uAlpha;
uniform float uDetail; // 1: near enough to see lines in the skin, 0: none of it is worked out
uniform vec4 uStickA[${HAND.rig.capsules.length}], uStickB[${HAND.rig.capsules.length}]; // the fingers as rounded sticks, as in the matte shader
out vec4 frag;
const int FOLDS = ${HAND_FOLDS.length};
const vec3 FOLD_AT[FOLDS] = ${glList('here')};
const vec3 FOLD_DIR[FOLDS] = ${glList('dir')};
const vec3 FOLD_BACK[FOLDS] = ${glList('back')};
float hash(vec3 p) { p = fract(p * vec3(0.1031, 0.1030, 0.0973)); p += dot(p, p.yxz + 33.33); return fract((p.x + p.y) * p.z); }
float noise(vec3 p) {
  vec3 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
  vec4 a = vec4(hash(i), hash(i + vec3(1, 0, 0)), hash(i + vec3(0, 1, 0)), hash(i + vec3(1, 1, 0)));
  vec4 b = vec4(hash(i + vec3(0, 0, 1)), hash(i + vec3(1, 0, 1)), hash(i + vec3(0, 1, 1)), hash(i + vec3(1, 1, 1)));
  a = mix(a, b, f.z);
  return mix(mix(a.x, a.y, f.x), mix(a.z, a.w, f.x), f.y);
}
// Height of the skin in mm, and how red it is over a joint, at a place of the sculpted hand.
vec2 relief(vec3 p) {
  float h = 0.0, red = 0.0, wave = (noise(p * 0.55) - 0.5) * 1.6;
  for (int i = 0; i < FOLDS; i++) {
    vec3 d = p - FOLD_AT[i];
    float s = dot(d, FOLD_DIR[i]);
    if (abs(s) > 9.0) continue;
    float near = exp(-pow(length(d - FOLD_DIR[i] * s) / 11.0, 4.0)), side = dot(d, FOLD_BACK[i]);
    float back = smoothstep(-1.0, 4.0, side), front = 1.0 - smoothstep(-4.0, 0.0, side);
    s += wave;
    // Behind: several short folds. In front: two close lines, as a finger that bends has them.
    h -= near * (back * 0.11 * exp(-s * s / 14.0) * (0.5 + 0.5 * cos(s * 2.9))
      + front * 0.30 * (exp(-pow((s - 0.9) / 0.42, 2.0)) + 0.7 * exp(-pow((s + 0.9) / 0.38, 2.0))));
    red += near * back * exp(-s * s / 26.0);
  }
  return vec2(h + 0.030 * (noise(p * 2.3) + 0.6 * noise(p * vec3(5.1, 4.7, 5.6))), min(red, 1.0));
}
// Share of the sunlight that gets past the other fingers, not past the one that the place is on.
float pastFingers(vec3 p, vec3 sun) {
  float light = 1.0;
  for (int i = 0; i < ${HAND.rig.capsules.length}; i++) {
    vec3 a = uStickA[i].xyz - p, ab = uStickB[i].xyz - uStickA[i].xyz;
    float along = dot(ab, sun), t = clamp((along * dot(a, sun) - dot(ab, a)) / max(dot(ab, ab) - along * along, 1e-3), 0.0, 1.0);
    vec3 q = a + ab * t;
    float away = dot(q, sun), r = mix(uStickA[i].w, uStickB[i].w, t), soft = 1.2 + 0.14 * max(away, 0.0);
    light *= 1.0 - (1.0 - smoothstep(-soft, soft, length(q - sun * away) - r * 0.92)) * smoothstep(r, r * 1.9, away);
  }
  return light;
}
void main() {
  vec3 n = normalize(vNor), v = normalize(uEye - vWorld), plain = n;
  vec3 l1 = normalize(vec3(0.48, -0.58, 0.88)), l2 = normalize(vec3(-0.72, 0.45, 0.42)); // as in the matte shader
  vec2 skin = vec2(0.0);
  float past = 1.0, mottle = 1.0;
  vec3 sx = dFdx(vWorld), sy = dFdy(vWorld);
  if (uDetail > 0.01) {
    skin = relief(vRest) * uDetail;
    past = mix(1.0, pastFingers(vWorld, l1), uDetail);
    mottle = 1.0 + uDetail * (0.07 * (noise(vRest * 0.16) - 0.5) + 0.05 * (noise(vRest * 1.1) - 0.5));
  }
  // Lines that are finer than a pixel would flicker.
  vec3 r1 = cross(sy, n), r2 = cross(n, sx);
  float dt = dot(sx, r1), fine = 1.0 - smoothstep(0.5, 1.4, length(sx) + length(sy));
  vec3 bent = abs(dt) * n - sign(dt) * (dFdx(skin.x) * r1 + dFdy(skin.x) * r2);
  if (fine * uDetail > 0.0 && dot(bent, bent) > 0.0) n = normalize(mix(n, normalize(bent), fine));
  float ao = vTone.a * mix(0.82, 1.0, past) * (1.0 + min(skin.x, 0.0) * 0.9);

  // Finger nail: a plate with a pale moon and a paler free edge, and a faint fold of skin around it.
  vec2 q = vec2(abs(vNail.x) / 0.80, vNail.y * 2.0 - 1.0);
  float square = q.y > 0.0 ? 4.0 : 2.8;
  float edge = pow(pow(q.x, square) + pow(abs(q.y), square), 1.0 / square) - 1.0;
  float soft = max(fwidth(edge), 0.02), back = smoothstep(0.02, 0.22, vNail.z);
  float nail = (1.0 - smoothstep(-soft, soft, edge)) * back;
  float fold = exp(-pow(edge / 0.13, 2.0)) * back * (1.0 - smoothstep(0.55, 0.95, q.y));
  float tip = smoothstep(0.80, 0.90, q.y + 0.10 * (1.0 - q.x * q.x)) * nail;
  float moon = (1.0 - smoothstep(-0.70, -0.52, q.y + 0.35 * q.x * q.x)) * nail;
  vec3 plate = mix(mix(vTone.rgb, vec3(0.93, 0.70, 0.62), 0.45), vec3(0.96, 0.85, 0.79), 0.60 * tip + 0.30 * moon);
  vec3 base = pow(mix(vTone.rgb, plate, nail) * (1.0 - 0.09 * fold) * mix(vec3(1.0), vec3(1.03, 0.90, 0.88), skin.y * 0.40) * mottle, vec3(2.2));
  n = normalize(mix(n, plain, nail));

  // Light that enters skin comes out a little further on, red the furthest: shadows get soft, warm edges.
  float d = dot(n, l1);
  vec3 wrap = vec3(0.46, 0.27, 0.20);
  vec3 key = pow(max((vec3(d) + wrap) / (1.0 + wrap), 0.0), 1.0 + wrap * 1.3) * mix(vec3(0.42, 0.24, 0.20), vec3(1.0), past);
  vec3 fill = vec3(0.17, 0.16, 0.17) * pow(0.5 + 0.5 * dot(n, l2), 1.5);
  vec3 hemi = mix(vec3(0.29, 0.175, 0.13), vec3(0.34, 0.30, 0.285), smoothstep(-1.0, 1.0, n.z));
  vec3 occ = pow(vec3(ao), vec3(0.75, 1.05, 1.2));
  vec3 lit = base * (key * vec3(0.98, 0.90, 0.84) * mix(vec3(1.0), occ, 0.5) + (fill + hemi) * occ);
  float nv = max(dot(n, v), 0.0), nl = max(d, 0.0), nh = max(dot(n, normalize(l1 + v)), 0.0);
  float gloss = mix(pow(nh, 11.0) * 0.050 + pow(nh, 42.0) * 0.035, pow(nh, 30.0) * 0.07 + pow(nh, 160.0) * 0.30, nail);
  lit += vec3(1.0, 0.94, 0.88) * gloss * nl * ao * past + vec3(0.62, 0.40, 0.30) * pow(1.0 - nv, 3.5) * 0.10 * ao;
  // The forearm fades out instead of ending in a cut.
  frag = vec4(pow(lit / (1.0 + max(lit - 0.6, 0.0) * 0.45), vec3(1.0 / 2.2)), uAlpha * (1.0 - smoothstep(0.70, 0.97, vArm)));
}`;
const handProg = gl.createProgram();
gl.attachShader(handProg, compile(gl.VERTEX_SHADER, HAND_VS));
gl.attachShader(handProg, compile(gl.FRAGMENT_SHADER, HAND_FS));
gl.linkProgram(handProg);
const HU = Object.fromEntries(['uVP', 'uModel', 'uBones', 'uEye', 'uAlpha', 'uDetail', 'uStickA', 'uStickB'].map(k => [k, gl.getUniformLocation(handProg, k)]));

function boneMul(m, bone, p) {
  const o = bone * 12;
  return [0, 1, 2].map(r => m[o+r] * p[0] + m[o+3+r] * p[1] + m[o+6+r] * p[2] + m[o+9+r]);
}

// A pose is the hand of one frame: matrices of its bones and of the whole, and its side, 1 for right and -1 for left.
// The shaders of desk and parts see it as a few rounded sticks.
const handSticks = [[], []];
function castHandShadow(pose, alpha) {
  gl.uniform1f(U.hand, pose ? alpha : 0);
  if (!pose) return;
  for (const list of handSticks) list.length = 0;
  for (const [bone, ax, ay, az, bx, by, bz, ra, rb] of HAND.rig.capsules)
    [[ax, ay, az, ra], [bx, by, bz, rb]].forEach(([x, y, z, r], k) => handSticks[k].push(...matPt(pose.model, boneMul(pose.bones, bone, [x, y, z])), r * handScale));
  gl.uniform4fv(U.stickA, handSticks[0]); gl.uniform4fv(U.stickB, handSticks[1]);
}
// Skin lines are 0.4 mm wide. Below the first number of pixels per mm there is nothing to see of them, from the second on
// they are drawn in full. A small hand on a weak GPU costs as little as one without lines.
const SKIN_PIXELS = [1.1, 2.2]; // 0.8 to 3 is fine
function drawHand(pose, alpha, vp, eye) {
  if (!pose) return;
  const pixels = canvas.height / (2 * Math.tan(FOV / 2) * Math.max(1, V3.len(V3.sub(eye, [...pose.model.slice(12, 15)])))) * handScale;
  gl.useProgram(handProg);
  gl.uniformMatrix4fv(HU.uVP, false, vp); gl.uniformMatrix4fv(HU.uModel, false, pose.model); gl.uniformMatrix4x3fv(HU.uBones, false, pose.bones);
  gl.uniform3fv(HU.uEye, eye); gl.uniform1f(HU.uAlpha, alpha);
  gl.uniform1f(HU.uDetail, Math.max(0, Math.min(1, (pixels - SKIN_PIXELS[0]) / (SKIN_PIXELS[1] - SKIN_PIXELS[0]))));
  gl.uniform4fv(HU.uStickA, handSticks[0]); gl.uniform4fv(HU.uStickB, handSticks[1]);
  gl.enable(gl.CULL_FACE); gl.frontFace(pose.side < 0 ? gl.CW : gl.CCW);
  gl.bindVertexArray(handMesh.vao);
  // Depth first, so that a hand that fades never shows the fingers behind its palm.
  gl.colorMask(false, false, false, false); gl.drawElements(gl.TRIANGLES, handMesh.index.length, gl.UNSIGNED_SHORT, 0);
  gl.colorMask(true, true, true, true); gl.depthFunc(gl.LEQUAL); gl.drawElements(gl.TRIANGLES, handMesh.index.length, gl.UNSIGNED_SHORT, 0);
  gl.depthFunc(gl.LESS); gl.frontFace(gl.CCW); gl.disable(gl.CULL_FACE);
  gl.useProgram(prog);
}
