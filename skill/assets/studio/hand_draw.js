// Mesh, bones and skin of the hand in Try it. The asset comes from scripts/hand_sculptor. Its origin is the middle
// between the pads of thumb and index finger, +z points out of the model, lengths are mm of a life-size hand.
const HAND = JSON.parse(document.getElementById('hand-mesh').textContent);
const HAND_BONES = 17, HAND_FOREARM = 1, isTip = bone => bone === 4 || bone === 7; // ends of thumb and index finger
const HAND_CURLS = HAND.rig.curls, HAND_WIDEST = HAND.rig.gaps[HAND.rig.gaps.length - 1];
// Small models get a slightly smaller hand, so that it does not hide them. Life size is 1.
const handScale = Math.max(0.74, Math.min(0.96, 0.58 + radius / 420));

// One step of curved subdivision makes the outline round without a larger file.
const handMesh = (() => {
  const n = HAND.n, faces = decIdx(HAND.fb, HAND.fi), wb = new Uint8Array(b64Bytes(HAND.wb)), cb = new Uint8Array(b64Bytes(HAND.cb));
  const pos = Array.from(new Int16Array(b64Bytes(HAND.vb)), x => x * HAND.vs), nor = Array.from(new Int16Array(b64Bytes(HAND.nb)), x => x / 32767);
  const tone = Array.from(cb, x => x / 255), bones = [];
  for (let i = 0; i < n; i++) {
    const o = i * 5, a = wb[o+3] / 255, b = wb[o+4] / 255;
    bones.push([[wb[o], a], [wb[o+1], b], [wb[o+2], Math.max(0, 1 - a - b)]]);
  }
  const at = (arr, i, size = 3) => arr.slice(i * size, i * size + size);
  const halves = new Map(), index = [];
  const half = (i, j) => {
    const key = i < j ? i * n + j : j * n + i;
    if (!halves.has(key)) {
      const a = at(pos, i), b = at(pos, j), na = at(nor, i), nb = at(nor, j), d = V3.sub(b, a);
      const bulge = V3.scale(V3.sub(V3.scale(nb, V3.dot(d, nb)), V3.scale(na, V3.dot(d, na))), 1 / 8);
      halves.set(key, pos.length / 3);
      pos.push(...V3.add(V3.scale(V3.add(a, b), 0.5), bulge));
      nor.push(...V3.norm(V3.add(na, nb)));
      const ta = at(tone, i, 4), tb = at(tone, j, 4);
      tone.push(...ta.map((x, k) => (x + tb[k]) / 2));
      const share = new Map();
      for (const [bone, w] of [...bones[i], ...bones[j]]) share.set(bone, (share.get(bone) || 0) + w / 2);
      bones.push([...share].sort((x, y) => y[1] - x[1]).slice(0, 4));
    }
    return halves.get(key);
  };
  for (let f = 0; f < faces.length; f += 3) {
    const [a, b, c] = [faces[f], faces[f+1], faces[f+2]], ab = half(a, b), bc = half(b, c), ca = half(c, a);
    index.push(a, ab, ca, ab, b, bc, ca, bc, c, ab, bc, ca);
  }
  // Place on the finger nail: across, from the cuticle (0) to the free edge (1), out of the back of the finger.
  const total = pos.length / 3, nail = new Float32Array(total * 3), ids = new Uint8Array(total * 4), shares = new Float32Array(total * 4);
  for (let i = 0; i < total; i++) {
    const tip = bones[i][0][0] < 2 ? null : HAND.rig.nails[Math.floor((bones[i][0][0] - 2) / 3)];
    if (tip) {
      const d = V3.sub(at(pos, i), tip.at), m = tip.frame, [from, to, wide] = tip.span;
      nail.set([V3.dot(d, m.slice(0, 3)) / wide, (V3.dot(d, m.slice(3, 6)) - from) / (to - from), V3.dot(d, m.slice(6, 9)) / wide], i * 3);
    } else nail[i*3+1] = -9;
    const sum = bones[i].reduce((s, b) => s + b[1], 0);
    bones[i].forEach(([bone, w], k) => { ids[i*4+k] = bone; shares[i*4+k] = w / sum; });
  }
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  const put = (loc, data, size, type = gl.FLOAT) => {
    gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(loc);
    if (type === gl.FLOAT) gl.vertexAttribPointer(loc, size, type, false, 0, 0); else gl.vertexAttribIPointer(loc, size, type, 0, 0);
  };
  put(0, new Float32Array(pos), 3); put(1, new Float32Array(nor), 3); put(2, new Float32Array(tone), 4); put(3, nail, 3);
  put(4, ids, 4, gl.UNSIGNED_BYTE); put(5, shares, 4);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array(index), gl.STATIC_DRAW);
  gl.bindVertexArray(null);
  return { vao, index, pos, nor, bones };
})();

const glVec = v => `vec3(${v.map(x => Number(x).toFixed(4)).join(', ')})`;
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
out vec3 vNor; out vec3 vWorld; out vec4 vTone; out vec3 vNail; out float vArm;
void main() {
  mat4x3 m = aShare.x * uBones[aBone.x] + aShare.y * uBones[aBone.y] + aShare.z * uBones[aBone.z] + aShare.w * uBones[aBone.w];
  vec4 wp = uModel * vec4(m * vec4(aPos, 1.0), 1.0);
  vWorld = wp.xyz;
  vNor = mat3(uModel) * (mat3(m) * aNor);
  vTone = aTone; vNail = aNail;
  vArm = dot(aPos - ${glVec(HAND.rig.wrist)}, ${glVec(HAND.rig.arm)}) / ${HAND.rig.armLength.toFixed(1)};
  gl_Position = uVP * wp;
}`;
const HAND_FS = `#version 300 es
precision highp float;
in vec3 vNor; in vec3 vWorld; in vec4 vTone; in vec3 vNail; in float vArm;
uniform vec3 uEye;
uniform float uAlpha;
out vec4 frag;
void main() {
  vec3 n = normalize(vNor), v = normalize(uEye - vWorld);
  vec3 l1 = normalize(vec3(0.48, -0.58, 0.88)), l2 = normalize(vec3(-0.72, 0.45, 0.42)); // as in the matte shader
  float ao = vTone.a;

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
  vec3 base = pow(mix(vTone.rgb, plate, nail) * (1.0 - 0.09 * fold), vec3(2.2));

  // Light that enters skin comes out a little further on, red the furthest: shadows get soft, warm edges.
  float d = dot(n, l1);
  vec3 wrap = vec3(0.46, 0.27, 0.20);
  vec3 key = pow(max((vec3(d) + wrap) / (1.0 + wrap), 0.0), 1.0 + wrap * 1.3);
  vec3 fill = vec3(0.17, 0.16, 0.17) * pow(0.5 + 0.5 * dot(n, l2), 1.5);
  vec3 hemi = mix(vec3(0.29, 0.175, 0.13), vec3(0.34, 0.30, 0.285), smoothstep(-1.0, 1.0, n.z));
  vec3 occ = pow(vec3(ao), vec3(0.75, 1.05, 1.2));
  vec3 lit = base * (key * vec3(0.98, 0.90, 0.84) * mix(vec3(1.0), occ, 0.5) + (fill + hemi) * occ);
  float nv = max(dot(n, v), 0.0), nl = max(d, 0.0), nh = max(dot(n, normalize(l1 + v)), 0.0);
  float gloss = mix(pow(nh, 11.0) * 0.050 + pow(nh, 42.0) * 0.035, pow(nh, 30.0) * 0.07 + pow(nh, 160.0) * 0.30, nail);
  lit += vec3(1.0, 0.94, 0.88) * gloss * nl * ao + vec3(0.62, 0.40, 0.30) * pow(1.0 - nv, 3.5) * 0.10 * ao;
  // The forearm fades out instead of ending in a cut.
  frag = vec4(pow(lit / (1.0 + max(lit - 0.6, 0.0) * 0.45), vec3(1.0 / 2.2)), uAlpha * (1.0 - smoothstep(0.70, 0.97, vArm)));
}`;
const handProg = gl.createProgram();
gl.attachShader(handProg, compile(gl.VERTEX_SHADER, HAND_VS));
gl.attachShader(handProg, compile(gl.FRAGMENT_SHADER, HAND_FS));
gl.linkProgram(handProg);
const HU = Object.fromEntries(['uVP', 'uModel', 'uBones', 'uEye', 'uAlpha'].map(k => [k, gl.getUniformLocation(handProg, k)]));

// Twelve numbers for each bone, columns first, by curl of the free fingers and gap of the pinch in mm.
const handPoses = Float32Array.from(new Int16Array(b64Bytes(HAND.rig.poses)), (x, i) => x / 32767 * (i % 12 < 9 ? 1 : HAND.rig.reach));
function handBones(gap, curl = 0) {
  const { gaps, curls } = HAND.rig, size = HAND_BONES * 12, out = new Float32Array(size);
  const between = (stops, x) => {
    let k = 0;
    while (k < stops.length - 2 && stops[k+1] < x) k++;
    const u = Math.max(0, Math.min(1, (x - stops[k]) / (stops[k+1] - stops[k])));
    return [[k, 1 - u], [k + 1, u]];
  };
  for (const [c, w] of between(curls, curl)) for (const [g, u] of between(gaps, gap)) {
    const from = (c * gaps.length + g) * size;
    if (w * u > 0) for (let i = 0; i < size; i++) out[i] += handPoses[from+i] * w * u;
  }
  return out;
}
function boneMul(m, bone, p) {
  const o = bone * 12;
  return [0, 1, 2].map(r => m[o+r] * p[0] + m[o+3+r] * p[1] + m[o+6+r] * p[2] + m[o+9+r]);
}

// Skin of the two fingertips: bone, place, and the center of a ball inside the flesh that touches the skin there.
const TIP_BALL = 4, tipSkin = [], tipPlaces = new Map();
for (let i = 0; i < HAND.n; i += 2) {
  const [bone, share] = handMesh.bones[i][0], [p, n] = [handMesh.pos, handMesh.nor].map(list => list.slice(i * 3, i * 3 + 3));
  if (isTip(bone) && share > 0.6) tipSkin.push([bone, p, V3.sub(p, V3.scale(n, TIP_BALL))]);
}
function tipsAt(gap) {
  if (!tipPlaces.has(gap)) { const m = handBones(gap); tipPlaces.set(gap, Float32Array.from(tipSkin.flatMap(([bone, p]) => boneMul(m, bone, p)))); }
  return tipPlaces.get(gap);
}
// The narrowest pinch, in steps of 0.25 mm, that lets a round knob through without cutting into the fingertips.
function pinchFor(wide, [ax, ay, az]) {
  const need = (wide / 2 / handScale) ** 2, fits = gap => {
    const p = tipsAt(gap);
    for (let i = 0; i < p.length; i += 3) {
      const x = p[i+1]*az - p[i+2]*ay, y = p[i+2]*ax - p[i]*az, z = p[i]*ay - p[i+1]*ax;
      if (x*x + y*y + z*z < need) return false;
    }
    return true;
  };
  let lo = 0, hi = HAND_WIDEST * 4;
  while (lo < hi) { const mid = (lo + hi) >> 1; if (fits(mid / 4)) hi = mid; else lo = mid + 1; }
  return lo / 4;
}
// What must not touch the model: balls inside the flesh, the big ones first. Those at the two fingertips follow the skin
// closely. A ball notices a shallow cut, which a point on the skin cannot tell from being just outside.
const handBalls = [], handShapes = new Map();
for (let b = decF32(HAND.rig.probes), i = 0; i < b.length; i += 5) if (!isTip(b[i])) handBalls.push([b[i], [b[i+1], b[i+2], b[i+3]], b[i+4]]);
handBalls.sort((a, b) => b[2] - a[2]);
function handShape(gap, curl) {
  const key = `${gap} ${curl}`;
  if (!handShapes.has(key)) {
    const m = handBones(gap, curl), balls = [...handBalls, ...tipSkin.filter((_, i) => i % 4 === 0).map(([bone, , inside]) => [bone, inside, TIP_BALL])];
    handShapes.set(key, { count: balls.length, xyz: Float32Array.from(balls.flatMap(([bone, p]) => boneMul(m, bone, p))),
      r: Float32Array.from(balls, b => b[2]), kind: Uint8Array.from(balls, b => isTip(b[0]) ? 1 : b[0] === HAND_FOREARM ? 2 : 0) });
  }
  return handShapes.get(key);
}

// A pose is the hand of one frame: matrices of its bones and of the whole, and its side, 1 for right and -1 for left.
// The shaders of desk and parts see it as a few rounded sticks.
function castHandShadow(pose, alpha) {
  gl.uniform1f(U.hand, pose ? alpha : 0);
  if (!pose) return;
  const sticks = [[], []];
  for (const [bone, ax, ay, az, bx, by, bz, ra, rb] of HAND.rig.capsules)
    [[ax, ay, az, ra], [bx, by, bz, rb]].forEach(([x, y, z, r], k) => sticks[k].push(...matPt(pose.model, boneMul(pose.bones, bone, [x, y, z])), r * handScale));
  gl.uniform4fv(U.stickA, sticks[0]); gl.uniform4fv(U.stickB, sticks[1]);
}
function drawHand(pose, alpha, vp, eye) {
  if (!pose) return;
  gl.useProgram(handProg);
  gl.uniformMatrix4fv(HU.uVP, false, vp); gl.uniformMatrix4fv(HU.uModel, false, pose.model); gl.uniformMatrix4x3fv(HU.uBones, false, pose.bones);
  gl.uniform3fv(HU.uEye, eye); gl.uniform1f(HU.uAlpha, alpha);
  gl.enable(gl.CULL_FACE); gl.frontFace(pose.side < 0 ? gl.CW : gl.CCW);
  gl.bindVertexArray(handMesh.vao);
  // Depth first, so that a hand that fades never shows the fingers behind its palm.
  gl.colorMask(false, false, false, false); gl.drawElements(gl.TRIANGLES, handMesh.index.length, gl.UNSIGNED_SHORT, 0);
  gl.colorMask(true, true, true, true); gl.depthFunc(gl.LEQUAL); gl.drawElements(gl.TRIANGLES, handMesh.index.length, gl.UNSIGNED_SHORT, 0);
  gl.depthFunc(gl.LESS); gl.frontFace(gl.CCW); gl.disable(gl.CULL_FACE);
  gl.useProgram(prog);
}
