// Where there is room around the model of Try it. The hand uses it to stay out of every part over the whole motion.
// All points are in CAD coordinates of the resting model.
const MOTION_STEPS = 36; // steps of a motion that is no full turn
const isStill = m => !m || (!m.degrees && !m.frames && !(m.slide || []).some(x => x));
const isFullTurn = m => Math.abs(m.degrees || 0) >= 360 && !m.frames && !(m.slide || []).some(x => x);

// Points on the triangles of a part, at most `step` mm apart, as one flat list.
function surfacePoints(p, step) {
  const out = [], { v, f } = p, at = i => [v[i*3], v[i*3+1], v[i*3+2]];
  for (let i = 0; i < f.length; i += 3) {
    const t = [at(f[i]), at(f[i+1]), at(f[i+2])];
    const len = [0, 1, 2].map(k => V3.len(V3.sub(t[(k+1)%3], t[k])));
    // Rows run along the longest edge, so that a sliver gets a single row.
    const k = len.indexOf(Math.max(...len)), a = t[k], ab = V3.sub(t[(k+1)%3], a), ac = V3.sub(t[(k+2)%3], a);
    const rows = Math.max(1, Math.ceil(V3.len(V3.cross(ab, ac)) / Math.max(len[k], 1e-9) / step));
    for (let r = 0; r < rows; r++) {
      const w = (r + 0.5) / rows, n = Math.max(1, Math.ceil(len[k] * (1 - w) / step));
      for (let s = 0; s < n; s++) {
        const u = (s + 0.5) / n * (1 - w);
        out.push(a[0]+ab[0]*u+ac[0]*w, a[1]+ab[1]*u+ac[1]*w, a[2]+ab[2]*u+ac[2]*w);
      }
    }
  }
  return out;
}
function planeBasis(axis) {
  const e1 = V3.norm(V3.cross(Math.abs(axis[2]) < 0.9 ? [0,0,1] : [1,0,0], axis));
  return [e1, V3.cross(axis, e1)];
}
// The rings that points draw when they turn around an axis.
function revolve(pts, pivot, axis, step, emit) {
  const [e1, e2] = planeBasis(axis), seen = new Set();
  for (let i = 0; i < pts.length; i += 3) {
    const d = [pts[i] - pivot[0], pts[i+1] - pivot[1], pts[i+2] - pivot[2]], h = V3.dot(d, axis), r = Math.hypot(V3.dot(d, e1), V3.dot(d, e2));
    const key = Math.round(r / step * 2) * 65536 + Math.round(h / step * 2);
    if (seen.has(key)) continue;
    seen.add(key);
    for (let k = 0, n = Math.max(1, Math.ceil(2 * Math.PI * r / step)); k < n; k++) {
      const c = r * Math.cos(2 * Math.PI * k / n), s = r * Math.sin(2 * Math.PI * k / n);
      emit(pivot[0]+axis[0]*h+e1[0]*c+e2[0]*s, pivot[1]+axis[1]*h+e1[1]*c+e2[1]*s, pivot[2]+axis[2]*h+e1[2]*c+e2[2]*s);
    }
  }
}
// Every place that the surface of a part passes while the mechanism runs.
function sweepPart(p, step, emit) {
  const pts = surfacePoints(p, step), m = p.motion;
  if (!isStill(m) && isFullTurn(m)) return revolve(pts, m.pivot || [0,0,0], V3.norm(m.axis || [0,0,1]), step, emit);
  const steps = isStill(m) ? 0 : MOTION_STEPS;
  for (let k = 0; k <= steps; k++) {
    const o = steps ? motionTransform(m, k / steps) : M4.ident();
    for (let i = 0; i < pts.length; i += 3) {
      const x = pts[i], y = pts[i+1], z = pts[i+2];
      emit(o[0]*x+o[4]*y+o[8]*z+o[12], o[1]*x+o[5]*y+o[9]*z+o[13], o[2]*x+o[6]*y+o[10]*z+o[14]);
    }
  }
}

// A grid that knows the nearest surface for any place. The answer is a function of x, y and z: millimeters of air,
// negative inside a closed shape.
function makeSpace(fill, cell) {
  const xyz = [], lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  fill((x, y, z) => {
    xyz.push(x, y, z);
    if (x < lo[0]) lo[0] = x; if (y < lo[1]) lo[1] = y; if (z < lo[2]) lo[2] = z;
    if (x > hi[0]) hi[0] = x; if (y > hi[1]) hi[1] = y; if (z > hi[2]) hi[2] = z;
  });
  if (!xyz.length) return () => Infinity;
  const box = hi.map((x, k) => x - lo[k] + 4 * cell);
  const h = Math.max(cell, Math.cbrt(box[0] * box[1] * box[2] / 260000)); // 5 MB and about 30 ms at most
  const [ox, oy, oz] = lo.map(x => x - 2 * h), dim = hi.map((x, k) => Math.floor((x - lo[k]) / h) + 5), [nx, ny, nz] = dim;
  const size = nx * ny * nz, stride = [1, nx, nx * ny];
  const sum = new Float32Array(size * 3), count = new Uint16Array(size), from = new Int32Array(size).fill(-1), dist = new Float32Array(size).fill(Infinity);
  const clamp = (x, n) => x < 0 ? 0 : x >= n ? n - 1 : x | 0;
  const cellOf = (x, y, z) => clamp((x - ox) / h, nx) + nx * (clamp((y - oy) / h, ny) + ny * clamp((z - oz) / h, nz));
  for (let i = 0; i < xyz.length; i += 3) {
    const c = cellOf(xyz[i], xyz[i+1], xyz[i+2]);
    if (count[c] > 60000) continue;
    for (let k = 0; k < 3; k++) sum[c*3+k] += xyz[i+k];
    count[c]++; from[c] = c; dist[c] = 0;
  }
  for (let c = 0; c < size; c++) if (count[c]) for (let k = 0; k < 3; k++) sum[c*3+k] /= count[c];
  // What can be reached from the border without crossing the surface is outside.
  const open = new Uint8Array(size), queue = [0];
  open[0] = 1;
  while (queue.length) {
    const c = queue.pop(), at = [c % nx, Math.floor(c / nx) % ny, Math.floor(c / (nx * ny))];
    for (let k = 0; k < 3; k++) for (let s = -1; s < 2; s += 2) {
      if (at[k] + s < 0 || at[k] + s >= dim[k]) continue;
      const n = c + s * stride[k];
      if (!open[n] && !count[n]) { open[n] = 1; queue.push(n); }
    }
  }
  // Exact squared distance transform, one axis after the other (lower envelope of parabolas).
  const longest = Math.max(...dim), v = new Int32Array(longest), edge = new Float64Array(longest + 1), d2 = new Float32Array(longest), f2 = new Int32Array(longest);
  for (let k = 0; k < 3; k++) {
    const n = dim[k], st = stride[k];
    for (let base = 0; base < size; base++) {
      if (Math.floor(base / st) % n) continue;
      let top = -1;
      for (let q = 0; q < n; q++) {
        const fq = dist[base + q*st];
        if (fq === Infinity) continue;
        let s = -Infinity;
        while (top >= 0 && (s = (fq + q*q - dist[base + v[top]*st] - v[top]*v[top]) / (2*q - 2*v[top])) <= edge[top]) top--;
        v[++top] = q; edge[top] = top ? s : -Infinity;
      }
      if (top < 0) continue;
      for (let q = 0, j = 0; q < n; q++) {
        while (j < top && edge[j+1] < q) j++;
        d2[q] = (q - v[j]) ** 2 + dist[base + v[j]*st]; f2[q] = from[base + v[j]*st];
      }
      for (let q = 0; q < n; q++) { dist[base + q*st] = d2[q]; from[base + q*st] = f2[q]; }
    }
  }
  return (x, y, z) => {
    const c = cellOf(x, y, z), f = from[c] * 3, dx = x - sum[f], dy = y - sum[f+1], dz = z - sum[f+2], d = Math.sqrt(dx*dx + dy*dy + dz*dz);
    return open[c] || count[c] ? d : -d;
  };
}

// Air around the model over the whole motion, with or without the part that the hand holds.
const spaces = new Map(), realParts = DATA.parts.filter(p => p.layer !== 'cut' && p.layer !== 'other');
function modelSpace(without = null) {
  if (!spaces.has(without)) {
    const cell = Math.max(1.8, radius / 48);
    spaces.set(without, makeSpace(emit => realParts.forEach(p => { if (p !== without) sweepPart(p, cell * 0.8, emit); }), cell));
  }
  return spaces.get(without);
}

// Spots of the resting model that the camera sees: right and up, both divided by the distance, and the distance.
let modelSkin = null;
function modelSight(eye, view, right, top) {
  const nearest = (list, keyOf, better) => {
    const cells = new Map();
    for (const p of list) { const key = keyOf(p), old = cells.get(key); if (!old || better(p, old)) cells.set(key, p); }
    return [...cells.values()];
  };
  if (!modelSkin) {
    const all = [], step = radius / 14, cell = (x, k) => Math.round((x - minB[k]) / step * 1.5);
    for (const p of realParts) for (let pts = surfacePoints(p, step), i = 0; i < pts.length; i += 3) all.push([pts[i], pts[i+1], pts[i+2]]);
    modelSkin = nearest(all, p => (cell(p[0], 0) * 512 + cell(p[1], 1)) * 512 + cell(p[2], 2), () => false);
  }
  const spots = modelSkin.map(p => { const d = V3.sub(p, eye), far = -V3.dot(d, view); return [V3.dot(d, right) / far, V3.dot(d, top) / far, far]; });
  return nearest(spots.filter(q => q[2] > 1), q => Math.round(q[0] / 0.045) * 4096 + Math.round(q[1] / 0.045), (q, old) => q[2] < old[2]);
}
