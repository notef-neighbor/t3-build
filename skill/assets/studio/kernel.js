// Bridge to t3_kernel.wasm (source and build: scripts/t3_kernel). No math here, and no second way without it.
// Await `T3Kernel.ready` first; it gives false after telling the visitor why nothing in 3D reacts. Lists that come back
// are views on the kernel's memory: use or copy them before the next call.
globalThis.T3Kernel = (() => {
  const TYPES = { f32: Float32Array, f64: Float64Array, u32: Uint32Array, u16: Uint16Array, i16: Int16Array, u8: Uint8Array };
  const GRIPS = ['pinch', 'wrap', 'press', 'palm'], FAR = 1e9, slots = new Map();
  let K = null, parts = [], radius = 0;
  const view = (type, ptr, n) => new TYPES[type](K.memory.buffer, ptr, n);
  const alloc = bytes => K.reserve(bytes), free = (ptr, bytes) => { if (ptr) K.release(ptr, bytes); };
  // Lists that the kernel keeps using. Each belongs to it for as long as the page lives.
  const put = (type, list) => { const n = list?.length || 0; if (!n) return 0; const p = alloc(n * TYPES[type].BYTES_PER_ELEMENT); view(type, p, n).set(list); return p; };
  // Memory for one purpose, used again by the next call.
  const slot = (name, bytes) => {
    const old = slots.get(name);
    if (old?.bytes >= bytes) return old.ptr;
    if (old) free(old.ptr, old.bytes);
    slots.set(name, { ptr: alloc(bytes), bytes });
    return slots.get(name).ptr;
  };
  const lend = (name, type, list) => { const p = slot(name, list.length * TYPES[type].BYTES_PER_ELEMENT); view(type, p, list.length).set(list); return p; };
  const arg = (...v) => view('f64', K.io(), 256).set(v.flat(2).map(Number));
  const out = (from, n) => Array.from(view('f64', K.io() + from * 8, n));

  const unzip = base64 => new Response(new Blob([Uint8Array.from(atob(base64), c => c.charCodeAt(0))]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();
  // What `_packed` in stress.py made: little endian arrays in one gzip stream.
  async function unpack({ layout, gz }) {
    const raw = await unzip(gz), kinds = { '<u2': Uint16Array, '<i2': Int16Array, '<u4': Uint32Array, '<f4': Float32Array };
    return Object.fromEntries(Object.entries(layout).map(([name, [kind, from, n]]) => [name, new kinds[kind](raw.slice(from, from + n * +kind[2]))]));
  }
  async function load() {
    const inline = document.getElementById('t3-kernel-wasm');
    if (!inline) {
      const got = await fetch('/studio/t3_kernel.wasm');
      if (!got.ok) throw new Error(`t3_kernel.wasm: HTTP ${got.status}`);
      return got.arrayBuffer();
    }
    return unzip(inline.textContent.trim());
  }
  function tell(error) {
    const box = document.createElement('div'), blocked = error instanceof WebAssembly.CompileError && /polic|csp|unsafe-eval|disallowed/i.test(error.message);
    const [ja, en] = blocked ? ['このページの安全設定（CSP）が WebAssembly を止めているため、3D の計算が動きません。', 'The security policy (CSP) of this page blocks WebAssembly, so the 3D calculations do not run.']
      : ['3D の計算を始められませんでした。', 'The 3D calculations could not start.'];
    box.id = 'kernel-error'; box.setAttribute('role', 'alert');
    box.textContent = `${document.documentElement.lang === 'ja' ? ja : en} (${error.message})`;
    box.style.cssText = 'position:absolute;left:12px;right:12px;bottom:12px;z-index:60;padding:10px 12px;border-radius:8px;background:#5b1f16;color:#fff;font:13px/1.4 system-ui';
    (document.getElementById('stage') || document.body).append(box);
    return false;
  }
  const ready = load().then(bytes => WebAssembly.instantiate(bytes, { m: Math })).then(made => { K = made.instance.exports; return true; }).catch(tell);

  return {
    ready, alloc, free, view, put,
    // The model. `list`: { v, f, layer, motion } as in DATA.parts. `low`: its lowest corner.
    openScene(list, size) {
      parts = list; radius = size;
      K.scene_clear();
      for (const { v, f, layer, motion: m } of list) {
        const frames = m?.frames || [], moves = Boolean(m && (m.degrees || m.frames || (m.slide || []).some(x => x)));
        arg(moves, m?.pivot || [0, 0, 0], m?.axis || [0, 0, 1], m?.degrees || 0, m?.slide || [0, 0, 0]);
        K.part_add(put('f32', v), v.length / 3, put('u32', f), Math.floor(f.length / 3), layer === 'cut' || layer === 'other' || layer === 'keepout' ? 2 : layer ? 1 : 0, put('f64', frames.flat()), frames.length);
      }
    },
    // Millimeters of air at a place, over the whole motion, with or without the part that the hand holds (-1).
    room(without = -1) { K.space_open(without, radius); return (x, y, z) => { arg(x, y, z); return K.space_air(without, radius); }; },
    // The hand: `asset` is hand_mesh.json with its lists decoded.
    openHand(a, scale, size, low) {
      const r = a.rig;
      arg(a.vs, r.reach, scale, size, low, r.gaps, r.curls, r.arm, r.across.slice(0, 2), 0, r.wrist, r.joints, r.rest);
      K.hand_open(a.n, put('i16', a.pos), put('i16', a.nor), put('u8', a.weights), put('i16', a.poses), put('f32', a.probes), a.probes.length / 5);
      const nails = r.nails.flatMap(n => [...n.at, ...n.frame, ...n.span]), points = alloc(a.n * 4 * 72), index = alloc(a.faces.length * 8);
      const n = K.hand_mesh(put('u16', a.faces), a.faces.length, put('u8', a.tones), put('f64', nails), points, index);
      return { count: n, points: view('u8', points, n * 72).slice(), index: view('u16', index, a.faces.length * 4).slice() };
    },
    crankEnds(part) { const bits = K.hand_ends(part), [aside] = out(0, 1); return { knobs: [Boolean(bits & 1), Boolean(bits & 2)], aside }; },
    suggestGrip: (part, runs) => GRIPS[K.hand_suggest(part, runs ? 1 : 0)],
    // The best way to hold, or null. All places and directions in the axes of the resting model.
    planHand({ part, grip, place, eye, look, up, ground, aspect, hit, normal, now, runs }) {
      const none = [0, 0, 0];
      arg(eye, look, up, ground, aspect, Boolean(hit), hit || none, normal || none, Boolean(now), now?.side || 0, now?.turn || [none, none, none], Boolean(runs));
      const found = K.hand_plan(part, GRIPS.indexOf(grip), lend('place', 'f32', place)), o = out(0, 28);
      this.asked = o[27];
      return found ? { grip, turn: [o.slice(0, 3), o.slice(3, 6), o.slice(6, 9)], side: o[9], out: o.slice(10, 13), offset: o.slice(13, 16),
        curl: o[16], gap: o[17], clip: o[18], cost: o[19], end: o[20], knob: o[20] >= 0, local: o.slice(21, 24), arm: o.slice(24, 27) } : null;
    },
    // 17 bones of 12 numbers, and which fingers touch (thumb first).
    handPose({ grip = 'pinch', gap = 0, curl = 0, close = 0, turn, side = 1, at, held = -1, end = -1, knobAt, up, ground }) {
      const place = close > 0 ? lend('hold', 'f64', [...turn.flat(), side, ...at]) : 0, mats = slot('bones', 816);
      if (place) arg(knobAt || at, up, ground);
      const touch = K.hand_pose(GRIPS.indexOf(grip), gap, curl, close, place, held, end, mats);
      return { bones: view('f32', mats, 204).slice(), touch: [0, 1, 2, 3, 4].map(i => Boolean(touch >> i & 1)), curls: out(0, 17) };
    },
    // Builds the tree of one part, or of the next one without. Tells how many are missing. Picking works before, only slower.
    bvhBuild(part) { if (part >= 0) K.part_tree(part); else return K.part_tree_next(); },
    // `mats`: 16 numbers per part, `shown`: 1 per part that counts, `clip`: height above which nothing is there.
    bvhPick(ro, rd, mats, shown, clip = FAR) {
      arg(ro, rd);
      const part = K.pick(lend('mats', 'f32', mats), lend('shown', 'u8', shown), clip), o = out(0, 8);
      return part < 0 ? null : { part: parts[part], index: part, t: o[0], tri: o[1], hitWorld: o.slice(2, 5), hitCad: o.slice(5, 8) };
    },
    bvhSnap(part, at, far = FAR) { arg(at); const tri = K.snap(part, far), o = out(0, 7); return tri < 0 ? null : { tri: tri * 3, at: o.slice(0, 3), normal: o.slice(3, 6), distance: o[6] }; },
    partsPose(t, lift = 0) { const p = slot('mats', parts.length * 64); K.parts_pose(t, lift, p); return view('f32', p, parts.length * 16); },
    meshSoup(part, crease = 1) {
      const n = parts[part].f.length * 3, pos = slot('pos', n * 4), nor = slot('nor', n * 4);
      K.part_soup(part, crease, pos, nor);
      return { pos: view('f32', pos, n), nor: view('f32', nor, n) };
    },
    // Strength for any force, from `pack_mesh` and `pack_basis` of stress.py ...
    async feaLoad(mesh, basis) {
      const m = await unpack(mesh), b = await unpack(basis), { low, step } = mesh, { uScale } = basis;
      return this.feaOpen({ nodes: Float32Array.from(m.nodes, (x, i) => low[i % 3] + step[i % 3] * x), tets: m.tets, tris: m.faces, owner: m.faceTet,
        q: b.q, qScale: basis.qScale, frame: basis.frame, disp: Float32Array.from(b.u, (x, i) => x * uScale[(i / 3 | 0) % 3]) });
    },
    // ... or plain. `q`: six numbers per element (xx, yy, zz, xy, xz, yz) as floats, or as Int16Array with `qScale`.
    feaOpen({ nodes, tets, q, qScale, disp, tris, owner, frame }) {
      const packed = q instanceof Int16Array, elements = q.length / 6, triangles = owner.length;
      const lists = [['f32', nodes], ['u32', tets], [packed ? 'i16' : 'f32', q], ['f32', packed ? qScale : []], ['f32', disp], ['u32', tris], ['u32', owner], ['f64', frame?.flat()]];
      const [a, b, c, d, e, f, g, h] = lists.map(([type, list]) => put(type, list));
      const id = K.fea_open(a, nodes.length / 3, b, c, d, packed ? qScale.length : 0, elements, e, f, g, triangles, h);
      return { id, elements, triangles, close() { K.fea_close(id); lists.forEach(([type, list], i) => free([a, b, c, d, e, f, g, h][i], (list?.length || 0) * TYPES[type].BYTES_PER_ELEMENT)); } };
    },
    feaEval({ id, triangles }, force, { bend = 0, red = 1 } = {}) {
      const peak = K.fea_stress(id, ...force), [element] = out(0, 1), n = triangles * 9, [pos, nor, col] = ['pos', 'nor', 'col'].map(k => slot(k, n * 4));
      K.fea_paint(id, ...force, bend, red, pos, nor, col);
      return { peak, element, pos: view('f32', pos, n), nor: view('f32', nor, n), col: view('f32', col, n) };
    },
    feaWeakest({ id }) { const mpaPerN = K.fea_weakest(id), o = out(0, 4); return { mpaPerN, dir: o.slice(0, 3), element: o[3] }; },
    // What is left below the plane normal·x = d, after feaEval: `surface` triangles of the skin, then the face of the cut.
    feaCutaway({ id, elements, triangles }, normal, d, red = 1) {
      const most = 2 * (elements + triangles), [pos, nor, col] = ['cutPos', 'cutNor', 'cutCol'].map(k => slot(k, most * 36));
      const count = K.fea_cut(id, ...normal, d, red, pos, nor, col, most), [surface] = out(0, 1);
      return { count, surface, pos: view('f32', pos, count * 9), nor: view('f32', nor, count * 9), col: view('f32', col, count * 9) };
    },
    // The free assembly on the desk. `hull`: points from the center of mass.
    freeOpen({ mass, invI, com, lift, hull }) { arg(mass, invI, com, lift); K.body_open(put('f32', hull), hull.length / 3); },
    freeStep(dt, { tilt = 0, friction = 0.6, bounce = 0.22, grab = null } = {}) {
      arg(tilt, friction, bounce, Boolean(grab), grab?.local || [0, 0, 0], grab?.target || [0, 0, 0]);
      K.body_step(dt);
      const o = out(0, 10);
      return { origin: o.slice(0, 3), quat: o.slice(3, 7), pullN: o[7], hitN: o[8], tiltDeg: o[9] };
    },
    // Matrices between two recorded frames: place and quaternion of each part, 7 numbers.
    replay(a, b, u, lift = 0) { const n = a.length / 7, p = slot('replay', n * 64); K.replay(lend('from', 'f32', a), lend('to', 'f32', b), n, u, lift, p); return view('f32', p, n * 16); },
  };
})();
