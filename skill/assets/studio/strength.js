// Strength tabs: one part under a load that can be changed. The kernel knows the stress for a force of 1 N along each axis,
// so every size and direction is exact and takes well under a millisecond, also without a server. Another place of the
// load is a new calculation, POST /fea/move-site.
const KGF = 9.80665; // N per kg of load
const NEW_SITE = [0.23, 0.51, 0.96], EXACT = [0.72, 0.24, 0.94]; // blue while the load looks for a new place, purple while the numbers belong to it
let exaggerateBending = true;
const stressCache = new Map(); // study id -> its model in the kernel, with the last load that was painted
const section = { on: false, axis: 1, share: 0.5, normal: [0, -1, 0], d: 0 };
const studyPart = st => DATA.parts.find(p => p.id === st.partId);
// The middle of the part and its `radius`, made as that of the whole model. View and arrow follow it, or a small part of a
// large robot would be a speck behind its arrow.
const SMALLEST = 5; // mm
function partSpan(st) {
  const [lo, hi] = studyPart(st).bounds;
  return { center: V3.scale(V3.add(lo, hi), 0.5), radius: Math.max(SMALLEST, V3.len(V3.sub(hi, lo)) * 0.62) };
}

function studyModel(h, lists) {
  const rest = T3Kernel.feaEval(h, [0, 0, 0]).pos.slice(), first = new Map();
  lists.owner.forEach((element, i) => { if (!first.has(element)) first.set(element, i); });
  const lo = [0, 1, 2].map(k => { let x = Infinity; for (let i = k; i < rest.length; i += 3) x = Math.min(x, rest[i]); return x; });
  const hi = [0, 1, 2].map(k => { let x = -Infinity; for (let i = k; i < rest.length; i += 3) x = Math.max(x, rest[i]); return x; });
  return { ...lists, h, rest, first, lo, hi, gpu: makeVao(rest, rest, rest), key: '', cutKey: '' };
}
// A newer basis has the stress at each node. The kernel takes its quadratic form per "element", so here each node is one.
const PAIRS = [[0, 0], [1, 1], [2, 2], [0, 1], [0, 2], [1, 2]]; // of the loads in Q, and of the axes in a stress
function perNode(got, scale) {
  const n = got.nodes.length / 3, s = Float32Array.from(got.q, x => x * scale), q = new Float32Array(n * 6);
  for (let i = 0; i < n; i++) PAIRS.forEach(([a, b], k) => {
    let sum = 0;
    for (let c = 0; c < 6; c++) sum += (c < 3 ? 1.5 : 3) * s[i * 18 + a * 6 + c] * s[i * 18 + b * 6 + c];
    q[i * 6 + k] = sum;
  });
  return { ...got, q, s, cells: got.tets, tets: [], owner: got.tris.filter((_, i) => i % 3 === 0) };
}
async function openBasis(st, basis) {
  const { s } = basis.layout, given = s ? { ...basis, layout: { ...basis.layout, q: s } } : basis;
  let lists;
  // feaLoad hands the unpacked lists to feaOpen. Here they are also what colors, cuts and the place of the peak come from.
  const h = await T3Kernel.feaLoad.call({ feaOpen: got => T3Kernel.feaOpen(lists = s ? perNode(got, basis.qScale[0]) : got) }, st.mesh, given);
  return studyModel(h, lists);
}
// A study of an older release brings the stress and the bending of its one load. That is exact for every size, not for a direction.
function oneLoadModel(st) {
  const n = st.s.length, force = V3.len(st.force) ? st.force : [0, 0, 1], ff = V3.dot(force, force), q = new Float32Array(n * 6);
  st.s.forEach((s, i) => q.fill(s * s / ff, i * 6, i * 6 + 3));
  const disp = Float32Array.from({ length: st.d.length * 3 }, (_, i) => force[(i / 3 | 0) % 3] / ff * st.d[(i / 9 | 0) * 3 + i % 3]);
  const lists = { nodes: st.v, tets: [], q, disp, tris: Uint32Array.from(st.f), owner: Uint32Array.from({ length: n }, (_, i) => i) };
  return studyModel(T3Kernel.feaOpen(lists), lists);
}
globalThis.T3Boot.studies = Promise.all(KERNEL_UP ? (DATA.studies || []).filter(st => st.basis).map(async st => {
  stressCache.set(st.id, await openBasis(st, st.basis));
  if (activeStudy() === st) { renderDrawer(); renderDock(); }
}) : []);

const original = st => st.saved || st;
// Stress of the reddest color: the yield strength, so that red always means the same. Without a known yield it is the peak
// of the study as it was designed. The scale never follows the load, or a dangerous load would look like a harmless one.
const colorTop = st => Math.max(st.yieldMpa || original(st).peak, 0.01);
// The bending is drawn at one constant multiple of the real one, so that twice the load bends twice as far. At the right end
// of the load slider it reaches at most BEND_SHARE of the part, or it would look snapped. 0.15 to 0.25 is sensible: further, and the
// arrow that stands on the bent place would leave the view. Only a load far
// beyond the slider, such as one turned from a strong into a weak direction, is held at BEND_MOST and keeps the part on the screen.
const BEND = 6, BEND_SHARE = 0.2, BEND_MOST = 0.25;
const furthest = moved => { let most = 0; for (let i = 0; i < moved.length; i += 3) most = Math.max(most, Math.hypot(moved[i], moved[i + 1], moved[i + 2])); return most; };
function bendFactor(st) {
  const o = original(st), m = o.model || stressCache.get(st.id);
  if (!m) return BEND;
  m.bend ??= Math.min(BEND, BEND_SHARE * V3.len(V3.sub(m.hi, m.lo)) / Math.max(1e-6, furthest(underLoad(m, m.disp, 3, o.force)) * sliderTop(o) / kgOf(o)));
  return m.bend;
}
// Sums up what the three unit loads cause at each node, `size` numbers each, for one force.
function underLoad(m, list, size, force) {
  const [x, y, z] = m.frame ? m.frame.map(row => V3.dot(row, force)) : force, out = new Float32Array(list.length / 3);
  for (let i = 0; i < out.length; i += size) for (let k = 0; k < size; k++) out[i + k] = x * list[i * 3 + k] + y * list[i * 3 + size + k] + z * list[i * 3 + 2 * size + k];
  return out;
}

// Smooth colors. The stress itself, not its color, is spread over each triangle, because in bending it passes zero between
// two loaded sides. Each triangle is split for that, up to about this many in all. 12,000 to 60,000 is sensible.
const DRAWN_TRIS = 24000, MOST_SPLIT = 5;
const JET = Float32Array.from({ length: 256 * 3 }, (_, i) => jetColor(Math.floor(i / 3) / 255)[i % 3]);
const splits = new Map();
// The corners of n² equal triangles within one, as shares of its three corners.
function split(n) {
  if (!splits.has(n)) {
    const at = (i, j) => [1 - (i + j) / n, i / n, j / n], out = [];
    for (let i = 0; i < n; i++) for (let j = 0; i + j < n; j++) {
      out.push(at(i, j), at(i + 1, j), at(i, j + 1));
      if (i + j < n - 1) out.push(at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
    }
    splits.set(n, out.flat());
  }
  return splits.get(n);
}
// `corners`: place and stress of the three corners of each triangle, 9 numbers per corner. `normals`: 9 numbers per triangle.
function paintStress(gpu, corners, normals, top) {
  const tris = corners.length / 27, n = Math.max(1, Math.min(MOST_SPLIT, Math.floor(Math.sqrt(DRAWN_TRIS / Math.max(1, tris))))), shares = split(n);
  const [pos, nor, col] = [0, 1, 2].map(() => new Float32Array(tris * shares.length)), mix = new Float32Array(9);
  for (let t = 0, to = 0; t < tris; t++) for (let k = 0; k < shares.length; k += 3, to += 3) {
    for (let c = 0, from = t * 27; c < 9; c++, from++) mix[c] = shares[k] * corners[from] + shares[k + 1] * corners[from + 9] + shares[k + 2] * corners[from + 18];
    const von = Math.sqrt(1.5 * (mix[3] ** 2 + mix[4] ** 2 + mix[5] ** 2) + 3 * (mix[6] ** 2 + mix[7] ** 2 + mix[8] ** 2));
    const color = 3 * Math.min(255, Math.round(255 * von / top));
    for (let c = 0; c < 3; c++) { pos[to + c] = mix[c]; nor[to + c] = normals[t * 9 + c]; col[to + c] = JET[color + c]; }
  }
  return gpu ? fillVao(gpu, pos, nor, col) : makeVao(pos, nor, col);
}
function paintSkin(m, normals, top) {
  const corners = new Float32Array(m.tris.length * 9);
  m.tris.forEach((node, i) => { corners.set(m.place.subarray(node * 3, node * 3 + 3), i * 9); corners.set(m.sigma.subarray(node * 6, node * 6 + 6), i * 9 + 3); });
  paintStress(m.gpu, corners, normals, top);
}
// The face of a section through the tetrahedra, with place and stress between their nodes.
function paintCut(m, top) {
  const k = section.axis, side = section.normal[k], { place, sigma, cells } = m, corners = [];
  const above = node => side * place[node * 3 + k] - section.d;
  const crossing = (a, b) => {
    const u = above(a) / (above(a) - above(b)), mix = (list, at, bt) => list[at] + (list[bt] - list[at]) * u;
    for (let c = 0; c < 3; c++) corners.push(mix(place, a * 3 + c, b * 3 + c));
    for (let c = 0; c < 6; c++) corners.push(mix(sigma, a * 6 + c, b * 6 + c));
  };
  for (let t = 0; t < cells.length; t += 4) {
    const out = [], kept = [];
    for (let i = t; i < t + 4; i++) (above(cells[i]) > 0 ? out : kept).push(cells[i]);
    if (!out.length || !kept.length) continue;
    if (out.length === 2) for (const [a, b] of [[0, 0], [0, 1], [1, 1], [0, 0], [1, 1], [1, 0]]) crossing(out[a], kept[b]);
    else for (const other of out.length === 1 ? kept : out) crossing(...(out.length === 1 ? [out[0], other] : [other, kept[0]]));
  }
  m.cut = paintStress(m.cut, corners, Float32Array.from({ length: corners.length / 3 }, (_, i) => section.normal[i % 3]), top);
}
const middle = (list, tri) => [0, 1, 2].map(k => (list[tri * 9 + k] + list[tri * 9 + k + 3] + list[tri * 9 + k + 6]) / 3);
function nearestTri(m, at) {
  let best = 0, least = Infinity;
  for (let i = 0; i < m.rest.length / 9; i++) { const away = V3.len(V3.sub(middle(m.rest, i), at)); if (away < least) { least = away; best = i; } }
  return best;
}
// The model as it is drawn: bent and colored for the load of now. Null until its lists are unpacked.
function getStressGpu(st) {
  if (!KERNEL_UP) return null;
  if (!stressCache.has(st.id) && !st.basis) stressCache.set(st.id, oneLoadModel(st));
  const m = stressCache.get(st.id);
  if (!m) return null;
  const top = colorTop(st), key = `${st.force} ${exaggerateBending} ${top}`;
  if (m.key === key) return m;
  const moved = underLoad(m, m.disp, 3, st.force), reach = furthest(moved), times = Math.min(bendFactor(st), BEND_MOST * V3.len(V3.sub(m.hi, m.lo)) / Math.max(1e-6, reach)), bend = exaggerateBending ? times : 0;
  const { pos, nor, col, element } = T3Kernel.feaEval(m.h, st.force, { bend, red: top });
  Object.assign(m, { key, cutKey: '', times, bent: pos.slice(), reach, place: m.nodes.map((x, i) => x + bend * moved[i]) });
  const node = (list, i) => [...list.slice(i * 3, i * 3 + 3)];
  if (m.s) {
    m.sigma = underLoad(m, m.s, 6, st.force);
    paintSkin(m, nor, top);
    return Object.assign(m, { peakAt: node(m.place, element), peakPt: node(m.nodes, element) });
  }
  fillVao(m.gpu, pos, nor, col);
  const tri = m.first.get(element), mean = list => [0, 1, 2, 3].map(n => node(list, m.tets[element * 4 + n])).reduce((sum, p) => V3.add(sum, V3.scale(p, 0.25)), [0, 0, 0]);
  return Object.assign(m, tri === undefined ? { peakAt: mean(m.place), peakPt: mean(m.nodes) } : { peakAt: middle(m.bent, tri), peakPt: middle(m.rest, tri) });
}

// The load --------------------------------------------------------------------------------------
const kgOf = st => V3.len(st.force) / KGF;
const kgText = kg => kg < 0.1 ? `${Number((kg * 1000).toPrecision(2))} g` : `${Number(kg.toPrecision(kg >= 10 ? 3 : 2))} kg`;
const mpa = x => Number(x.toFixed(2)) || Number(x.toPrecision(2));
const yieldKg = st => !rated(st) ? null : st.yieldLoadKg ?? Number((st.yieldMpa / st.peak * kgOf(st)).toPrecision(2));
const yieldLine = st => rated(st) ? T(`約 ${kgText(yieldKg(st))} で変形し始める（目安）`, `Starts to yield ~${kgText(yieldKg(st))} (estimate)`) : T('未評価', 'Not evaluated');
const turnable = st => Boolean(st.basis && stressCache.has(st.id));
const weakRatio = st => turnable(st) && st.weakestRatio || 1;
// The right end of the load slider in kg. It depends on place and direction only, so it stands still while one pulls.
const sliderTop = st => rated(st) ? Math.max(1.3 * yieldKg(st), 1.5 * V3.len(solvedCase(st).force) / KGF) : 4 * V3.len(solvedCase(st).force) / KGF;
// The load that the engine calculated at this place. It is the only one whose 95th percentile is known.
const solvedCase = st => st.solved || st.saved || st;

// Rates the load of now as strength() in stress.py does. test_fea_interactive.py compares the two.
function judge(st, peak, p95) {
  const limit = st.yieldMpa, filtered = p95 == null ? null : Math.max(p95, 0.72 * peak), sf = limit ? limit / peak : null, calm = limit && filtered ? limit / filtered : null;
  const rawVerdict = !limit ? 'notEvaluated' : sf >= st.targetSf ? 'pass' : calm >= st.targetSf ? 'review' : sf >= 1 ? 'marginal' : 'weak';
  const strainLimit = st.linearStrainLimitPct ?? 5.0;
  const peakStrainPct = st.young > 0 ? 100 * peak / st.young : null;
  const overStrain = rawVerdict !== 'weak' && peakStrainPct != null && peakStrainPct > strainLimit;
  const verdict = overStrain ? 'notEvaluated' : rawVerdict;
  const ratedNow = verdict !== 'notEvaluated';
  Object.assign(st, {
    peak: mpa(peak), p95: filtered && mpa(p95), filteredStress: filtered && mpa(filtered), verdict, verdictText: DATA.verdicts[verdict].en,
    peakStrainPct: peakStrainPct == null ? null : Number(peakStrainPct.toFixed(2)),
    strainRegime: overStrain ? 'large_strain' : 'small_strain',
    safetyFactor: ratedNow && sf != null ? Number(sf.toFixed(2)) : null,
    filteredSafetyFactor: ratedNow && calm != null ? Number(calm.toFixed(2)) : null,
    peakPctStrength: limit ? Number(Math.min(999, 100 * peak / limit).toFixed(1)) : null,
    weakestRatio: st.weakestPeakMpaPerN * V3.len(st.force) / peak,
    yieldLoadKg: ratedNow && limit ? Number((limit / peak * kgOf(st)).toPrecision(2)) : null,
    ...(ratedNow ? {} : { yieldText: '' }),
    ja: { ...st.ja, [DATA.verdicts[verdict].en]: DATA.verdicts[verdict].ja },
    reason: overStrain
      ? T(`最大ひずみ（${peakStrainPct.toFixed(1)}%）が微小変形仮定の上限（${strainLimit}%）を超えています。大変形・超弾性域の強度は未評価です。`,
          `Peak linear strain (${peakStrainPct.toFixed(1)}%) exceeds the ${strainLimit}% small-strain validity limit. Large-deformation / hyperelastic strength is not evaluated.`)
      : !limit ? st.reason
      : verdict === 'review' ? T('目標に届くのは平滑化した値だけで、最大応力では届きません。印刷の前に、応力が最大の角を確かめてください。', 'Only the filtered value reaches the target, the peak does not. Inspect the peak corner before printing.') : '',
  });
}
const keepOriginal = st => { st.saved ||= { ...st, model: stressCache.get(st.id) }; };
function setLoad(st, force) {
  if (!getStressGpu(st) || !(V3.len(force) > 0)) return;
  keepOriginal(st);
  const m = stressCache.get(st.id), was = solvedCase(st), size = V3.len(force) / V3.len(was.force);
  const along = V3.dot(V3.norm(force), V3.norm(was.force)), same = Math.abs(along) > 0.99999;
  st.force = force;
  judge(st, T3Kernel.feaEval(m.h, force).peak, same && was.p95 != null ? was.p95 * size : null);
  m.key = '';
  getStressGpu(st);
  Object.assign(st, { displacement: Number((same ? was.displacement * size : m.reach).toFixed(3)), peakPt: m.peakPt, surfacePeak: null });
  paintStrength(st);
}
function resetLoad(st) {
  const { model, ...original } = st.saved || {};
  if (!model) return;
  const now = stressCache.get(st.id);
  if (now !== model) now.h.close();
  stressCache.set(st.id, model); model.key = '';
  Object.assign(st, { solved: null, moving: null }, original, { saved: null });
  paintStrength(st);
}
async function moveSite(st, at) {
  const turn = st.moving = { at }, size = V3.len(st.force);
  paintStrength(st);
  const answer = await callTool('/fea/move-site', { study: st.id, revision: DATA.revision, loadOriginMm: at, loadDir: V3.norm(st.force), loadN: size });
  const model = answer.ok ? await openBasis(st, answer.basis) : null;
  if (st.moving !== turn) return model?.h.close(); // reset, or already on the way to another place
  st.moving = null;
  if (!model) { showToast(answer.error || T('計算できませんでした', 'The calculation failed'), 5000); return paintStrength(st); }
  keepOriginal(st);
  const old = stressCache.get(st.id), { ok, study, version, basis, solveMs, force, ja, ...now } = answer;
  if (old !== st.saved.model) old.h.close();
  stressCache.set(st.id, model);
  const asked = st.force; // it may have been changed while the server was calculating
  Object.assign(st, now, { ja: { ...st.ja, ...ja }, loadCenter: now.loadOriginMm, loadedFace: T('動かした位置', 'moved'), solved: { force, peak: now.peak, p95: now.p95, displacement: now.displacement } });
  setLoad(st, asked);
}

// The card and the dock ---------------------------------------------------------------------------
// Everything that follows the load is a function of the study. paintStrength() replaces only these texts, so a slider keeps its grip.
const peakPct = st => st.peakPctStrength > 0 ? `${st.peakPctStrength}%` : percent(st.peak / st.yieldMpa * 100);
const newtons = st => `${Number(V3.len(st.force).toPrecision(3))} N`;
const at100 = (st, kg) => Math.max(0, Math.min(100, 100 * kg / sliderTop(st))).toFixed(2);
const SF = () => T('安全率', 'SF');
const LIVE = {
  banner: st => `<div class="sf-banner ${safetyStatus(st).cls}">${safetyHead(st)}<div class="yield-line">${yieldLine(st)}</div>
    <div class="sf-sub"><span>${esc(st.partLabel || st.partId)} · ${newtons(st)}</span><span>${T('目標', 'Target')} ${st.targetSf.toFixed(1)}×</span></div>
    ${[said(st.reason, st.ja), ...(st.solved ? st.warnings || [] : []).filter(w => w.code !== 'weaker_direction').map(w => w[JAPANESE ? 'ja' : 'en'])].filter(Boolean).map(x => `<div class="sf-note">${esc(x)}</div>`).join('')}</div>`,
  load: st => `<span>${T('荷重', 'Applied load')} <b>${kgText(kgOf(st))}</b></span><span>${T('安全余裕', 'Safety margin')} <b>${rated(st) ? `${sfText(st.safetyFactor)}×` : T('未評価', 'Not evaluated')}</b></span>`,
  track: st => `<i class="lt-used" style="width:${at100(st, kgOf(st))}%;background-size:${rated(st) ? 100 * yieldKg(st) / Math.min(kgOf(st), sliderTop(st)) : 400}% 100%"></i>${!rated(st) || yieldKg(st) <= kgOf(st) ? ''
    : `<i class="lt-free" style="left:${at100(st, kgOf(st))}%;right:${100 - at100(st, yieldKg(st))}%"></i>`}${rated(st) ? `<i class="lt-limit" style="left:${at100(st, yieldKg(st))}%"></i>` : ''}`,
  weak: st => weakRatio(st) >= DATA.weakerFrom ? `<button type="button" class="action-btn weak-dir" id="btn-weak-dir" title="${T('矢印をいちばん弱い向きに向けます', 'Turns the arrow to the weakest direction')}">${T('弱い向き', 'Weaker direction')}: ${sfText(weakRatio(st))}×</button>` : '',
  reset: st => st.saved ? `<button type="button" class="action-btn" id="btn-load-reset">${T('荷重を戻す', 'Reset load')}</button>` : '',
  bend: st => `×${Number((getStressGpu(st)?.times ?? BEND).toPrecision(2))}`,
  metrics: st => `<div class="sf-metric"><span>${T('最大応力', 'Peak von Mises')}</span><b>${st.peak} MPa</b><small>${esc(peakShare(st))} · ${SF()} ${factor(st.safetyFactor)}</small></div>
    <div class="sf-metric"><span>${T('平滑化した値（参考）', 'Filtered (reference)')}</span><b>${st.filteredStress == null ? T('未評価', 'Not evaluated') : `${st.filteredStress} MPa`}</b><small>${st.filteredStress == null ? T('この向きでは計算していません', 'not calculated for this direction') : `${T('95% 点か最大の 72%', 'p95 or 72% of peak')} · ${SF()} ${factor(st.filteredSafetyFactor)}`}</small></div>`,
  margin: st => `<div class="margin-labels"><span>${T('この荷重での最大応力', 'Peak at this load')}</span><span>${T('降伏強度（推定）', 'Estimated yield')}</span></div>
    <div class="margin-vals"><span>${esc(peakShare(st))}</span><span>${yieldText(st)}</span></div>${marginBar(st.safetyFactor)}`,
  facts: st => [[T('部品', 'Part'), st.partLabel || st.partId], [T('固定 / 荷重の面', 'Fixed / Loaded'), `${st.fixedFace || T('固定', 'clamp')} / ${st.loadedFace || T('荷重', 'load')}`],
    [T('力', 'Force'), `${st.force.map(x => Number(x.toFixed(2))).join(', ')} N`], [T('最大応力 / 表面の最大', 'Peak / Surface peak'), `${st.peak} / ${st.surfacePeak ?? '–'} MPa`],
    [T('95% 点', '95th percentile'), st.p95 == null ? T('未評価', 'Not evaluated') : `${st.p95} MPa`], [T('最大たわみ', 'Max deflection'), `${st.displacement} mm`],
    [T(`材料（${st.material}）`, `Material (${st.material})`), `E=${st.young} MPa · ${T('降伏', 'Yield')}≈${yieldText(st)}`], [T('メッシュ', 'Mesh'), T(`二次四面体 ${st.elements} 個`, `${st.elements} quad tets`)]].map(([k, v]) => `<div class="kv"><span>${esc(k)}</span><b>${esc(v)}</b></div>`).join(''),
  scale: st => mpaScaleHtml(st),
};
const followed = (key, st, cls = '') => `<div class="${cls}" data-live="${key}">${LIVE[key](st)}</div>`;
const loadLabel = st => said(st.loadLabel, st.ja) || T('荷重', 'Load'), fixLabel = st => said(st.fixLabel, st.ja) || T('固定', 'Fixed');
const strengthCard = st => `<div class="drawer-scroll">
  ${followed('banner', st)}
  ${followed('weak', st)}
  <div class="load-box">${followed('load', st, 'load-vals')}
    <div class="load-track"><div class="lt-bar" data-live="track">${LIVE.track(st)}</div><input type="range" id="sl-load" min="1" max="1000" step="any" value="${at100(st, kgOf(st)) * 10}" aria-label="${T('荷重', 'Applied load')}"></div>
  </div>
  <div class="btn-pair"><button class="action-btn" id="btn-find-weak">${T('最大応力点', 'Find weak point')}</button>${followed('reset', st)}</div>
  <div class="toggle-row"><span>${T('たわみ強調', 'Exaggerate bending')} <span class="mono" data-live="bend">${LIVE.bend(st)}</span></span><button class="switch ${exaggerateBending ? 'on' : ''}" id="sw-bend" role="switch" aria-checked="${exaggerateBending}" aria-label="${T('たわみ強調', 'Exaggerate bending')}"></button></div>
  <details class="details-fold"><summary>${T('計算の詳細と前提', 'Analysis details &amp; assumptions')}</summary>
    ${followed('metrics', st, 'sf-grid')}${followed('margin', st, 'margin-wrap')}${followed('facts', st, 'details-box')}
    <div class="caption">${esc(said(st.disclaimer, st.ja) || T('線形静解析（等方性）による目安です。印刷の層による強さの違いと応力の集中は、実物の試験で確かめてください。', 'Linear static isotropic FEA estimate; 3D-printed layer anisotropy and stress concentrations require physical testing.'))}</div>
  </details>
  <div class="caption" id="fea-disclaimer">${T('このシミュレーションは未検証であり、誤差を含みます。', 'This simulation is unverified and can be wrong.')}</div>
</div>`;
const strengthDock = st => `
  ${section.on && turnable(st) ? `<div class="dock-sub open" id="section-row"><span class="seg" role="group" aria-label="${T('断面の向き', 'Section axis')}">${['X', 'Y', 'Z'].map((name, k) => `<button data-axis="${k}" class="${k === section.axis ? 'on' : ''}" aria-pressed="${k === section.axis}">${name}</button>`).join('')}</span>
    <input type="range" id="sl-section" min="2" max="98" step="any" value="${section.share * 100}" aria-label="${T('断面の位置', 'Place of the section')}"></div>` : ''}
  <div class="dock-sub open" data-live="scale">${LIVE.scale(st)}</div>
  <div class="dock">
    <button class="dock-btn" id="st-explain">${T('結果の説明', 'Explain<span class="wide-only"> result</span>')}</button>
    <button class="dock-btn" id="st-force" title="${T('別の荷重条件を頼む', 'Request a new load case')}">${T('荷重条件', 'Load case')}</button>
    ${turnable(st) ? `<button class="dock-btn ${section.on ? 'primary' : ''}" id="st-section" aria-pressed="${section.on}">${T('断面', 'Section')}</button>` : ''}
    <button class="dock-btn cta" id="dock-change">${T('変更', 'Change')}</button>
  </div>`;
function paintStrength(st) {
  const tab = document.querySelector(`#tabstrip [data-tab="${st.id}"]`);
  tab.querySelector('.dot').style.background = safetyStatus(st).color;
  tab.querySelector('.nt-edited')?.remove();
  if (st.saved) tab.insertAdjacentHTML('beforeend', `<small class="nt-edited">${T('(変更中)', '(edited)')}</small>`);
  if (activeStudy() !== st) return;
  for (const el of document.querySelectorAll('[data-live]')) {
    const html = LIVE[el.dataset.live](st);
    if (el.painted !== html) { el.innerHTML = html; el.painted = html; }
  }
  const slider = document.getElementById('sl-load');
  if (slider && Math.abs(slider.value - at100(st, kgOf(st)) * 10) > 0.2) slider.value = at100(st, kgOf(st)) * 10;
}
function aimSection(st, axis) {
  // The side that faces the viewer goes away.
  const m = getStressGpu(st), side = getEye()[axis] < (m.lo[axis] + m.hi[axis]) / 2 ? -1 : 1;
  Object.assign(section, { axis, normal: [0, 1, 2].map(k => k === axis ? side : 0) });
}
const explained = st => {
  const load = `${kgText(kgOf(st))} (${newtons(st)})`, status = safetyStatus(st).text;
  if (!rated(st)) return T(`荷重 ${load} で最大応力 ${st.peak} MPa、最大たわみ ${st.displacement} mm。材料の降伏強度が分からないため、耐えられるかは判定していません。`,
    `Under ${load} the peak stress is ${st.peak} MPa and the largest deflection ${st.displacement} mm. The yield strength of the material is unknown, so whether it holds is not evaluated.`);
  return T(`${status}: 荷重 ${load} で最大応力 ${st.peak} MPa、${peakShare(st)}。安全率は ${factor(st.safetyFactor)}（目標 ${st.targetSf.toFixed(1)}×）、最大たわみは ${st.displacement} mm。${yieldLine(st)}。`,
    `${status}: under ${load} the peak stress is ${st.peak} MPa, ${peakShare(st)}. Safety factor ${factor(st.safetyFactor)} (target ${st.targetSf.toFixed(1)}×), largest deflection ${st.displacement} mm. ${yieldLine(st)}.`);
};
const STUDY_CLICKS = {
  'btn-weak-dir': st => { const n = V3.len(st.force), side = V3.dot(st.weakestDir, st.force) < 0 ? -n : n; setLoad(st, V3.scale(st.weakestDir, side)); showArrow(st); },
  'btn-load-reset': st => { resetLoad(st); showArrow(st); },
  'sw-bend': (st, b) => { exaggerateBending = !exaggerateBending; b.classList.toggle('on', exaggerateBending); b.setAttribute('aria-checked', String(exaggerateBending)); paintStrength(st); },
  'btn-find-weak': st => {
    flyTo(st.peakPt, partSpan(st).radius * 1.15 * Math.max(1, Math.min(1.8, canvas.clientHeight / Math.max(1, canvas.clientWidth))));
    showToast(`${T('最大応力', 'Peak')} ${st.peak} MPa (${peakShare(st)} · ${SF()} ${factor(st.safetyFactor)})`);
  },
  'st-explain': st => showToast(explained(st), 9000),
  'st-force': () => { setAnnotateMode(true); showToast(T('力をかける面、または固定する面をタップ', 'Click a face to request a new force or clamp load case')); },
  'st-section': st => {
    section.on = !section.on;
    const size = V3.sub(stressCache.get(st.id).hi, stressCache.get(st.id).lo);
    if (section.on) aimSection(st, size[0] < size[1] ? 0 : 1); // along the part, where bending shows
    if (section.on && canvas.clientWidth <= 560) foldSheet(true); // on a phone the sheet would hide what the section shows
    renderDock();
  },
};
document.getElementById('stage').addEventListener('click', e => {
  const st = activeStudy(), b = st && e.target.closest('button');
  if (!b) return;
  if (b.dataset.axis) { aimSection(st, Number(b.dataset.axis)); renderDock(); } else STUDY_CLICKS[b.id]?.(st, b);
});
document.getElementById('stage').addEventListener('input', e => {
  const st = activeStudy();
  if (st && e.target.id === 'sl-load') setLoad(st, V3.scale(V3.norm(st.force), e.target.value / 1000 * sliderTop(st) * KGF));
  if (st && e.target.id === 'sl-section') section.share = e.target.value / 100;
});

// The force arrow -----------------------------------------------------------------------------------
// Its point stands on the load, its tail ends in a ball. Lengths are shares of the `radius` of the part. The length follows the root of the
// load up to the right end of the slider for the load as designed, so that a small load is still seen and a large one stays
// on the screen. 0.25 to 0.7 is sensible for both ends.
const HEAD = 0.16, BALL = 0.052, SHORT = 0.28, LONG = 0.62;
const arrowHead = buildRound([[0, 0], [0.36, -1], [0, -1]], EXACT), arrowShaft = buildRound([[1, 0], [1, -1]], EXACT);
const fullLoad = st => sliderTop(original(st)); // kg
const arrowLength = (st, kg) => partSpan(st).radius * (SHORT + (LONG - SHORT) * Math.sqrt(Math.min(1, kg / fullLoad(st))));
const loadOfLength = (st, length) => fullLoad(st) * Math.max(0.03, Math.min(1, (length / partSpan(st).radius - SHORT) / (LONG - SHORT))) ** 2;
const pulled = () => held?.h === forceArrow ? held.g : null;
let hotGrip = null; // what the mouse is on
const loadPlace = st => st.loadOriginMm || st.loadCenter;
function arrowNow(st) {
  const m = getStressGpu(st), origin = loadPlace(st);
  if (!m || !origin) return null;
  const g = pulled(), site = (g || st.moving)?.site || st.moving?.at;
  if (m.site !== String(origin)) Object.assign(m, { site: String(origin), siteTri: nearestTri(m, origin) });
  // It goes along with the bent surface.
  const at = site || V3.add(origin, V3.sub(middle(m.bent, m.siteTri), middle(m.rest, m.siteTri)));
  const dir = V3.norm(st.force), length = arrowLength(st, kgOf(st));
  return { at, dir, length, radius: partSpan(st).radius, tail: V3.sub(at, V3.scale(dir, length)), color: site ? NEW_SITE : EXACT, hot: g ? g.grip : hotGrip };
}
// How far the arrow of a study may reach, for the camera.
function arrowSpan(st) {
  const at = loadPlace(st);
  return at && V3.len(st.force) ? [...at, ...V3.sub(at, V3.scale(V3.norm(st.force), partSpan(st).radius * (LONG + 2 * BALL)))] : [];
}
// After the arrow was turned without a pointer its ball may be under the panel or off the screen.
function showArrow(st) {
  const arrow = arrowNow(st), w = canvas.clientWidth, h = canvas.clientHeight, { left, right, top, bottom } = freeArea();
  const p = arrow && project2D(cameraVp(w, h), arrow.tail, w, h);
  if (arrow && !(p && p[0] > left && p[0] < right && p[1] > top && p[1] < bottom)) frameAroundPanel();
}
function alongAxis({ at, dir }, wide, long, from = 0) {
  const u = V3.norm(V3.cross(Math.abs(dir[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0], dir)), v = V3.cross(dir, u), o = V3.sub(at, V3.scale(dir, from));
  return new Float32Array([...V3.scale(u, wide), 0, ...V3.scale(v, wide), 0, ...V3.scale(dir, long), 0, ...o, 1]);
}
function drawArrow(vp, arrow) {
  const { at, dir, length, radius, tail, color, hot } = arrow, head = radius * HEAD, r = radius * BALL;
  const shapes = [['site', arrowHead, alongAxis(arrow, head, head)], ['size', arrowShaft, alongAxis(arrow, radius * 0.018, length - head, head)], ['tilt', markerSphere, new Float32Array([r,0,0,0, 0,r,0,0, 0,0,r,0, ...tail,1])]];
  gl.uniform1i(U.mode, 0);
  // First as a ghost through the part, so that it is never lost behind it.
  for (const alpha of [0.35, 1]) {
    if (alpha < 1) gl.disable(gl.DEPTH_TEST); else gl.enable(gl.DEPTH_TEST);
    gl.uniform1f(U.alpha, alpha);
    for (const [grip, gpu, model] of shapes) {
      gl.uniform4f(U.tint, ...(grip === hot ? color.map(x => x + (1 - x) * 0.45) : color), 1); gl.uniform1f(U.boost, grip === hot ? 0.12 : 0);
      gl.uniformMatrix4fv(U.model, false, model); gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, model));
      gl.bindVertexArray(gpu.vao); gl.drawArrays(gl.TRIANGLES, 0, gpu.count);
    }
  }
  gl.uniform4f(U.tint, 0, 0, 0, 0); gl.uniform1f(U.boost, 0);
  if (!hot) return;
  const middleOf = { tilt: tail, size: V3.sub(at, V3.scale(dir, (length + head) / 2)), site: V3.sub(at, V3.scale(dir, head / 2)) }[hot];
  const ring = ringAt(middleOf, radius * 0.1);
  drawDynLines(vp, ring, ring.map(() => 1));
}
// A circle that faces the viewer, as separate lines.
function ringAt(place, r, parts = 40) {
  const look = V3.norm(V3.sub(getEye(), place)), u = V3.norm(V3.cross(Math.abs(look[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0], look)), v = V3.cross(look, u);
  const on = i => { const a = i / parts * 2 * Math.PI; return V3.add(place, V3.add(V3.scale(u, r * Math.cos(a)), V3.scale(v, r * Math.sin(a)))); };
  return Array.from({ length: parts }, (_, i) => [...on(i), ...on(i + 1)]).flat();
}
// What the pointer is on: the end with the ball turns the load, the shaft makes it larger or smaller, the point moves it.
// Anything this near to the arrow counts, because it is a thin line and a fingertip covers about 45 px. 40 to 48 is sensible.
const HIT_PX = 40, HIT_TOUCH_PX = 46, END_SHARE = 0.3; // each end takes this share of the arrow, or HIT_PX if that is less
function arrowGrip(e, st) {
  const arrow = st && getStressGpu(st) && arrowNow(st), r = canvas.getBoundingClientRect();
  if (!arrow || editorTool !== 'select') return null;
  const vp = cameraVp(r.width, r.height), tip = project2D(vp, arrow.at, r.width, r.height), tail = project2D(vp, arrow.tail, r.width, r.height);
  if (!tip || !tail) return null;
  const x = [e.clientX - r.left - tail[0], e.clientY - r.top - tail[1]], way = [tip[0] - tail[0], tip[1] - tail[1]], long = Math.hypot(...way);
  const along = Math.max(0, Math.min(1, (x[0] * way[0] + x[1] * way[1]) / (long ** 2 || 1))), end = Math.min(HIT_PX, long * END_SHARE);
  if (Math.hypot(x[0] - way[0] * along, x[1] - way[1] * along) > (e.pointerType === 'touch' ? HIT_TOUCH_PX : HIT_PX)) return null;
  const grip = !turnable(st) ? 'size' : along * long <= end ? 'tilt' : (1 - along) * long <= end ? 'site' : 'size', piece = grip === 'site' ? way : [0, 0];
  // From the pointer to the piece, so that it does not jump to the pointer.
  return { ...arrow, grip, away: [piece[0] - x[0], piece[1] - x[1]], across: Math.atan2(way[1], way[0]) };
}
const forceArrow = {
  take(e) {
    const st = left(e) && !e.shiftKey && activeStudy(), g = st && !st.moving && arrowGrip(e, st);
    if (!g) return;
    canvas.style.cursor = '';
    canvas.classList.add('grabbing-part');
    if (g.grip === 'site' && !DATA.liveServer) showToast(T('荷重の位置を動かすには Studio（t3build studio）が必要です。大きさと向きは、このページでも正確に計算します', 'Moving the load to another place needs the live Studio (t3build studio). Its size and direction stay exact on this page'), 5000);
    const { ro, rd } = pointerRay(e);
    return { ...g, st, force: st.force, from: alongLine(ro, rd, g.at, g.dir) };
  },
  move(e, g) {
    const [dx, dy] = g.grip === 'size' ? [0, 0] : g.away, { ro, rd } = pointerRay({ clientX: e.clientX + dx, clientY: e.clientY + dy }), { st, at, dir, length } = g;
    if (g.grip === 'size') {
      const now = alongLine(ro, rd, at, dir), wanted = length + g.from - now, before = V3.len(g.force) / KGF;
      if (now === null || g.from === null) return;
      // The arrow gets as much longer as the pointer moves along it. A load beyond the longest arrow, set with the slider, only changes when pulled shorter.
      setLoad(st, V3.scale(dir, KGF * (before > fullLoad(st) && wanted >= length ? before : loadOfLength(st, wanted))));
    } else if (g.grip === 'tilt') {
      // The ball runs on a sphere around the load. Of the two places under the pointer the one nearer to it counts.
      const w = V3.sub(at, ro), mid = V3.dot(w, rd), off = V3.sub(V3.add(ro, V3.scale(rd, mid)), at), half = Math.sqrt(Math.max(0, length ** 2 - V3.dot(off, off)));
      const [tail] = [-half, half].map(x => V3.norm(V3.add(off, V3.scale(rd, x)))).sort((a, b) => V3.dot(b, g.tail) - V3.dot(a, g.tail));
      g.tail = tail;
      setLoad(st, V3.scale(tail, -V3.len(g.force)));
    } else if (DATA.liveServer) {
      const part = DATA.parts.indexOf(studyPart(st)), hit = T3Kernel.bvhPick(ro, rd, DATA.parts.flatMap(() => [...M4.ident()]), DATA.parts.map((_, i) => i === part));
      g.site = T3Kernel.bvhSnap(part, hit ? hit.hitCad : V3.add(ro, V3.scale(rd, V3.dot(V3.sub(at, ro), rd))))?.at;
    }
  },
  end(e, g) { canvas.classList.remove('grabbing-part'); if (g.site) moveSite(g.st, g.site); },
  cancel(g) { canvas.classList.remove('grabbing-part'); if (g.st.force !== g.force) setLoad(g.st, g.force); },
};
const GRIP_SAYS = { tilt: () => T('ドラッグで向きを変える', 'Drag to turn the load'), size: () => T('ドラッグで大きさを変える', 'Drag to change the load'), site: () => T('ドラッグで位置を動かす', 'Drag to move the load') };
const RESIZE = ['ew-resize', 'nwse-resize', 'ns-resize', 'nesw-resize']; // for a shaft at 0, 45, 90 and 135 degrees on the screen
const GRIP_CURSOR = { tilt: () => 'grab', size: g => RESIZE[(Math.round(g.across / (Math.PI / 4)) + 4) % 4], site: () => 'move' };
function hoverArrow(e) {
  const g = e && arrowGrip(e, activeStudy());
  hotGrip = g ? g.grip : null;
  canvas.style.cursor = g ? GRIP_CURSOR[g.grip](g) : '';
  canvas.title = g ? GRIP_SAYS[g.grip]() : '';
}

// Drawing ----------------------------------------------------------------------------------------------
// Outlines come as separate edges of the mesh. `share` is how much of each piece of `step` mm is drawn.
function outline(segments, step, share) {
  return (segments || []).flatMap(([a, b]) => {
    const n = Math.max(1, Math.round(V3.len(V3.sub(b, a)) / step)), way = V3.sub(b, a);
    return Array.from({ length: n }, (_, i) => [...V3.add(a, V3.scale(way, i / n)), ...V3.add(a, V3.scale(way, (i + share) / n))]).flat();
  });
}
function cutGpu(st, m) {
  const k = section.axis, side = section.normal[k], key = `${section.normal} ${section.share}`;
  section.d = side * (m.lo[k] + (m.hi[k] - m.lo[k]) * (side > 0 ? 1 - section.share : section.share));
  if (m.cutKey === key) return m.cut;
  m.cutKey = key;
  if (m.s) paintCut(m, colorTop(st));
  else {
    const { pos, nor, col } = T3Kernel.feaCutaway(m.h, section.normal, section.d, colorTop(st));
    m.cut = m.cut ? fillVao(m.cut, pos, nor, col) : makeVao(pos, nor, col);
  }
  return m.cut;
}
// `say` puts a label at a place of the model. With the middle of the part as well, it stands off on the far side of it.
function drawStudy(vp, st, say) {
  const m = getStressGpu(st);
  if (!m) return [say('fixed', KERNEL_UP ? T('準備中...', 'Loading...') : T('3D の計算が動いていません', 'The 3D calculation does not run'), center)];
  const cut = section.on && turnable(st), face = cut && cutGpu(st, m);
  m.edges ||= st.ec ? buildEdgeVao(st.e, [0.12, 0.14, 0.18]) : NOTHING;
  m.fixLines ||= outline(st.fixOutlineMm, partSpan(st).radius * 0.045, 0.55);
  if (m.loadLines?.of !== st.loadOutlineMm) m.loadLines = Object.assign(outline(st.loadOutlineMm, 1e9, 1), { of: st.loadOutlineMm });
  gl.uniformMatrix4fv(U.model, false, M4.ident());
  gl.uniformMatrix4fv(U.mvp, false, vp);
  gl.uniform1f(U.boost, 0);
  if (shadeMode !== 'wire') {
    gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.0, 1.0);
    gl.uniform1i(U.mode, 0); gl.uniform1f(U.alpha, shadeMode === 'xray' ? 0.45 : 1.0);
    // The kernel cuts the skin of an older study too. A newer one leaves that to the shader.
    if (!cut || m.s) {
      if (cut) gl.uniform4f(U.cut, ...section.normal, section.d);
      gl.bindVertexArray(m.gpu.vao); gl.drawArrays(gl.TRIANGLES, 0, m.gpu.count);
      gl.uniform4f(U.cut, 0, 0, 0, 0);
    }
    if (cut) { gl.bindVertexArray(face.vao); gl.drawArrays(gl.TRIANGLES, 0, face.count); }
    gl.disable(gl.POLYGON_OFFSET_FILL);
  }
  if (cut) gl.uniform4f(U.cut, ...section.normal, section.d);
  gl.uniform1i(U.mode, 1); gl.uniform1f(U.alpha, shadeMode === 'wire' ? 0.85 : 0.45);
  gl.bindVertexArray(m.edges.vao); gl.drawArrays(gl.LINES, 0, m.edges.count);
  gl.uniform4f(U.cut, 0, 0, 0, 0);
  drawDynLines(vp, m.fixLines, m.fixLines.map(() => 1));
  const arrow = arrowNow(st), ball = arrow && project2D(vp, arrow.tail, canvas.clientWidth, canvas.clientHeight);
  if (ball) keepClear.push(ball);
  if (arrow?.color === EXACT) drawDynLines(vp, m.loadLines, m.loadLines.map((_, i) => EXACT[i % 3]));
  if (arrow) drawArrow(vp, arrow);
  return [
    ...(cut && V3.dot(section.normal, m.peakAt) > section.d ? [] : [say('peak', rated(st) ? T(`最大応力 強度の ${peakPct(st)}`, `Peak ${peakPct(st)} of strength`) : T(`最大応力 ${st.peak} MPa（強度は未評価）`, `Peak ${st.peak} MPa (strength not evaluated)`), m.peakAt, partSpan(st).center)]),
    ...(arrow ? [say(st.moving ? 'load busy' : arrow.color === NEW_SITE ? 'load busy' : 'load', st.moving ? T('再計算中...', 'Recalculating...') : `${loadLabel(st)} ${kgText(kgOf(st))}`, V3.sub(arrow.tail, V3.scale(arrow.dir, arrow.radius * BALL * 1.6)))] : []),
    ...(st.fixOriginMm || st.fixedCenter ? [say('fixed', fixLabel(st), st.fixOriginMm || st.fixedCenter)] : []),
  ];
}
