// Strength tabs: one part under a load that can be changed. The kernel knows the stress for a force of 1 N along each axis,
// so every size and direction is exact and takes well under a millisecond, also without a server. Another place of the
// load is a new calculation, POST /fea/move-site.
const KGF = 9.80665; // N per kg of load
const WEAKER_FROM = 1.15; // how much more stress another direction must cause to be offered. 1.1 to 1.5 is sensible
const NEW_SITE = [0.23, 0.51, 0.96], EXACT = [0.72, 0.24, 0.94]; // blue while the load looks for a new place, purple while the numbers belong to it
let exaggerateBending = true;
const stressCache = new Map(); // study id -> its model in the kernel, with the last load that was painted
const section = { on: false, axis: 1, share: 0.5, normal: [0, -1, 0], d: 0 };
const studyPart = st => DATA.parts.find(p => p.id === st.partId);

function studyModel(h, { nodes, tets, tris, owner }) {
  const rest = T3Kernel.feaEval(h, [0, 0, 0]).pos.slice(), first = new Map();
  owner.forEach((element, i) => { if (!first.has(element)) first.set(element, i); });
  const lo = [0, 1, 2].map(k => { let x = Infinity; for (let i = k; i < rest.length; i += 3) x = Math.min(x, rest[i]); return x; });
  const hi = [0, 1, 2].map(k => { let x = -Infinity; for (let i = k; i < rest.length; i += 3) x = Math.max(x, rest[i]); return x; });
  return { h, rest, first, nodes, tets, tris, lo, hi, gpu: makeVao(rest, rest, rest), key: '', cutKey: '' };
}
async function openBasis(st, basis) {
  let lists;
  // feaLoad hands the unpacked lists to feaOpen. Here they also tell where the peak is.
  const h = await T3Kernel.feaLoad.call({ feaOpen: got => T3Kernel.feaOpen(lists = got) }, st.mesh, basis);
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

// Stress of the reddest color. It is below the peak, so that a single hot corner does not leave everything else blue.
// Under a larger load the scale only grows with the peak, so that more load looks redder.
const colorTop = st => { const o = st.saved || st; return Math.max(o.p95 * 1.35, o.peak * 0.55, st.peak * 0.55, 0.01); };
const BEND = 6, BEND_SHARE = 0.15; // times the real bending, but never further than this share of the part, or it looks snapped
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
  const m = stressCache.get(st.id), key = `${st.force} ${exaggerateBending} ${colorTop(st)}`;
  if (!m || m.key === key) return m || null;
  const real = T3Kernel.feaEval(m.h, st.force, { bend: 1 });
  m.reach = 0;
  for (let i = 0; i < m.rest.length; i += 3) m.reach = Math.max(m.reach, Math.hypot(real.pos[i] - m.rest[i], real.pos[i + 1] - m.rest[i + 1], real.pos[i + 2] - m.rest[i + 2]));
  m.bend = m.reach > 1e-6 ? Math.min(BEND, V3.len(V3.sub(m.hi, m.lo)) * BEND_SHARE / m.reach) : BEND;
  const { pos, nor, col, element } = T3Kernel.feaEval(m.h, st.force, { bend: exaggerateBending ? m.bend : 0, red: colorTop(st) });
  fillVao(m.gpu, pos, nor, col);
  const tri = m.first.get(element), corner = n => m.nodes.slice(m.tets[element * 4 + n] * 3, m.tets[element * 4 + n] * 3 + 3);
  const inside = tri === undefined && [0, 1, 2, 3].map(corner).reduce((sum, p) => V3.add(sum, V3.scale(p, 0.25)), [0, 0, 0]);
  Object.assign(m, { key, cutKey: '', bent: pos.slice(), peakAt: inside || middle(pos, tri), peakPt: inside || middle(m.rest, tri) });
  return m;
}
const bendFactor = st => getStressGpu(st)?.bend ?? BEND;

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
  const verdict = !limit ? 'notEvaluated' : sf >= st.targetSf ? 'pass' : calm >= st.targetSf ? 'review' : sf >= 1 ? 'marginal' : 'weak';
  Object.assign(st, {
    peak: mpa(peak), p95: filtered && mpa(p95), filteredStress: filtered && mpa(filtered), verdict, verdictText: DATA.verdicts[verdict].en,
    safetyFactor: sf && Number(sf.toFixed(2)), filteredSafetyFactor: calm && Number(calm.toFixed(2)), peakPctStrength: limit ? Number(Math.min(999, 100 * peak / limit).toFixed(1)) : null,
    weakestRatio: st.weakestPeakMpaPerN * V3.len(st.force) / peak,
    yieldLoadKg: limit ? Number((limit / peak * kgOf(st)).toPrecision(2)) : null, ja: { ...st.ja, [DATA.verdicts[verdict].en]: DATA.verdicts[verdict].ja },
    reason: !limit ? st.reason : verdict === 'review' ? T('目標に届くのは平滑化した値だけで、最大応力では届きません。印刷の前に、応力が最大の角を確かめてください。', 'Only the filtered value reaches the target, the peak does not. Inspect the peak corner before printing.') : '',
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
const LIVE = {
  banner: st => `<div class="sf-banner ${safetyStatus(st).cls}">${safetyHead(st)}<div class="yield-line">${yieldLine(st)}</div>
    <div class="sf-sub"><span>${esc(st.partLabel || st.partId)} · ${newtons(st)}</span><span>Target ${st.targetSf.toFixed(1)}×</span></div>
    ${[said(st.reason, st.ja), ...(st.solved ? st.warnings || [] : []).filter(w => w.code !== 'weaker_direction').map(w => w[JAPANESE ? 'ja' : 'en'])].filter(Boolean).map(x => `<div class="sf-note">${esc(x)}</div>`).join('')}</div>`,
  load: st => `<span>${T('かけている荷重', 'Applied load')} <b>${kgText(kgOf(st))}</b></span><span>${T('安全の余裕', 'Safety margin')} <b>${rated(st) ? `${sfText(st.safetyFactor)}×` : T('未評価', 'Not evaluated')}</b></span>`,
  track: st => `<i class="lt-used" style="width:${at100(st, kgOf(st))}%;background-size:${rated(st) ? 100 * yieldKg(st) / Math.min(kgOf(st), sliderTop(st)) : 400}% 100%"></i>${!rated(st) || yieldKg(st) <= kgOf(st) ? ''
    : `<i class="lt-free" style="left:${at100(st, kgOf(st))}%;right:${100 - at100(st, yieldKg(st))}%"></i>`}${rated(st) ? `<i class="lt-limit" style="left:${at100(st, yieldKg(st))}%"></i>` : ''}`,
  weak: st => weakRatio(st) > WEAKER_FROM ? `<button type="button" class="action-btn weak-dir" id="btn-weak-dir" title="${T('矢印をいちばん弱い向きに向けます', 'Turns the arrow to the weakest direction')}">${T('弱い向き', 'Weaker direction')}: ${sfText(weakRatio(st))}×</button>` : '',
  reset: st => st.saved ? `<button type="button" class="action-btn" id="btn-load-reset">${T('元の荷重に戻す', 'Reset load')}</button>` : '',
  bend: st => `×${Number(bendFactor(st).toFixed(1))}`,
  metrics: st => `<div class="sf-metric"><span>Peak von Mises</span><b>${st.peak} MPa</b><small>${esc(peakShare(st))} · SF ${factor(st.safetyFactor)}</small></div>
    <div class="sf-metric"><span>Filtered (reference)</span><b>${st.filteredStress == null ? T('未評価', 'Not evaluated') : `${st.filteredStress} MPa`}</b><small>${st.filteredStress == null ? T('この向きでは計算していません', 'not calculated for this direction') : `p95 or 72% of peak · SF ${factor(st.filteredSafetyFactor)}`}</small></div>`,
  margin: st => `<div class="margin-labels"><span>Peak at this load</span><span>Estimated yield</span></div>
    <div class="margin-vals"><span>${esc(peakShare(st))}</span><span>${yieldText(st)}</span></div>${marginBar(st.safetyFactor)}`,
  facts: st => [['Part', st.partLabel || st.partId], ['Fixed / Loaded', `${st.fixedFace || 'clamp'} / ${st.loadedFace || 'load'}`],
    ['Force', `${st.force.map(x => Number(x.toFixed(2))).join(', ')} N`], ['Peak / Surface peak', `${st.peak} / ${st.surfacePeak ?? '–'} MPa`],
    ['95th percentile', st.p95 == null ? T('未評価', 'Not evaluated') : `${st.p95} MPa`], ['Max deflection', `${st.displacement} mm`],
    [`Material (${st.material})`, `E=${st.young} MPa · Yield≈${yieldText(st)}`], ['Mesh', `${st.elements} quad tets`]].map(([k, v]) => `<div class="kv"><span>${esc(k)}</span><b>${esc(v)}</b></div>`).join(''),
  scale: st => mpaScaleHtml(st),
};
const followed = (key, st, cls = '') => `<div class="${cls}" data-live="${key}">${LIVE[key](st)}</div>`;
const loadLabel = st => said(st.loadLabel, st.ja) || T('荷重', 'Load'), fixLabel = st => said(st.fixLabel, st.ja) || T('固定', 'Fixed');
const strengthCard = st => `<div class="drawer-scroll">
  ${followed('banner', st)}
  <div class="load-box">${followed('load', st, 'load-vals')}
    <div class="load-track"><div class="lt-bar" data-live="track">${LIVE.track(st)}</div><input type="range" id="sl-load" min="1" max="1000" step="any" value="${at100(st, kgOf(st)) * 10}" aria-label="${T('かけている荷重', 'Applied load')}"></div>
  </div>
  ${followed('weak', st)}
  <div class="btn-pair"><button class="action-btn" id="btn-find-weak">${T('弱い所を見る', 'Find weak point')}</button>${followed('reset', st)}</div>
  <div class="toggle-row"><span>${T('たわみを強調', 'Exaggerate bending')} <span class="mono" data-live="bend">${LIVE.bend(st)}</span></span><button class="switch ${exaggerateBending ? 'on' : ''}" id="sw-bend" aria-label="Exaggerate bending"></button></div>
  <details class="details-fold"><summary>${T('計算の詳細と前提', 'Analysis details &amp; assumptions')}</summary>
    ${followed('metrics', st, 'sf-grid')}${followed('margin', st, 'margin-wrap')}${followed('facts', st, 'details-box')}
    <div class="caption">${esc(said(st.disclaimer, st.ja) || 'Linear static isotropic FEA estimate; 3D-printed layer anisotropy and stress concentrations require physical testing.')}</div>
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
    <button class="dock-btn cta" id="dock-change">Change</button>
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
const STUDY_CLICKS = {
  'btn-weak-dir': st => { const n = V3.len(st.force), side = V3.dot(st.weakestDir, st.force) < 0 ? -n : n; setLoad(st, V3.scale(st.weakestDir, side)); },
  'btn-load-reset': resetLoad,
  'sw-bend': (st, b) => { exaggerateBending = !exaggerateBending; b.classList.toggle('on', exaggerateBending); paintStrength(st); },
  'btn-find-weak': st => {
    flyTo(st.peakPt, radius * 1.15 * Math.max(1, Math.min(1.8, canvas.clientHeight / Math.max(1, canvas.clientWidth))));
    showToast(`Peak ${st.peak} MPa (${peakShare(st)} · SF ${factor(st.safetyFactor)})`);
  },
  'st-explain': st => showToast(`${safetyStatus(st).text}: peak ${st.peak} MPa, yield ${yieldText(st)} (SF ${factor(st.safetyFactor)}) under ${newtons(st)}.`),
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
// Its point stands on the load, its tail ends in a ball. Lengths are shares of `radius`.
const HEAD = 0.16, ARROW = 0.62;
const arrowHead = buildRound([[0, 0], [0.36, -1], [0, -1]], EXACT), arrowShaft = buildRound([[1, 0], [1, -1]], EXACT);
const pulled = () => held?.h === forceArrow ? held.g : null;
function arrowNow(st) {
  const m = getStressGpu(st), origin = st.loadOriginMm || st.loadCenter;
  if (!m || !origin) return null;
  const g = pulled(), site = (g || st.moving)?.site || st.moving?.at;
  if (m.site !== String(origin)) Object.assign(m, { site: String(origin), siteTri: nearestTri(m, origin) });
  // It goes along with the bent surface.
  const at = site || V3.add(origin, V3.sub(middle(m.bent, m.siteTri), middle(m.rest, m.siteTri)));
  const dir = V3.norm(st.force), length = radius * Math.max(0.32, Math.min(1.3, ARROW * Math.cbrt(V3.len(st.force) / V3.len(solvedCase(st).force))));
  return { at, dir, length, tail: V3.sub(at, V3.scale(dir, length)), color: site ? NEW_SITE : EXACT };
}
function alongAxis({ at, dir }, wide, long, from = 0) {
  const u = V3.norm(V3.cross(Math.abs(dir[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0], dir)), v = V3.cross(dir, u), o = V3.sub(at, V3.scale(dir, from));
  return new Float32Array([...V3.scale(u, wide), 0, ...V3.scale(v, wide), 0, ...V3.scale(dir, long), 0, ...o, 1]);
}
function drawArrow(vp, arrow) {
  const { length, tail, color } = arrow, head = radius * HEAD, r = radius * 0.036;
  const shapes = [[arrowHead, alongAxis(arrow, head, head)], [arrowShaft, alongAxis(arrow, radius * 0.018, length - head, head)], [markerSphere, new Float32Array([r,0,0,0, 0,r,0,0, 0,0,r,0, ...tail,1])]];
  gl.uniform1i(U.mode, 0); gl.uniform1f(U.boost, 0); gl.uniform4f(U.tint, ...color, 1);
  // First as a ghost through the part, so that it is never lost behind it.
  for (const alpha of [0.35, 1]) {
    if (alpha < 1) gl.disable(gl.DEPTH_TEST); else gl.enable(gl.DEPTH_TEST);
    gl.uniform1f(U.alpha, alpha);
    for (const [gpu, model] of shapes) {
      gl.uniformMatrix4fv(U.model, false, model); gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, model));
      gl.bindVertexArray(gpu.vao); gl.drawArrays(gl.TRIANGLES, 0, gpu.count);
    }
  }
  gl.uniform4f(U.tint, 0, 0, 0, 0);
}
// What the pointer is on: the ball turns the load, the shaft makes it larger or smaller, the point moves it.
function arrowGrip(e, st) {
  const arrow = st && getStressGpu(st) && arrowNow(st), r = canvas.getBoundingClientRect(), touch = e.pointerType === 'touch' ? 10 : 0;
  if (!arrow || editorTool !== 'select') return null;
  const vp = cameraVp(r.width, r.height), px = p => project2D(vp, p, r.width, r.height), tip = px(arrow.at), tail = px(arrow.tail), neck = px(V3.sub(arrow.at, V3.scale(arrow.dir, radius * HEAD)));
  if (!tip || !tail || !neck) return null;
  const x = [e.clientX - r.left, e.clientY - r.top], far = (a, b) => {
    const ab = [b[0] - a[0], b[1] - a[1]], u = Math.max(0, Math.min(1, ((x[0] - a[0]) * ab[0] + (x[1] - a[1]) * ab[1]) / (ab[0] ** 2 + ab[1] ** 2 || 1)));
    return Math.hypot(a[0] + ab[0] * u - x[0], a[1] + ab[1] * u - x[1]);
  };
  const grip = turnable(st) && far(tail, tail) < 13 + touch ? 'tilt' : turnable(st) && far(tip, neck) < 11 + touch ? 'site' : far(neck, tail) < 8 + touch ? 'size' : null;
  return grip && { ...arrow, grip };
}
const forceArrow = {
  take(e) {
    const st = left(e) && !e.shiftKey && activeStudy(), g = st && !st.moving && arrowGrip(e, st);
    if (!g) return;
    canvas.classList.add('grabbing-part');
    if (g.grip === 'site' && !DATA.liveServer) showToast(T('荷重の位置を動かすには Studio（t3build studio）が必要です。大きさと向きは、このページでも正確に計算します', 'Moving the load to another place needs the live Studio (t3build studio). Its size and direction stay exact on this page'), 5000);
    const { ro, rd } = pointerRay(e);
    return { ...g, st, force: st.force, from: alongLine(ro, rd, g.at, g.dir) };
  },
  move(e, g) {
    const { ro, rd } = pointerRay(e), { st, at, dir, length } = g;
    if (g.grip === 'size') {
      const now = alongLine(ro, rd, at, dir);
      // Twice the length is eight times the load, so that one pull reaches from grams to many kilograms.
      if (now !== null && g.from !== null) setLoad(st, V3.scale(g.force, Math.max(0.2, (length + g.from - now) / length) ** 3));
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
function hoverArrow(e) {
  const g = arrowGrip(e, activeStudy());
  canvas.classList.toggle('hover-part', Boolean(g));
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
  if (m.cutKey !== key) {
    const { pos, nor, col } = T3Kernel.feaCutaway(m.h, section.normal, section.d, colorTop(st));
    m.cut = m.cut ? fillVao(m.cut, pos, nor, col) : makeVao(pos, nor, col);
    m.cutKey = key;
  }
  return m.cut;
}
// `say` puts a label at a place of the model.
function drawStudy(vp, st, say) {
  const m = getStressGpu(st);
  if (!m) return [say('fixed', KERNEL_UP ? T('準備中...', 'Loading...') : T('3D の計算が動いていません', 'The 3D calculation does not run'), center)];
  const cut = section.on && turnable(st), body = cut ? cutGpu(st, m) : m.gpu;
  m.edges ||= st.ec ? buildEdgeVao(st.e, [0.12, 0.14, 0.18]) : NOTHING;
  m.fixLines ||= outline(st.fixOutlineMm, radius * 0.045, 0.55);
  if (m.loadLines?.of !== st.loadOutlineMm) m.loadLines = Object.assign(outline(st.loadOutlineMm, 1e9, 1), { of: st.loadOutlineMm });
  gl.uniformMatrix4fv(U.model, false, M4.ident());
  gl.uniformMatrix4fv(U.mvp, false, vp);
  gl.uniform1f(U.boost, 0);
  if (shadeMode !== 'wire') {
    gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.0, 1.0);
    gl.uniform1i(U.mode, 0); gl.uniform1f(U.alpha, shadeMode === 'xray' ? 0.45 : 1.0);
    gl.bindVertexArray(body.vao); gl.drawArrays(gl.TRIANGLES, 0, body.count);
    gl.disable(gl.POLYGON_OFFSET_FILL);
  }
  if (cut) gl.uniform4f(U.cut, ...section.normal, section.d);
  gl.uniform1i(U.mode, 1); gl.uniform1f(U.alpha, shadeMode === 'wire' ? 0.85 : 0.45);
  gl.bindVertexArray(m.edges.vao); gl.drawArrays(gl.LINES, 0, m.edges.count);
  gl.uniform4f(U.cut, 0, 0, 0, 0);
  drawDynLines(vp, m.fixLines, m.fixLines.map(() => 1));
  const arrow = arrowNow(st);
  if (arrow?.color === EXACT) drawDynLines(vp, m.loadLines, m.loadLines.map((_, i) => EXACT[i % 3]));
  if (arrow) drawArrow(vp, arrow);
  return [
    say('peak', rated(st) ? T(`最大応力 強度の ${peakPct(st)}`, `Peak ${peakPct(st)} of strength`) : T(`最大応力 ${st.peak} MPa（強度は未評価）`, `Peak ${st.peak} MPa (strength not evaluated)`), m.peakAt),
    ...(arrow ? [say(st.moving ? 'load busy' : arrow.color === NEW_SITE ? 'load busy' : 'load', st.moving ? T('再計算中...', 'Recalculating...') : `${loadLabel(st)} ${kgText(kgOf(st))}`, arrow.tail)] : []),
    ...(st.fixOriginMm || st.fixedCenter ? [say('fixed', fixLabel(st), st.fixOriginMm || st.fixedCenter)] : []),
  ];
}
