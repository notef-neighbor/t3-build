// Joints of a robot -------------------------------------------------------------------------
// The Editor and a page without a server only pose the links, they compute no physics. In Try it the same tree sends
// its poses and targets to MuJoCo. Lengths are in mm and angles in degrees from the assembled pose.
const robotTree = DATA.robotTree || null;
const ASSEMBLED = 'assembled';
const robotJoints = new Map((robotTree?.joints || []).map(j => [j.name, j]));
const mirrorOf = new Map((robotTree?.symmetry || []).flatMap(s => [[s.left, s], [s.right, s]]));
const robot = {
  q: Object.fromEntries([...robotJoints.keys()].map(name => [name, 0])), pose: ASSEMBLED, moved: true, matrices: new Map(),
  folded: new Set(), split: new Set(), held: new Map(), // joints whose slider somebody moves, and until when
};
const SPAN = { hinge: [-180, 180], slide: [-50, 50] }; // of a slider whose joint has no limits
const HELD_MS = 400; // the engine answers a moved slider within this time. Until then its older target must not pull it back

// Links from the base outwards, each with the joints that move it.
const robotLinks = [];
(function gather(nodes, parent) {
  for (const node of nodes) {
    const link = { parent, parts: node.parts, free: node.free, joints: node.joints.map(name => robotJoints.get(name)), inner: [] };
    robotLinks.push(link);
    for (let up = parent; up; up = up.parent) up.inner.push(link);
    gather(node.children, link);
  }
})(robotTree?.tree || [], null);
const linkOf = new Map(robotLinks.flatMap(link => link.parts.map(id => [id, link])));

// Kinematics ----------------------------------------------------------------------------------
function jointMatrix(j, q) {
  if (j.kind === 'slide') return M4.translate(...V3.scale(j.axis, q));
  if (j.kind !== 'hinge') return M4.ident();
  return M4.mul(M4.translate(...j.atMm), M4.mul(M4.rotAxis(j.axis, q), M4.translate(...V3.scale(j.atMm, -1))));
}
function linkMatrices(q) {
  const at = new Map();
  for (const link of robotLinks) at.set(link, link.joints.reduce((m, j) => M4.mul(m, jointMatrix(j, q[j.name])), at.get(link.parent) || M4.ident()));
  return at;
}
function followLeaders(q) {
  const value = j => j.follows ? (q[j.name] = j.follows.ratio * value(robotJoints.get(j.follows.joint))) : q[j.name];
  for (const j of robotJoints.values()) value(j);
}
// The tree leaves out one joint of every closed loop. Its two links have to meet there all the same.
const loops = [...robotJoints.values()].filter(j => j.closesLoop).map(j => {
  const n = V3.norm(j.axis), across = V3.norm(V3.cross(n, Math.abs(n[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0])), arm = 20; // mm, as long as a small link
  const chain = id => { const way = []; for (let l = linkOf.get(id); l; l = l.parent) way.push(l); return way; };
  const a = chain(j.parent), b = chain(j.child), around = [...a.filter(l => !b.includes(l)), ...b.filter(l => !a.includes(l))];
  return { joint: j, a: a[0], b: b[0], points: [j.atMm, ...(j.kind === 'ball' ? [] : [V3.add(j.atMm, V3.scale(n, arm)), V3.add(j.atMm, V3.scale(across, arm))])],
    joints: around.flatMap(l => l.joints) };
});
const CLOSED_MM = 0.05, CLOSE_STEPS = 40; // how exact a loop is on screen, and how long the search for it may take
// Turns the joints without a motor until every loop is closed again (Levenberg-Marquardt). False if it cannot be closed.
function closeLoops(q, held) {
  followLeaders(q);
  if (!loops.length) return true;
  const free = [...new Set(loops.flatMap(l => [...l.joints.filter(j => !j.motor && j.kind !== 'ball' && !j.follows && j.name !== held), ...(l.joint.kind === 'ball' ? [] : [l.joint])]))].map(j => j.name);
  const gap = () => {
    followLeaders(q);
    const at = linkMatrices(q), world = M4.ident();
    return loops.flatMap(l => {
      const a = M4.mul(at.get(l.a) || world, jointMatrix(l.joint, q[l.joint.name])), b = at.get(l.b) || world;
      return l.points.flatMap(p => V3.sub(matPt(a, p), matPt(b, p)));
    });
  };
  const size = e => Math.hypot(...e);
  let e = gap(), damp = 1e-3;
  for (let k = 0; k < CLOSE_STEPS && size(e) > CLOSED_MM; k++) {
    const slopes = free.map(name => { const was = q[name]; q[name] = was + 0.05; const d = gap().map((x, i) => (x - e[i]) / 0.05); q[name] = was; return d; });
    const dot = (a, b) => a.reduce((sum, x, i) => sum + x * b[i], 0);
    const rows = slopes.map((d, r) => [...slopes.map((c, i) => dot(d, c) * (i === r ? 1 + damp : 1) + (i === r ? 1e-9 : 0)), -dot(d, e)]);
    const step = solveLinear(rows), before = { ...q };
    free.forEach((name, i) => { q[name] += Math.max(-30, Math.min(30, step[i])); });
    const next = gap();
    if (size(next) < size(e)) { e = next; damp = Math.max(1e-7, damp / 5); } else { Object.assign(q, before); damp *= 10; }
  }
  followLeaders(q);
  return size(e) <= CLOSED_MM;
}
function solveLinear(rows) {
  const n = rows.length;
  for (let c = 0; c < n; c++) {
    const best = rows.reduce((b, row, r) => r >= c && Math.abs(row[c]) > Math.abs(rows[b][c]) ? r : b, c);
    [rows[c], rows[best]] = [rows[best], rows[c]];
    for (let r = 0; r < n; r++) {
      if (r === c || !rows[c][c]) continue;
      const f = rows[r][c] / rows[c][c];
      for (let k = c; k <= n; k++) rows[r][k] -= f * rows[c][k];
    }
  }
  return rows.map((row, r) => row[r] ? row[n] / row[r] : 0);
}
// Where a part is in the chosen pose. A robot with a free base stands on the floor with its lowest point.
function robotMatrix(p) {
  if (robot.moved) {
    const at = linkMatrices(robot.q);
    let lift = 0;
    if (robotLinks.some(link => link.free)) {
      const low = Math.min(...solidParts.flatMap(part => {
        const m = at.get(linkOf.get(part.id)), z = [];
        if (m) for (let i = 0; i < part.hull.length; i += 3) z.push(matPt(m, [0, 1, 2].map(k => part.hull[i + k] + part.com[k]))[2]);
        return z;
      }));
      if (Number.isFinite(low)) lift = floorZ - low;
    }
    robot.matrices = new Map([...linkOf].map(([id, link]) => [id, M4.mul(M4.translate(0, 0, rootOf(link).free ? lift : 0), at.get(link))]));
    robot.moved = false;
  }
  return robot.matrices.get(p.id) || M4.ident();
}
const rootOf = link => { while (link.parent) link = link.parent; return link; };

// Values --------------------------------------------------------------------------------------
const spanOf = j => j.limits || SPAN[j.kind];
const within = (j, v) => { const [lo, hi] = spanOf(j); return Math.max(lo, Math.min(hi, v)); };
const isLive = () => activeTab === 'try' && mj.on && mj.state.mode === 'robot';
const jointText = (j, v) => j.kind === 'slide' ? `${fixed(v, 1)} mm` : `${fixed(v, 0)}°`;
// The engine moves motors only. In the Editor also a joint without a motor can be looked at.
const canSet = j => Boolean(SPAN[j.kind]) && !j.follows && !j.closesLoop && (Boolean(j.motor) || !isLive());
// The same movement of the other side: an axis across the mirror plane turns the same way, one within the plane the other way.
function mirrorSign({ left, right }) {
  const a = robotJoints.get(left), b = robotJoints.get(right), n = V3.norm(V3.sub(a.atMm, b.atMm));
  if (!V3.len(n)) return 1; // both at one place, so there is no plane between them
  const flipped = V3.sub(a.axis, V3.scale(n, 2 * V3.dot(a.axis, n))), same = V3.dot(flipped, b.axis) * (a.kind === 'hinge' ? -1 : 1);
  return same < 0 ? -1 : 1;
}
const linked = pair => pair && rowPairs.has(pair) && !robot.split.has(pair.name);
function setJoint(name, value) {
  const pair = mirrorOf.get(name), j = robotJoints.get(name), wanted = { [name]: within(j, value) };
  if (linked(pair)) {
    const other = robotJoints.get(name === pair.left ? pair.right : pair.left);
    wanted[other.name] = within(other, wanted[name] * mirrorSign(pair));
  }
  for (const [key, v] of Object.entries(wanted)) {
    if (!canSet(robotJoints.get(key))) continue;
    robot.held.set(key, performance.now() + HELD_MS);
    if (isLive()) { sendCmd({ cmd: 'set_joint_target', name: key, value: v }); continue; }
    const before = { ...robot.q };
    robot.q[key] = v; robot.pose = null; robot.moved = true;
    if (!closeLoops(robot.q, key)) Object.assign(robot.q, before);
  }
  syncRobot();
}
function setRobotPose(name) {
  tryHintDismissed = true;
  robot.held.clear();
  if (isLive()) return sendCmd({ cmd: 'set_pose', name });
  const before = { ...robot.q };
  for (const key of robotJoints.keys()) robot.q[key] = robotTree.poses[name]?.[key] ?? 0;
  if (closeLoops(robot.q, null)) robot.pose = name; else Object.assign(robot.q, before);
  robot.moved = true;
  syncRobot();
}

// Tree ----------------------------------------------------------------------------------------
// A chosen joint stands for its link and everything that hangs on it. `pair:<name>` stands for both sides.
function robotJoint(name) {
  const pair = name.startsWith('pair:') && robotTree.symmetry.find(s => `pair:${s.name}` === name);
  const names = pair ? [pair.left, pair.right] : robotJoints.has(name) ? [name] : [];
  const links = names.map(key => linkOf.get(robotJoints.get(key).child)).filter(Boolean);
  return names.length ? { name, parts: [...new Set(links.flatMap(link => [link, ...link.inner]).flatMap(link => link.parts))] } : null;
}
// One row per joint, and one for a left and a right joint that hang on the same place.
function rowsOf(links, depth = 0) {
  const done = new Set();
  return links.flatMap(link => {
    if (done.has(link)) return [];
    const pairs = link.joints.map(j => mirrorOf.get(j.name));
    const twin = pairs.length && pairs[0] && links.find(l => l !== link && !done.has(l) && l.joints.length === pairs.length && l.joints.every((j, i) => pairs[i] && mirrorOf.get(j.name) === pairs[i]));
    done.add(link).add(twin);
    const childrenOf = parents => robotLinks.filter(l => parents.includes(l.parent));
    if (!link.joints.length) return rowsOf(childrenOf([link]), depth);
    const deeper = rowsOf(childrenOf([link, twin].filter(Boolean)), depth + link.joints.length);
    return link.joints.map((j, i) => ({ pair: twin ? pairs[i] : null, joints: twin ? [pairs[i].left, pairs[i].right].map(n => robotJoints.get(n)) : [j], depth: depth + i }))
      .reduceRight((inner, row) => [{ ...row, inner }], deeper);
  });
}
const robotRows = robotTree ? [...rowsOf(robotLinks.filter(l => !l.parent)), ...loops.map(l => ({ pair: null, joints: [l.joint], depth: 0, inner: [] }))] : [];
const rowPairs = new Set((function all(rows) { return rows.flatMap(row => [row.pair, ...all(row.inner)]); })(robotRows).filter(Boolean));
const DEPTH_MAX = 5; // steps of the indent, so that the names of long chains stay readable
const rowKey = row => row.pair ? `pair:${row.pair.name}` : row.joints[0].name;
const passiveSay = j => j.follows ? T(`${j.follows.joint} に連動`, `follows ${j.follows.joint}`) : j.closesLoop ? T('ループを閉じる関節', 'closes a loop')
  : j.kind === 'ball' ? T('ボール関節', 'ball joint') : !j.motor ? T('モーターなし', 'no motor') : '';
function sliderHtml(j, chips) {
  const [lo, hi] = SPAN[j.kind] ? spanOf(j) : [0, 0], chip = c => `<button type="button" class="rj-side ${selectedJointName === c.name ? 'active' : ''}" data-joint="${esc(c.name)}" aria-pressed="${selectedJointName === c.name}" title="${esc(c.name)}">${c.side === 'left' ? 'L' : 'R'}</button>`;
  return `<div class="rj-line">${chips.map(chip).join('')}${SPAN[j.kind] ? `<input type="range" data-set-joint="${esc(j.name)}" min="${lo}" max="${hi}" step="${j.kind === 'slide' ? 0.1 : 1}" value="0" aria-label="${esc(j.name)}" ${canSet(j) ? '' : 'disabled'}>` : ''}<output data-joint-value="${esc(j.name)}"></output></div>`;
}
function rowHtml(row) {
  const key = rowKey(row), on = selectedJointName === key, open = !robot.folded.has(key), joined = linked(row.pair), why = passiveSay(row.joints[0]);
  return `<li class="rj-row" style="--depth:${Math.min(row.depth, DEPTH_MAX)}">
    <div class="rj-head">
      ${row.inner.length ? `<button type="button" class="rj-fold" data-fold="${esc(key)}" aria-expanded="${open}" aria-label="${T('先の関節', 'Joints beyond')} ${esc(key.replace('pair:', ''))}">${open ? '▾' : '▸'}</button>` : '<span class="rj-fold"></span>'}
      <button type="button" class="rj-name ${on ? 'active' : ''}" data-joint="${esc(key)}" aria-pressed="${on}" title="${esc(row.joints.map(j => j.name).join(' / '))}">${esc(row.pair ? row.pair.name : key)}</button>
      ${why ? `<small>${esc(why)}</small>` : ''}
      ${row.pair ? `<button type="button" class="rj-link ${joined ? 'on' : ''}" data-link="${esc(row.pair.name)}" aria-pressed="${joined}" title="${T('左右を対称に動かす', 'Move both sides as mirror images')}">${joined ? T('左右連動', 'L=R') : T('左右別々', 'L | R')}</button>` : ''}
    </div>
    ${joined ? sliderHtml(row.joints[0], row.joints) : row.joints.map(j => sliderHtml(j, row.pair ? [j] : [])).join('')}
  </li>${open ? row.inner.map(rowHtml).join('') : ''}`;
}
const poseNames = () => [...Object.keys(robotTree.poses), ...(robotTree.poses[ASSEMBLED] ? [] : [ASSEMBLED])];
const posesHtml = () => `<span class="rj-poses" role="group" aria-label="${T('姿勢', 'Poses')}">${poseNames().map(name => `<button type="button" class="dock-btn" data-pose="${esc(name)}">${esc(name === ASSEMBLED ? T('組立姿勢', 'Assembled') : name)}</button>`).join('')}</span>`;
const robotHtml = () => !robotJoints.size ? '' : `
  <section class="robot-box" id="robot-box" aria-label="${T('関節', 'Joints')}">
    <div class="kv"><span>${T('関節', 'Joints')} <b>${robotJoints.size}</b></span>${posesHtml()}</div>
    <ul class="rj-tree">${robotRows.map(rowHtml).join('')}</ul>
  </section>`;
function paintRobotBox(focus) {
  const box = document.getElementById('robot-box');
  if (!box) return;
  box.outerHTML = robotHtml();
  bindJoints(document.getElementById('robot-box'));
  syncRobot();
  document.querySelector(`#robot-box ${focus}`)?.focus();
}
// Writes the angles into the rows that are shown. Runs after every change, and in Try it with every frame.
function syncRobot() {
  if (!robotTree) return;
  const live = isLive() ? mj.state : null, now = performance.now();
  const of = name => { const s = live?.joints[name]; return live ? { at: s?.q, goal: live.controller === 'limp' ? s?.q : s?.target ?? s?.q } : { at: robot.q[name], goal: robot.q[name] }; };
  for (const out of document.querySelectorAll('#robot-box [data-joint-value]')) {
    const j = robotJoints.get(out.dataset.jointValue), { at } = of(j.name), text = Number.isFinite(at) ? jointText(j, at) : '–';
    if (out.textContent !== text) out.textContent = text;
  }
  for (const slider of document.querySelectorAll('#robot-box [data-set-joint]')) {
    const { goal } = of(slider.dataset.setJoint);
    if (Number.isFinite(goal) && (robot.held.get(slider.dataset.setJoint) || 0) < now) slider.value = goal;
  }
  const mark = (attr, chosen) => {
    for (const b of document.querySelectorAll(`[data-${attr}]`)) {
      const on = String(b.dataset[attr] === chosen);
      if (b.getAttribute('aria-pressed') !== on) { b.classList.toggle('on', on === 'true'); b.setAttribute('aria-pressed', on); }
    }
  };
  mark('pose', live ? live.pose : robot.pose);
  mark('controller', live?.controller);
}
if (robotTree) {
  for (const id of ['drawer', 'dock-wrap']) document.getElementById(id).addEventListener('click', e => {
    const { pose, controller, fold, link } = e.target.closest('button')?.dataset || {};
    if (pose) setRobotPose(pose);
    if (controller) { tryHintDismissed = true; sendCmd({ cmd: 'set_controller', mode: controller }); }
    if (fold) { if (!robot.folded.delete(fold)) robot.folded.add(fold); paintRobotBox(`[data-fold="${CSS.escape(fold)}"]`); }
    if (link) { if (!robot.split.delete(link)) robot.split.add(link); paintRobotBox(`[data-link="${CSS.escape(link)}"]`); }
  });
  document.getElementById('drawer').addEventListener('input', e => { if (e.target.dataset.setJoint) setJoint(e.target.dataset.setJoint, Number(e.target.value)); });
}

// Try it --------------------------------------------------------------------------------------
const CONTROLLERS = { hold: ['姿勢保持', 'Hold pose'], limp: ['脱力', 'Limp'], manual: ['手動', 'Manual'] };
function renderRobotDock(wrap) {
  const on = mj.on, btn = (id, label) => `<button class="dock-btn" id="${id}">${label}</button>`;
  const stats = [['Grab', 'try-f'], ['Tilt', 'try-tilt'], ['Effort', 'try-effort'], ['Contact', 'try-imp']];
  wrap.innerHTML = `
    <div class="try-hud robot-hud">
      ${buildNoteHtml()}
      ${on ? `<div class="try-stats" id="try-stats">${stats.map(([label, id]) => `<span>${ui(label)}<b id="${id}">–</b></span>`).join('')}</div>
      <span class="seg" role="group" aria-label="${T('制御', 'Controller')}">${mj.info.controllers.map(mode => `<button type="button" data-controller="${esc(mode)}">${CONTROLLERS[mode] ? T(...CONTROLLERS[mode]) : esc(mode)}</button>`).join('')}</span>`
    : `<div class="rj-offline" id="try-pose-only">${DATA.liveServer ? T('姿勢だけを表示中です。物理は MuJoCo が計算します', 'Shows poses only. MuJoCo computes the physics') : T('姿勢だけを表示します。物理は <code>t3build studio</code> で動きます', 'Shows poses only. Run <code>t3build studio</code> for physics')}</div>`}
      <div class="try-actions">
        ${posesHtml()}
        ${robotJoints.size ? btn('try-joints', T('関節', 'Joints')) : ''}
        ${on && mj.info.freeBase ? btn('try-flick', T('押す', 'Push')) + btn('try-drop', ui('Drop')) : ''}
        ${on ? `${btn('try-pause', ui('Pause'))}${btn('try-restart', ui('Restart'))}${tiltHtml(tiltNow())}` : ''}
        <button class="dock-btn cta" id="dock-change">Change</button>
      </div>
    </div>`;
  const click = (id, fn) => document.getElementById(id)?.addEventListener('click', () => { tryHintDismissed = true; fn(); });
  document.getElementById('try-gravity')?.addEventListener('input', e => setTilt(Number(e.target.value)));
  click('try-joints', () => showScope(!drawerOpen));
  click('try-flick', () => sendCmd({ cmd: 'flick', dir: 1 }));
  click('try-drop', () => sendCmd({ cmd: 'drop', height: 45 }));
  click('try-pause', () => sendCmd({ cmd: 'pause', value: !mj.state.paused }));
  click('try-restart', () => { sendCmd({ cmd: 'reset' }); setTilt(0); });
  bindChange(T('直したい部品をタップ', 'Click any part on the model to pin a note'));
  syncRobot();
}
// The motor that works hardest, as a share of what it can give.
function updateRobotHud(s) {
  const loads = Object.values(s.joints).map(j => Math.abs(j.effort || 0));
  setText('try-effort', `${fixed(Math.max(0, ...loads) * 100, 0)}%`);
  syncRobot();
}

// Notice that the page and its physics are older than design.py ---------------------------------
const buildNote = () => DATA.unbuiltEdits ? T('デザイン変更済み — 先に build してください', 'Design edited — run build first')
  : physOutdated() && activeTab === 'try' ? T('デザイン変更済み — 物理を再実行してください', 'Design edited — run physics again') : '';
// The note and, where a server can do it, the button that builds. A running build keeps its clock when the panel is drawn anew.
const rebuild = { began: 0, clock: 0, error: '' };
function rebuildHtml() {
  if (!DATA.liveServer || (!DATA.unbuiltEdits && !rebuild.began)) return '';
  const seconds = rebuild.began && Math.round((performance.now() - rebuild.began) / 1000);
  return `<button type="button" class="rebuild-btn" ${rebuild.began ? 'disabled' : ''}>${rebuild.began ? T(`ビルド中… ${seconds} 秒`, `Building… ${seconds} s`) : T('再ビルド', 'Rebuild')}</button>${rebuild.error ? `<small class="rebuild-error" role="alert">${esc(rebuild.error)}</small>` : ''}`;
}
const buildNoteHtml = () => `<div class="build-box" ${buildNote() || rebuild.began ? '' : 'hidden'}><p class="calc-stale build-note" role="status" ${buildNote() ? '' : 'hidden'}>${esc(buildNote())}</p><span class="rebuild">${rebuildHtml()}</span></div>`;
function paintBuildNotes() {
  if (!DATA.unbuiltEdits) rebuild.error = '';
  for (const box of document.querySelectorAll('.build-box')) {
    const note = box.querySelector('.build-note'), button = box.querySelector('.rebuild'), html = rebuildHtml();
    note.textContent = buildNote();
    note.hidden = !note.textContent;
    box.hidden = !note.textContent && !html;
    if (button.innerHTML !== html) button.innerHTML = html;
  }
}
// One click for what `t3build build` does. The new meshes come with a new page, which opens where this one was.
async function rebuildDesign() {
  if (rebuild.began || tools.job) return tools.job && showToast(T('別の処理が終わってから押してください', 'Another action is still running'));
  const savedScroll = panelScroll();
  Object.assign(rebuild, { began: performance.now(), error: '', clock: setInterval(paintBuildNotes, 1000) });
  paintBuildNotes();
  const answer = await runTool(T('再ビルド', 'Rebuild'), '/tool/build', {});
  clearInterval(rebuild.clock);
  rebuild.began = 0;
  if (answer?.ok) {
    remember('open3dbuilds-rebuilt', answer.built);
    return reopen(null, savedScroll);
  }
  rebuild.error = T(`ビルドできませんでした: ${answer?.error || '原因不明'}`, `The build failed: ${answer?.error || 'unknown reason'}`);
  tools.say = null;
  paintBuildNotes();
}
for (const id of ['drawer', 'dock-wrap']) document.getElementById(id).addEventListener('click', e => { if (e.target.closest('.rebuild-btn')) rebuildDesign(); });
