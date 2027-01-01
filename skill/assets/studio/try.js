// State -------------------------------------------------------------------------------------
const hasMech = Boolean(DATA.driver && DATA.parts.some(p => p.motion && (p.motion.degrees || p.motion.frames || (p.motion.slide && p.motion.slide.some(x => x !== 0)))));
const hasStudies = (DATA.studies || []).length > 0;

// What the drive does, and how far it goes: 'slide' in mm, 'tilt' (less than one turn) in degrees, 'spin' in turns.
const slideLen = m => m?.slide ? V3.len(m.slide) : 0;
const driveKind = (() => {
  if (!hasMech) return null;
  const moving = DATA.parts.map(p => p.motion || {});
  if (DATA.driver.unit === 'mm' || (!moving.some(m => m.degrees || m.frames) && moving.some(slideLen))) return 'slide';
  const turn = DATA.driver.unit === '°' ? DATA.driver.span : Math.max(...moving.map(m => Math.abs(m.degrees || 0)));
  return !DATA.driver.loop && turn > 0 && turn < 360 ? 'tilt' : 'spin';
})();
const driveSpan = !hasMech ? 360
  : driveKind === 'slide' ? (DATA.driver.unit === 'mm' && DATA.driver.span) || Math.max(...DATA.parts.map(p => slideLen(p.motion)))
  : (DATA.driver.unit === '°' && DATA.driver.span) || Math.max(...DATA.parts.map(p => Math.abs(p.motion?.degrees || 0))) || 360;

let activeTab = 'editor'; // 'editor' | 'try' | 'build' | 'study-1' ...
let shadeMode = 'matte';  // 'matte' | 'xray' | 'wire'
let drawerOpen = window.innerWidth >= 820;
let editorTool = 'select'; // 'select' | 'measure' | 'change'
let explodeAmt = 0;
let explodeOpen = false;
let explodeGoal = null; // where the Explode slider is moving to by itself
const EXPLODE_START = 0.6;
let litPartId = null; // the part that somebody chose in the list or on the model
let openParts = new Set([DATA.parts[0]?.id]);
let measurePts = [];
let activeBuildStep = 0;
const printParts = DATA.parts.filter(p => p.process === 'print' || p.process === 'fdm');
const cutParts = DATA.parts.filter(p => ['cut', 'cnc'].includes(p.process)); // made by a workshop from a file of their own
const hasBed = printParts.length > 0;
let buildMode = hasBed ? 'bed' : 'assembly'; // 'bed' | 'assembly'
const PRINT_SECONDS = 4, MOVE_IN_MS = 900;
const bedRun = { t: 1, play: false };
let moveInStart = 0;
let tryRotateMode = false;

// Result of another solver, imported with `t3build trajectory`. While it plays, no engine of this page moves anything.
const extTraj = DATA.externalTrajectory && Array.isArray(DATA.externalTrajectory.frames) && DATA.externalTrajectory.frames.length ? DATA.externalTrajectory : null;
const extReplay = { on: false, play: false, t: 0, speed: 1 }; // t: seconds since the first frame
const EXT_SPEEDS = [0.25, 0.5, 1, 2];
const extStart = extTraj ? extTraj.frames[0].t : 0;
const extSpan = extTraj ? Math.max(0, extTraj.frames[extTraj.frames.length - 1].t - extStart) : 0;
const EXT_REST = { origin: [0, 0, 0], quat: [1, 0, 0, 0] };
function slerp(a, b, u) {
  let dot = a.reduce((sum, x, k) => sum + x * b[k], 0);
  const near = dot < 0 ? -1 : 1; // q and -q are the same turn, so take the shorter way
  dot = Math.min(1, Math.abs(dot));
  if (dot > 0.9995) return Q.norm(a.map((x, k) => x + (near * b[k] - x) * u));
  const angle = Math.acos(dot), s = Math.sin(angle), wa = Math.sin((1 - u) * angle) / s, wb = near * Math.sin(u * angle) / s;
  return a.map((x, k) => x * wa + b[k] * wb);
}
const mix3 = (a, b, u) => [0, 1, 2].map(k => a[k] + (b[k] - a[k]) * u);
// The frames before and after the current time, and how far it is between them (0 to 1).
function extMoment() {
  const f = extTraj.frames, t = extStart + extReplay.t;
  let lo = 0, hi = f.length - 1;
  while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (f[mid].t <= t) lo = mid; else hi = mid; }
  return { a: f[lo], b: f[hi], u: Math.max(0, Math.min(1, (t - f[lo].t) / Math.max(1e-9, f[hi].t - f[lo].t))) };
}
// A part that the solver did not move stays where it was designed.
function extPose(id) {
  const { a, b, u } = extMoment(), from = a.parts?.[id] || b.parts?.[id] || EXT_REST, to = b.parts?.[id] || from;
  return { origin: mix3(from.origin, to.origin, u), quat: slerp(from.quat, to.quat, u) };
}
// Markers belong together by their id. Without ids they do by their place in the list, while their number stays the same.
function extMarkers() {
  const { a, b, u } = extMoment(), now = a.markers || [], next = b.markers || [];
  const named = [...now, ...next].every(m => m.id !== undefined);
  if (!named && now.length !== next.length) return u < 0.5 ? now : next;
  const later = named ? new Map(next.map(m => [m.id, m])) : null;
  // One that appears or goes away between two frames does so halfway.
  const news = named && u >= 0.5 ? next.filter(m => !now.some(n => n.id === m.id)) : [];
  return [...now.flatMap((m, i) => {
    const to = named ? later.get(m.id) : next[i];
    return to ? [{ ...m, pos: mix3(m.pos, to.pos, u), r: m.r + (to.r - m.r) * u }] : u < 0.5 ? [m] : [];
  }), ...news];
}
function stepReplay(dt) {
  if (!extReplay.play || !extSpan) return;
  extReplay.t = (extReplay.t + dt * extReplay.speed) % extSpan;
}
// What the camera has to show: the parts and markers along the whole path.
const EXT_VIEWS = 12; // moments of the path that count for the camera (5 to 30 is fine)
function extBodies() {
  const kept = extReplay.t, bodies = [];
  for (let i = 0; i <= EXT_VIEWS; i++) {
    extReplay.t = extSpan * i / EXT_VIEWS;
    for (const p of DATA.parts) if (!isOverlay(p) && partStyle(p)) bodies.push([p.hull.map((x, k) => x + p.com[k % 3]), extMatrix(p)]);
    bodies.push([extMarkers().flatMap(m => m.pos), M4.translate(0, 0, deskShift)]);
  }
  extReplay.t = kept;
  return bodies;
}
let rotateBeforeReplay = false;
function setExtReplay(on) {
  if (!extTraj || on === extReplay.on) return;
  extReplay.on = on;
  if (on) {
    stopPhysics();
    mech.auto = false; mech.vel = 0; mech.grab = null; sim.grab = null; mech.flickAt = -Infinity;
    // Nothing can be grabbed in a recording, so every drag turns the view.
    rotateBeforeReplay = tryRotateMode; tryRotateMode = true;
    Object.assign(extReplay, { t: 0, play: extSpan > 0 });
    endHover(); selectJoint(null);
  } else {
    extReplay.play = false;
    tryRotateMode = rotateBeforeReplay;
  }
  renderExtState();
  if (activeTab !== 'try') return;
  renderDock();
  if (scopeOpen()) renderDrawer();
  if (on) frameAroundPanel(extBodies());
  else if (mj.want) startPhysics();
}
function renderExtState() {
  document.getElementById('stage').classList.toggle('ext-replay', extReplay.on);
  const badge = document.getElementById('ext-badge'), b = document.getElementById('btn-ext-replay');
  badge.hidden = !extReplay.on;
  if (extReplay.on) {
    badge.textContent = `${T('外部計算', 'External calculation')} · ${extTraj.source || T('名称なし', 'Unnamed solver')}${DATA.externalTrajectoryStale ? T(' · 旧リビジョン', ' · older revision') : ''}`;
    badge.title = badge.textContent;
    badge.classList.toggle('stale', Boolean(DATA.externalTrajectoryStale));
  }
  b?.classList.toggle('active', extReplay.on);
  b?.setAttribute('aria-pressed', String(extReplay.on));
}

const mech = { t: 0, vel: 0, auto: false, dir: 1, grab: null, hoverId: null, hover: null, flickAt: -Infinity };

// 6-DOF Live Grab Physics (for non-mechanism assemblies in Try it). The kernel moves it, all parts as one rigid body.
const sim = { tiltDeg: 0, friction: 0.6, restitution: 0.22, body: null, grab: null, fling: 0, peakImpactN: 0 };
const customGravity = Array.isArray(DATA.world?.gravity);
const looseParts = solidParts.length ? solidParts : DATA.parts;
function dropBody(height) {
  if (!KERNEL_UP || robotTree || customGravity) return; // a robot or non-Earth gravity world needs MuJoCo
  const grams = looseParts.map(p => Math.max(p.mass_g || 1, 0.1)), mass = grams.reduce((a, b) => a + b, 0);
  const com = looseParts.reduce((sum, p, i) => V3.add(sum, V3.scale(p.com, grams[i] / mass)), [0, 0, 0]);
  const off = looseParts.map(p => V3.sub(p.com, com));
  const inertia = [0, 1, 2].map(k => looseParts.reduce((sum, p, i) => sum + (p.inertia[k] || 100) + grams[i] * (V3.dot(off[i], off[i]) - off[i][k] ** 2), 0));
  T3Kernel.freeOpen({ mass, com, invI: inertia.map(x => 1 / Math.max(x, 10)), lift: deskShift + height, hull: looseParts.flatMap((p, i) => p.hull.map((x, j) => x + off[i][j % 3])) });
  Object.assign(sim, { body: { com, size: V3.len(V3.sub(maxB, minB)), origin: [0, 0, deskShift + height], quat: [1, 0, 0, 0] }, grab: null, fling: 0, peakImpactN: 0 });
}
// `localPt` counts from the center of mass, as the kernel does.
const bodyPoint = ({ origin, quat, com }, local) => V3.add(origin, Q.rot(quat, V3.add(com, local)));
// A flick is a short pull above the middle of the assembly, up and to one side. It leaves at about 0.4 m/s.
const FLING_S = 0.05, FLING_MM = [56, 0, 79]; // how long, and how far ahead the pull stays. Half to double the length is sensible
function flingBody() { if (sim.body) sim.fling = FLING_S; }
function stepBody(dt) {
  const b = sim.body;
  if (!b) return;
  sim.fling = sim.grab ? 0 : Math.max(0, sim.fling - dt);
  const top = [0, 0, b.size * 0.2], pull = sim.grab ? { local: sim.grab.localPt, target: sim.grab.target }
    : sim.fling ? { local: top, target: V3.add(bodyPoint(b, top), FLING_MM) } : null;
  const { origin, quat, pullN, hitN } = T3Kernel.freeStep(dt, { tilt: sim.tiltDeg, friction: sim.friction, bounce: sim.restitution, grab: pull });
  Object.assign(b, { origin, quat });
  if (sim.grab) sim.grab.forceN = pullN;
  sim.peakImpactN = Math.max(sim.peakImpactN, hitN);
}
dropBody(20);

// Tilted gravity --------------------------------------------------------------------------------
// Degrees from the vertical. Friction of 0.6 holds a part up to 31, beyond that everything slides away for good. 15 to 30 is sensible.
const TILT_MAX = 25;
const tiltHtml = tilt => `<label class="try-tilt" title="${T('重力の向きを傾けます。床の外へ出そうになると水平に戻します', 'Tilts the direction of gravity. It goes back to level before the model leaves the desk')}">${T('重力の傾き', 'Gravity tilt')}<input id="try-gravity" type="range" min="${-TILT_MAX}" max="${TILT_MAX}" step="1" value="${tilt}"><output id="try-gravity-val">${tilt}°</output></label>`;
const tiltNow = () => mj.on ? Math.round(mj.state.gravityTilt || 0) : sim.tiltDeg;
function setTilt(degrees) {
  const slider = document.getElementById('try-gravity'), tilt = Math.max(-TILT_MAX, Math.min(TILT_MAX, degrees));
  if (!slider) return;
  slider.value = tilt; setText('try-gravity-val', `${tilt}°`);
  if (mj.on) sendCmd({ cmd: 'tilt', degrees: tilt }); else sim.tiltDeg = tilt;
}
// A model that slides, falls or walks stays on the screen. Up to STILL from where it started the camera rests, and from
// FOLLOWED on the model is in the middle. However fast it rolls, it is never more than LAG_MOST ahead of the camera: half of
// the framed view, so at most 0.5. Things that roll never stop on a slope, so at LEVEL_FROM the slope ends, and at
// RETURN_FROM, before the edge of the desk, the model goes back to its start. All as shares of `radius`; the desk reaches 6.8.
const STILL = 0.2, FOLLOWED = 0.6, LAG_MOST = 0.5, LEVEL_FROM = 2.5, RETURN_FROM = 5.5, FOLLOW_S = 0.18;
const sight = { shift: [0, 0, 0], returned: -Infinity, leveled: -Infinity };
const canStray = () => mj.on ? !['mechanism', 'robot'].includes(mj.state.mode) || Boolean(mj.info.freeBase) : Boolean(sim.body) && !hasMech && !robotTree;
// How far each part is from where it was designed, and the whole model by its mass.
function strayed() {
  const each = looseParts.map(p => V3.sub(matPt(partMatrix(p), p.com), V3.add(p.com, [0, 0, deskShift]))), grams = looseParts.map(p => Math.max(p.mass_g || 1, 0.1));
  const all = grams.reduce((a, b) => a + b, 0);
  return { off: each.reduce((sum, x, i) => V3.add(sum, V3.scale(x, grams[i] / all)), [0, 0, 0]), most: Math.max(...each.map(V3.len)) };
}
const wantedShift = off => V3.scale(off, Math.max(0, Math.min(1, (V3.len(off) / radius - STILL) / (FOLLOWED - STILL))));
function keepInSight(dt) {
  if (!canStray() || mj.grab || sim.grab) return;
  let { off, most } = strayed();
  const away = V3.len(off) / radius, now = performance.now(), untouched = framed.cam === camKey();
  // The engine needs a moment to answer, so neither is asked twice.
  const due = (act, when) => when && now - sight[act] > 1500 && Boolean(sight[act] = now);
  if (due('returned', !(away <= RETURN_FROM))) {
    setTilt(0);
    if (mj.on) sendCmd({ cmd: 'reset' }); else { dropBody(4); ({ off } = strayed()); }
    showToast(T('机の外に出たので、元の位置に戻しました', 'It left the desk, so it was put back where it started'));
  } else if (due('leveled', most > LEVEL_FROM * radius && tiltNow() !== 0)) {
    setTilt(0);
    showToast(T('机から出ないように、重力を水平に戻しました', 'Gravity is level again, so that the model stays on the desk'));
  }
  if (!Number.isFinite(V3.len(off))) return;
  const behind = V3.sub(wantedShift(off), sight.shift), lag = V3.len(behind);
  const step = V3.scale(behind, 1 - Math.min(Math.exp(-dt / FOLLOW_S), LAG_MOST * radius / Math.max(lag, 1e-9)));
  if (V3.len(step) < 1e-4) return;
  cam.target = V3.add(cam.target, step); sight.shift = V3.add(sight.shift, step);
  if (untouched) framed.cam = camKey();
}

// MuJoCo engine of the Studio server ---------------------------------------------------------
const SILENCE_MS = 3000;     // without a state message for this long the page goes offline
const GRAB_REPEAT_MS = 250;  // the engine lets go after 2 s without grab_move; at most 500
const mj = {
  on: false, connecting: false, want: true, gen: 0, info: null, es: null, state: null, lastMsg: 0,
  queue: [], sending: false, grab: null, grabTimer: 0, saidStale: '',
};
const PAGE_REVISION = DATA.revision || DATA.version;
const isOtherRevision = revision => Boolean(revision) && revision !== PAGE_REVISION;
const NOTICE_MS = 6000; // an error of the design takes longer to read than other messages
async function askPhysics() {
  try { return await (await fetch('/physics/info', { cache: 'no-store' })).json(); }
  catch { return { available: false, reason: 'Cannot connect to Studio server' }; }
}
// The engine runs another design than the one on this page, so its poses do not fit these parts.
function leaveOtherRevision(info) {
  stopPhysics();
  mj.info = info;
  renderEngineToggle();
  offerReload(info.revision);
  showToast(info.stale
    ? T(`デザインにエラーがあります。直すとライブ物理に戻れます: ${info.staleReason}`, `The design has an error. Live physics returns once it is fixed: ${info.staleReason}`)
    : T('デザインが変わりました。ライブ物理を使うには再読み込みしてください（メモとピンは残ります）', 'The design changed. Reload to use live physics (notes and pins are kept)'), NOTICE_MS);
}
// A broken edit leaves the engine on the last design that worked, which is the one on this page. Said once per error.
function sayStale(info) {
  Object.assign(mj.info, { stale: info.stale, staleReason: info.staleReason });
  const reason = info.stale ? info.staleReason : '';
  if (reason && reason !== mj.saidStale) showToast(T(`変更にエラーがあるため、前のデザインで動かしています: ${reason}`, `Your edit has an error and is not applied yet. Physics runs the previous design: ${reason}`), NOTICE_MS);
  mj.saidStale = reason;
  renderEngineToggle();
}
function sendCmd(payload) {
  if (!mj.on) return;
  const last = mj.queue[mj.queue.length - 1];
  // Targets of several joints wait side by side, for example of a left and a right one that move together.
  const others = mj.queue.findLastIndex(c => c.cmd !== 'set_joint_target'), same = mj.queue.findIndex((c, i) => i > others && c.name === payload.name);
  if (payload.cmd === 'set_joint_target' && same >= 0) mj.queue[same] = payload;
  else if (last && last.cmd === payload.cmd && (payload.cmd === 'grab_move' || payload.cmd === 'tilt')) mj.queue[mj.queue.length - 1] = payload;
  else mj.queue.push(payload);
  if (!mj.sending) pumpCommands(mj.gen);
}
// One request at a time: a grab_end that overtakes its grab_start would leave the part hanging.
async function pumpCommands(gen) {
  mj.sending = true;
  while (gen === mj.gen && mj.queue.length) {
    const payload = mj.queue.shift();
    try {
      const res = await postCmd(payload);
      if (gen !== mj.gen) return;
      if (!res.ok) commandRefused(payload, res.status, await res.json().catch(() => ({})));
    } catch { /* The watchdog notices an engine that is gone. */ }
  }
  if (gen === mj.gen) mj.sending = false;
}
function postCmd(payload) {
  return fetch('/physics/cmd', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(payload), keepalive: true });
}
function commandRefused(payload, status, reply) {
  if (payload.cmd === 'grab_start') dropGrab();
  if (payload.cmd === 'grab_move' || payload.cmd === 'grab_end') return;
  showToast(reply.code === 'not_movable' ? 'This part is fixed and cannot be moved'
    : robotTree && reply.error ? reply.error
    : reply.code === 'not_applicable' ? 'Action not available for this mechanism' : `Command error (${status})`);
}
function dropGrab() {
  mj.grab = null;
  clearInterval(mj.grabTimer);
  canvas.classList.remove('grabbing-part');
}
async function startPhysics(asked = false) {
  if (!DATA.liveServer || mj.on || mj.connecting || extReplay.on) return;
  const gen = ++mj.gen;
  mj.connecting = true; mj.queue = []; mj.sending = false;
  renderEngineToggle();
  const info = await askPhysics();
  if (gen !== mj.gen) return;
  mj.info = info;
  if (!info.available) {
    mj.connecting = false;
    renderEngineToggle();
    if (asked) showToast(`MuJoCo unavailable: ${info.reason || 'unknown error'}`);
    return;
  }
  if (isOtherRevision(info.revision)) return leaveOtherRevision(info);
  sayStale(info);
  mj.lastMsg = performance.now();
  // The server refuses the stream when its engine changed since the answer above.
  const es = mj.es = new EventSource('/physics/stream' + (info.revision ? `?revision=${encodeURIComponent(info.revision)}` : ''));
  es.addEventListener('info', e => {
    if (gen !== mj.gen) return;
    const now = JSON.parse(e.data);
    if (isOtherRevision(now.revision)) leaveOtherRevision({ ...mj.info, ...now }); else sayStale(now);
  });
  es.onmessage = e => {
    if (gen !== mj.gen) return;
    let state;
    try { state = JSON.parse(e.data); } catch { return; }
    if (!state.poses) return;
    mj.state = state; mj.lastMsg = performance.now();
    if (!mj.on) {
      mj.on = true; mj.connecting = false;
      mech.grab = null; sim.grab = null;
      renderEngineToggle(); renderDock();
    }
  };
  // The browser reconnects by itself unless the server refused the stream.
  es.onerror = async () => {
    if (gen !== mj.gen) return;
    const refused = es.readyState === EventSource.CLOSED, now = await askPhysics();
    if (gen !== mj.gen) return;
    if (isOtherRevision(now.revision)) leaveOtherRevision(now);
    else if (refused) stopPhysics(`MuJoCo stopped — switched to ${OFFLINE}`);
  };
}
function stopPhysics(message = '') {
  if (mj.grab) postCmd({ cmd: 'grab_end' }).catch(() => {});
  dropGrab();
  const wasOn = mj.on;
  mj.gen++;
  mj.es?.close();
  Object.assign(mj, { es: null, on: false, connecting: false, queue: [], sending: false });
  if (wasOn && mj.state?.mode === 'mechanism' && DATA.driver) {
    // The offline drive goes on where the engine stopped.
    const ph = mj.state.phase || 0;
    mech.t = DATA.driver.loop ? ((ph % 1) + 1) % 1 : Math.max(0, Math.min(1, ph));
    mech.vel = 0; mech.auto = false;
  } else if (wasOn && !hasMech) dropBody(4);
  mj.state = null;
  if (message) showToast(message);
  if (activeTab === 'try') { renderEngineToggle(); renderDock(); }
}
if (DATA.liveServer) {
  setInterval(() => {
    if (!mj.es || performance.now() - mj.lastMsg < SILENCE_MS) return;
    stopPhysics(`MuJoCo timed out — switched to ${OFFLINE}`);
  }, 250);
  // Timers of a hidden page sleep, so its last message looks older than it is.
  document.addEventListener('visibilitychange', () => { mj.lastMsg = performance.now(); });
}
// What moves the parts while MuJoCo does not. Nothing in the page can compute the physics of a robot.
const OFFLINE = robotTree ? T('姿勢表示', 'Pose view') : T('ローカル計算', 'Local physics');
function engineName() {
  return ((mj.info?.engine || 'MuJoCo 4.2').split('.').slice(0, 2).join('.')) + ' Live';
}
function renderEngineToggle() {
  const b = document.getElementById('try-engine');
  if (!b) return;
  if (scopeOpen()) renderDrawer();
  b.textContent = mj.on ? engineName() : OFFLINE;
  b.classList.toggle('active', mj.on);
  b.classList.toggle('connecting', mj.connecting);
  b.classList.toggle('stale', mj.on && Boolean(mj.info.stale));
  b.setAttribute('aria-pressed', String(mj.on));
  b.title = mj.on ? (mj.info.stale ? T(`前のデザインで動作中: ${mj.info.staleReason}`, `Runs the previous design: ${mj.info.staleReason}`) : `Click to switch to ${OFFLINE}`)
    : mj.connecting ? 'Starting MuJoCo…'
    : isOtherRevision(mj.info?.revision) ? T('デザインが変わりました。再読み込みしてください', 'The design changed. Reload the page')
    : mj.info && !mj.info.available ? `MuJoCo unavailable: ${mj.info.reason || ''}` : 'Click to switch to MuJoCo';
}

// Joints and what moves with them -------------------------------------------------------------
let selectedJointName = null;
let highlightedPartIds = new Set();
// The last `t3build physics`. A run of another revision says nothing about the design on this page.
const physCurrent = Boolean(DATA.physics && !DATA.physicsStale && (!DATA.physics.revision || !DATA.revision || DATA.physics.revision === DATA.revision));
const lastRun = physCurrent ? DATA.physics : null;
const sameParts = (a = [], b = []) => a.length === b.length && a.every(id => b.includes(id));
const withParts = list => (list || []).filter(j => j.parts?.length);
// The coupling comes from the running engine or from the design. The last run only adds the inertia of joints that still hold the same parts.
function jointInfo() {
  const links = DATA.mechanismLinks || {}, ran = lastRun?.mechanism || {}, live = mj.on && withParts(mj.info.joints).length ? mj.info : null;
  const base = live || (withParts(links.joints).length ? links : ran), old = new Map(withParts(ran.joints).map(j => [j.name, j]));
  const joints = withParts(base.joints).map(j => {
    const was = old.get(j.name);
    return was && !live && sameParts(was.parts, j.parts) ? { ...was, ...j, ratio: j.ratio ?? was.ratio } : j;
  });
  const current = live || (joints.length && joints.length === old.size && joints.every(j => sameParts(old.get(j.name)?.parts, j.parts)) ? ran : {});
  const driver = joints.find(j => j.driver === true)?.name || base.driver?.joint || base.driver?.name || base.driverJoint;
  return {
    joints: joints.map(j => ({ ...j, driver: j.name === driver })),
    fixed: base.fixedParts || links.fixedParts || [], reference: base.referenceParts || links.referenceParts || [],
    inertia: Number.isFinite(current.inertiaEff) ? { value: current.inertiaEff, unit: current.inertiaEffUnit || '' } : null,
  };
}
// Choosing the chosen joint again lets go of it. The list stays as it is, so the keyboard focus does too.
function selectJoint(name) {
  const joint = name === selectedJointName ? null : (robotTree && name && robotJoint(name)) || jointInfo().joints.find(j => j.name === name);
  if (joint) lightPart(null);
  selectedJointName = joint?.name || null;
  highlightedPartIds = new Set(joint ? [...joint.parts, ...(joint.referenceParts || [])] : []);
  for (const b of document.querySelectorAll('#drawer [data-joint]')) {
    b.classList.toggle('active', b.dataset.joint === selectedJointName);
    b.setAttribute('aria-pressed', String(b.dataset.joint === selectedJointName));
  }
}

// What the numbers of Try it cover ------------------------------------------------------------
const RIGID_ONLY = () => T('剛体だけを計算します', 'Rigid bodies only');
const NO_PAIRS = () => T('機構の部品どうしは接触しません。関節の比だけで動きます', 'Parts of a mechanism do not touch each other. The joints alone move them');
function offlineScope() {
  const pair = T('部品 × 部品', 'Part × part');
  if (robotTree) {
    const why = T('関節の角度だけを表示します', 'Only joint angles are shown');
    return { solver: OFFLINE, bodyModel: 'rigid', mode: 'pose', input: { summary: T('姿勢とスライダー', 'Poses and sliders') },
      contacts: { evaluated: false, pairs: [], excluded: [{ pair, reason: why }] },
      notEvaluated: { contactForce: why, tilt: why, torque: why, elasticDeformation: RIGID_ONLY() } };
  }
  if (customGravity && !hasMech) {
    const why = T('このページのオフライン落下計算は地球重力 (9.81 m/s²) 専用です。この世界の重力は MuJoCo Live または `t3build physics` で計算してください',
      'Offline browser drop only models Earth gravity (9.81 m/s²). Use MuJoCo Live or `t3build physics` for this world gravity');
    return {
      solver: OFFLINE, bodyModel: 'rigid', mode: 'static', input: { summary: T('表示のみ（重力設定あり）', 'Display only (custom gravity)') },
      contacts: { evaluated: false, pairs: [], excluded: [{ pair, reason: why }] },
      notEvaluated: { gravityDrop: why, partToPartContact: why, elasticDeformation: RIGID_ONLY() },
    };
  }
  return {
    solver: OFFLINE, bodyModel: 'rigid', mode: hasMech ? 'mechanism' : 'free', input: { summary: T('画面での操作', 'Interactive input on this page') },
    contacts: hasMech ? { evaluated: false, pairs: [], excluded: [{ pair, reason: NO_PAIRS() }] }
      : { evaluated: true, pairs: [T('全体（1 つの剛体）× 机', 'Whole assembly as one body × desk')], excluded: [{ pair, reason: T('全部品を 1 つの剛体として動かします', 'All parts move as one rigid body') }] },
    notEvaluated: {
      partToPartContact: hasMech ? NO_PAIRS() : T('全部品を 1 つの剛体として動かします', 'All parts move as one rigid body'),
      ...(hasMech ? { max_contact_force_N: NO_PAIRS(), inertia: T('動きだけの近似です', 'The motion is only approximated') } : {}),
      elasticDeformation: RIGID_ONLY(),
    },
  };
}
// A run of an older design is not shown. The live engine always runs the design of this page.
const physOutdated = () => Boolean(DATA.physics) && !physCurrent && !mj.on;
function shownScope() {
  if (mj.on) return { from: 'live', scope: mj.info.scope };
  return lastRun?.scope ? { from: 'run', scope: lastRun.scope } : { from: 'page', scope: offlineScope() };
}
const contactSkipped = () => mj.on && Boolean(mj.info.scope.notEvaluated.max_contact_force_N);
// A recording has no joint that could be driven.
const tryIsMech = () => extReplay.on ? false : mj.on ? mj.state.mode === 'mechanism' : hasMech;
function canGrab(p) {
  if (extReplay.on) return false;
  if (mj.on) return mj.info.movable ? mj.info.movable.includes(p.id) : p.process !== 'reference';
  return hasMech ? Boolean(p.motion && (p.motion.degrees || slideLen(p.motion))) : Boolean(sim.body) && looseParts.includes(p);
}
function grabTarget(e, g) {
  const { ro, rd, fwd } = pointerRay(e);
  // A turning part is pulled within its own plane of rotation, unless that plane is seen edge-on.
  const flat = g.axis && Math.abs(V3.dot(rd, g.axis)) > 0.12 && rayPlanePt(ro, rd, g.start, g.axis);
  const pt = flat || V3.add(ro, V3.scale(rd, g.depth / Math.max(0.15, V3.dot(rd, fwd))));
  if (mj.state.mode !== 'mechanism') pt[2] = Math.max(1.0, pt[2]);
  return pt;
}

