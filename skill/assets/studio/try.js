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
let selectedPartId = DATA.parts[0]?.id || null;
let openParts = new Set([DATA.parts[0]?.id]);
let measurePts = [];
let activeBuildStep = 0;
const printParts = DATA.parts.filter(p => p.process === 'print');
const cutParts = DATA.parts.filter(p => p.process === 'cut');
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
    for (const p of DATA.parts) if (p.layer !== 'cut' && partStyle(p)) bodies.push([p.hull.map((x, k) => x + p.com[k % 3]), extMatrix(p)]);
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

// 6-DOF Live Grab Physics (for non-mechanism assemblies in Try it)
const G_MM = 9810.0;
const sim = { tiltDeg: 0, friction: 0.65, restitution: 0.22, bonded: true, bodies: [], grab: null, hoverBody: null, peakImpactN: 0, maxTiltDeg: 0 };
function initLiveBodies(dropH = 22) {
  const dyn = DATA.parts.filter(p => p.process !== 'reference');
  const active = dyn.length ? dyn : DATA.parts;
  const shift = deskShift + dropH;
  sim.bodies = []; sim.grab = null; sim.peakImpactN = 0; sim.maxTiltDeg = 0;
  let totalM = 0, com = [0,0,0];
  for (const p of active) { const m = Math.max(p.mass_g||1, 0.1); totalM += m; com[0]+=p.com[0]*m; com[1]+=p.com[1]*m; com[2]+=p.com[2]*m; }
  com = V3.scale(com, 1/totalM);
  let I = [0,0,0]; const hull = [];
  for (const p of active) {
    const m = Math.max(p.mass_g||1, 0.1), d = V3.sub(p.com, com);
    I[0]+=(p.inertia[0]||100)+m*(d[1]*d[1]+d[2]*d[2]); I[1]+=(p.inertia[1]||100)+m*(d[0]*d[0]+d[2]*d[2]); I[2]+=(p.inertia[2]||100)+m*(d[0]*d[0]+d[1]*d[1]);
    for (let i=0;i<p.hull.length;i+=3) hull.push([p.hull[i]+d[0], p.hull[i+1]+d[1], p.hull[i+2]+d[2]]);
  }
  sim.bodies.push({
    id: '__asm__', parts: active, mass: totalM, invMass: 1/totalM,
    invI: [1/Math.max(I[0],10), 1/Math.max(I[1],10), 1/Math.max(I[2],10)],
    comOrig: com, pos: [com[0], com[1], com[2]+shift], quat: [1,0,0,0], vel: [0,0,0], ang: [0,0,0], hull, radius
  });
}
function bodyCadOrigin(b) { return V3.sub(b.pos, Q.rot(b.quat, b.comOrig)); }
function applyImpulse(b, imp, rW) {
  b.vel = V3.add(b.vel, V3.scale(imp, b.invMass));
  const tL = Q.rot(Q.conj(b.quat), V3.cross(rW, imp));
  b.ang = V3.add(b.ang, Q.rot(b.quat, [tL[0]*b.invI[0], tL[1]*b.invI[1], tL[2]*b.invI[2]]));
}
function stepLivePhysics(dtF) {
  const subs = 8, dt = Math.min(dtF, 0.033) / subs;
  const rad = sim.tiltDeg * Math.PI / 180, gx = G_MM*Math.sin(rad), gz = -G_MM*Math.cos(rad);
  for (let s=0;s<subs;s++) {
    for (const b of sim.bodies) {
      b.vel[0]+=gx*dt; b.vel[2]+=gz*dt;
      if (sim.grab && sim.grab.body === b) {
        const rW = Q.rot(b.quat, sim.grab.localPt), anchor = V3.add(b.pos, rW);
        const ptV = V3.add(b.vel, V3.cross(b.ang, rW));
        let f = V3.sub(V3.scale(V3.sub(sim.grab.target, anchor), b.mass*220), V3.scale(ptV, b.mass*24));
        const fm = V3.len(f), cap = b.mass*G_MM*14; if (fm > cap) f = V3.scale(f, cap/fm);
        sim.grab.forceN = V3.len(f)/1e6;
        applyImpulse(b, V3.scale(f, dt), rW);
      }
      b.vel = V3.scale(b.vel, Math.exp(-0.35*dt)); b.ang = V3.scale(b.ang, Math.exp(-0.9*dt));
      b.pos = V3.add(b.pos, V3.scale(b.vel, dt));
      const dq = Q.mul([0,b.ang[0],b.ang[1],b.ang[2]], b.quat);
      b.quat = Q.norm([b.quat[0]+0.5*dq[0]*dt, b.quat[1]+0.5*dq[1]*dt, b.quat[2]+0.5*dq[2]*dt, b.quat[3]+0.5*dq[3]*dt]);
      let deepest = 0; const cts = [];
      for (const lv of b.hull) { const rW=Q.rot(b.quat,lv), wz=b.pos[2]+rW[2]; if (wz<0){ cts.push({rW,pen:-wz}); if(-wz>deepest)deepest=-wz; } }
      if (cts.length) {
        b.pos[2] += deepest * 0.78;
        const sh = 1/Math.sqrt(cts.length); let impSum = 0;
        for (const ct of cts) {
          const rW=ct.rW, vP=V3.add(b.vel,V3.cross(b.ang,rW));
          if (vP[2] < 0) {
            const rnL=Q.rot(Q.conj(b.quat),[rW[1],-rW[0],0]);
            const angT=rnL[0]*rnL[0]*b.invI[0]+rnL[1]*rnL[1]*b.invI[1]+rnL[2]*rnL[2]*b.invI[2];
            const jn = -(1+(Math.abs(vP[2])>120?sim.restitution:0))*vP[2]/(b.invMass+angT)*sh;
            impSum += jn; applyImpulse(b, [0,0,jn], rW);
            const vP2=V3.add(b.vel,V3.cross(b.ang,rW)), vtL=Math.hypot(vP2[0],vP2[1]);
            if (vtL > 1e-3) {
              const td=[vP2[0]/vtL,vP2[1]/vtL,0], rtL=Q.rot(Q.conj(b.quat),V3.cross(rW,td));
              const at=rtL[0]*rtL[0]*b.invI[0]+rtL[1]*rtL[1]*b.invI[1]+rtL[2]*rtL[2]*b.invI[2];
              const jt=Math.max(-sim.friction*jn, Math.min(sim.friction*jn, -vtL/(b.invMass+at)*sh));
              applyImpulse(b, V3.scale(td, jt), rW);
            }
          }
        }
        sim.peakImpactN = Math.max(sim.peakImpactN, (impSum/dt)/1e6);
        if (!sim.grab && V3.len(b.vel)<12 && V3.len(b.ang)<0.25) { b.vel=V3.scale(b.vel,0.85); b.ang=V3.scale(b.ang,0.82); }
      }
      sim.maxTiltDeg = Math.max(sim.maxTiltDeg, Q.tiltDeg(b.quat));
    }
  }
}
initLiveBodies(20);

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
  if (last && last.cmd === payload.cmd && (payload.cmd === 'grab_move' || payload.cmd === 'tilt')) mj.queue[mj.queue.length - 1] = payload;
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
    else if (refused) stopPhysics('MuJoCo stopped — switched to Offline JS');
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
  } else if (wasOn && !hasMech) initLiveBodies(4);
  mj.state = null;
  if (message) showToast(message);
  if (activeTab === 'try') { renderEngineToggle(); renderDock(); }
}
if (DATA.liveServer) {
  setInterval(() => {
    if (!mj.es || performance.now() - mj.lastMsg < SILENCE_MS) return;
    stopPhysics('MuJoCo timed out — switched to Offline JS');
  }, 250);
  // Timers of a hidden page sleep, so its last message looks older than it is.
  document.addEventListener('visibilitychange', () => { mj.lastMsg = performance.now(); });
}
function engineName() {
  return ((mj.info?.engine || 'MuJoCo 4.2').split('.').slice(0, 2).join('.')) + ' Live';
}
function renderEngineToggle() {
  const b = document.getElementById('try-engine');
  if (!b) return;
  if (scopeOpen()) renderDrawer();
  b.textContent = mj.on ? engineName() : 'Offline JS';
  b.classList.toggle('active', mj.on);
  b.classList.toggle('connecting', mj.connecting);
  b.classList.toggle('stale', mj.on && Boolean(mj.info.stale));
  b.setAttribute('aria-pressed', String(mj.on));
  b.title = mj.on ? (mj.info.stale ? T(`前のデザインで動作中: ${mj.info.staleReason}`, `Runs the previous design: ${mj.info.staleReason}`) : 'Click to switch to Offline JS')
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
  const joint = name === selectedJointName ? null : jointInfo().joints.find(j => j.name === name);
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
// Engines before 0.4 send no scope. Their contact settings follow from the mode.
function liveScope() {
  if (mj.info.scope) return mj.info.scope;
  const loose = mj.info.mode !== 'mechanism', touches = loose || mj.info.freeBase;
  return {
    solver: mj.info.engine, bodyModel: 'rigid', mode: mj.info.mode, input: { summary: T('画面での操作', 'Interactive input on this page') },
    contacts: { evaluated: touches, pairs: touches ? [T('部品 × 床', 'Parts × floor')] : [], excluded: loose ? [] : [{ pair: T('部品 × 部品', 'Part × part'), reason: NO_PAIRS() }] },
    notEvaluated: { ...(touches ? {} : { max_contact_force_N: NO_PAIRS() }), elasticDeformation: RIGID_ONLY() },
  };
}
function offlineScope() {
  const pair = T('部品 × 部品', 'Part × part');
  return {
    solver: 'Offline JS', bodyModel: 'rigid', mode: hasMech ? 'mechanism' : 'free', input: { summary: T('画面での操作', 'Interactive input on this page') },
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
  if (mj.on) return { from: 'live', scope: liveScope() };
  return lastRun?.scope ? { from: 'run', scope: lastRun.scope } : { from: 'page', scope: offlineScope() };
}
const contactSkipped = () => {
  if (!mj.on) return false;
  const said = mj.info.scope?.notEvaluated;
  return said ? Boolean(said.max_contact_force_N) : mj.info.mode === 'mechanism' && !mj.info.freeBase;
};
// A recording has no joint that could be driven.
const tryIsMech = () => extReplay.on ? false : mj.on ? mj.state.mode === 'mechanism' : hasMech;
function canGrab(p) {
  if (extReplay.on) return false;
  if (mj.on) return mj.info.movable ? mj.info.movable.includes(p.id) : p.process !== 'reference';
  return hasMech ? Boolean(p.motion && (p.motion.degrees || slideLen(p.motion))) : sim.bodies.some(b => b.parts.includes(p));
}
function grabTarget(e, g) {
  const { ro, rd, fwd } = pointerRay(e);
  // A turning part is pulled within its own plane of rotation, unless that plane is seen edge-on.
  const flat = g.axis && Math.abs(V3.dot(rd, g.axis)) > 0.12 && rayPlanePt(ro, rd, g.start, g.axis);
  const pt = flat || V3.add(ro, V3.scale(rd, g.depth / Math.max(0.15, V3.dot(rd, fwd))));
  if (mj.state.mode !== 'mechanism') pt[2] = Math.max(1.0, pt[2]);
  return pt;
}

