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
  if (!DATA.liveServer || mj.on || mj.connecting) return;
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
const tryIsMech = () => mj.on ? mj.state.mode === 'mechanism' : hasMech;
function canGrab(p) {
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

