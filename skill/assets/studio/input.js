function headPose(plateIdx) {
  const b = plateBoxes[plateIdx] || { x0: bedW * 0.3, y0: bedD * 0.3, x1: bedW * 0.7, y1: bedD * 0.7 };
  if (bedRun.t >= 0.999) {
    return { x: 22, y: bedD - 20, z: Math.min(printerFrameH - 44, printTop + 16), active: false };
  }
  const u = bedRun.t;
  const px = 0.5 + 0.48 * Math.sin(u * Math.PI * 2 * 14 + plateIdx * 1.3);
  const py = 0.5 + 0.48 * Math.sin(u * Math.PI * 2 * 3.7 + 0.7 + plateIdx);
  const x = Math.max(12, Math.min(bedW - 12, b.x0 + (b.x1 - b.x0) * px));
  const y = Math.max(12, Math.min(bedD - 12, b.y0 + (b.y1 - b.y0) * py));
  const z = Math.max(0.4, Math.min(printerFrameH - 42, u * printTop));
  const pxPrev = 0.5 + 0.48 * Math.sin(Math.max(0, u - 0.008) * Math.PI * 2 * 14 + plateIdx * 1.3);
  const pyPrev = 0.5 + 0.48 * Math.sin(Math.max(0, u - 0.008) * Math.PI * 2 * 3.7 + 0.7 + plateIdx);
  const lx = Math.max(12, Math.min(bedW - 12, b.x0 + (b.x1 - b.x0) * pxPrev));
  const ly = Math.max(12, Math.min(bedD - 12, b.y0 + (b.y1 - b.y0) * pyPrev));
  return { x, y, z, lx, ly, active: u > 0.005 };
}

function clipHeight() {
  return activeTab === 'build' && buildMode === 'bed' && bedRun.t < 1 ? bedRun.t * printTop : 1e9;
}

// Camera ------------------------------------------------------------------------------------
const FOV = 0.62; // vertical, in radians
const cam = { yaw: -0.78, pitch: 0.56, dist: radius * 2.55, target: [...center], goal: null };
function getEye() {
  const cp=Math.cos(cam.pitch), sp=Math.sin(cam.pitch);
  return [cam.target[0]+cam.dist*cp*Math.cos(cam.yaw), cam.target[1]+cam.dist*cp*Math.sin(cam.yaw), cam.target[2]+cam.dist*sp];
}
const cameraVp = (w, h) => M4.mul(M4.persp(FOV, w / Math.max(h, 1), 0.5, Math.max(radius * 50, cam.dist * 4)), M4.lookAt(getEye(), cam.target, [0,0,1]));
// What the view is about: the one part of a strength tab, otherwise the whole model.
function subject() {
  const st = activeStudy();
  return st ? partSpan(st) : { center, radius };
}
// The desk of Try it is opaque, so an eye below it sees nothing of the model. Every change of the camera there ends here.
// What the camera looks at goes no deeper than the desk, or than `lowest` if the page itself framed it deeper. Then the view
// turns up until the eye is above the desk. Beyond the angle of the first view the place it looks at rises instead.
const DESK_Z = 0, EYE_ABOVE = 0.05, TURN_UP_TO = 0.56; // EYE_ABOVE is a share of `radius`, 0.03 to 0.15 is sensible
function stayAboveDesk(lowest = cam.target[2]) {
  if (activeTab !== 'try') return;
  const least = DESK_Z + radius * EYE_ABOVE;
  cam.target[2] = Math.max(cam.target[2], Math.min(DESK_Z, lowest));
  cam.pitch = Math.max(cam.pitch, Math.min(TURN_UP_TO, Math.asin(Math.max(-1, Math.min(1, (least - cam.target[2]) / cam.dist)))));
  cam.target[2] = Math.max(cam.target[2], least - cam.dist * Math.sin(cam.pitch));
}
function setView(v, targetOverride = null, distOverride = null) {
  cam.goal = null;
  const { center, radius } = subject();
  const cssW = canvas.clientWidth || window.innerWidth || 1000;
  const cssH = canvas.clientHeight || window.innerHeight || 640;
  const aspect = cssW / Math.max(cssH, 1);
  const mobilePad = aspect < 0.78 ? Math.min(1.62, 1.05 / Math.max(aspect, 0.46)) : 1.0;
  if (activeTab === 'build' && buildMode === 'bed') {
    // Fit occupied plate bounds cleanly higher & clear of the right drawer and bottom dock
    const occX = (plateBoxes[0].x0 + plateBoxes[plateCount - 1].x1 + plateX(plateCount - 1)) * 0.5;
    const occY = (plateBoxes[0].y0 + plateBoxes[0].y1) * 0.5;
    cam.target = [Number.isFinite(occX) ? occX * 0.65 + bedSpan * 0.2 : bedSpan * 0.5, Number.isFinite(occY) ? occY * 0.5 + bedD * 0.24 : bedD * 0.48, Math.max(16, printTop * 0.45)];
    cam.dist = Math.max(bedSpan, bedD) * 1.98 * mobilePad;
  } else {
    const baseTgt = targetOverride ? [...targetOverride] : [...center];
    if (aspect < 0.78 && !targetOverride) baseTgt[2] -= radius * 0.26; // keep model centered in upper exposed mobile stage
    cam.target = baseTgt;
    const asmBoost = (activeTab === 'build' && buildMode === 'assembly') ? 1.18 : 1.0;
    cam.dist = (distOverride || radius * 2.55 * asmBoost) * mobilePad;
  }
  if (v === 'iso') {
    cam.yaw = activeTab === 'build' && buildMode === 'bed' ? -0.92 : -0.78;
    cam.pitch = activeTab === 'build' && buildMode === 'bed' ? 0.72 : 0.56;
  }
  if (v === 'front') { cam.yaw = -Math.PI/2; cam.pitch = 0.08; }
  if (v === 'right') { cam.yaw = 0; cam.pitch = 0.08; }
  if (v === 'top') { cam.yaw = -Math.PI/2; cam.pitch = 1.48; }
  if (!targetOverride) fitWidth();
  sight.shift = targetOverride && activeTab === 'try' ? wantedShift(strayed().off) : [0, 0, 0];
  framed = { cam: camKey(), area: '', width: 0 };
}
// Every solid part where it belongs, whatever the current step shows, so that the view stays still from step to step.
const assembledBodies = () => DATA.parts.filter(p => !p.layer || (p.layer !== 'cut' && layerOn[p.layer])).map(p => [p.v, M4.ident()]);
// On a portrait screen a wide model would run out on both sides. Moves away until it fits, never closer.
const FIT_WIDTH = 0.9;
function fitWidth() {
  const cssW = canvas.clientWidth || window.innerWidth || 1000, cssH = canvas.clientHeight || window.innerHeight || 640;
  if (cssW >= cssH || (activeTab === 'build' && buildMode === 'bed')) return;
  const st = activeStudy();
  const bodies = st ? shownBodies() : activeTab === 'build' ? assembledBodies()
    : DATA.parts.filter(p => p.layer !== 'cut' && partStyle(p)).map(p => [p.v, partMatrix(p)]);
  const span = () => {
    const vp = cameraVp(cssW, cssH);
    let half = 0;
    for (const [v, m] of bodies) {
      const mvp = M4.mul(vp, m);
      for (let i = 0; i < v.length; i += 3) {
        const s = project2D(mvp, [v[i], v[i+1], v[i+2]], cssW, cssH);
        if (s) half = Math.max(half, Math.abs(s[0] - cssW / 2));
      }
    }
    return half * 2;
  };
  for (let k = 0; k < 3; k++) {
    const over = span() / (FIT_WIDTH * cssW);
    if (over <= 1.001) break;
    cam.dist *= over;
  }
}
const WIDE_STAGE = 820; // from here on the panel opens by itself
// The part of the stage that neither the panel nor the bars cover.
function freeArea() {
  const d = document.getElementById('drawer'), cssW = canvas.clientWidth, sheet = cssW <= 560;
  const shown = drawerOpen, open = shown && !(sheet && d.classList.contains('sheet-collapsed'));
  // Everything that stands at the bottom. A sheet that is folded up still shows its handle.
  const bars = [document.getElementById('dock-wrap'), document.getElementById('mob-step-strip'), ...(shown && sheet ? [d] : [])].filter(el => el.offsetHeight);
  const bar = document.getElementById('live-bar'), under = extReplay.on && bar.offsetTop >= 50; // on a phone the badge has its own row
  return {
    open, left: 10, top: under ? bar.offsetTop + bar.offsetHeight + 8 : 56, right: open && !sheet ? d.offsetLeft - 8 : cssW - 10,
    bottom: Math.min(canvas.clientHeight, ...bars.map(el => el.offsetTop)) - 8,
  };
}
// Where the page itself put the camera last, to tell whether somebody moved it since.
let framed = { cam: '', area: '', width: 0 };
const camKey = () => [cam.dist, ...cam.target].map(x => x.toFixed(3)).join();
// What has to stay visible: a study with its arrow, the parts of the tab, and in Try it also where a drawer ends up.
function shownBodies() {
  const st = activeStudy();
  if (st) return [[studyPart(st).v, M4.ident()], [arrowSpan(st), M4.ident()]];
  if (activeTab === 'build') return buildMode === 'bed' ? printParts.map(p => [p.v, bedMatrix(p)]) : assembledBodies();
  if (activeTab === 'try' && extReplay.on) return extBodies();
  const bodies = DATA.parts.filter(p => p.layer !== 'cut' && partStyle(p)).map(p => [p.v, partMatrix(p)]);
  return activeTab === 'try' ? [...bodies, ...sweptBodies()] : bodies;
}
const SWEEP_STEP = 30; // degrees between two poses of a turning part. Up to 45 is fine, less only costs time
// Where the drive takes the parts: both ends of a slide, and a turning part also on the way between them.
function sweptBodies() {
  const rest = M4.translate(0, 0, deskShift), at = (v, p, t) => [v, M4.mul(rest, motionTransform(p.motion, t))];
  return DATA.parts.filter(p => p.layer !== 'cut' && partStyle(p)).flatMap(p => {
    const m = p.motion, turn = Math.abs(m?.degrees || 0);
    const ends = slideLen(m) > 0 ? [at(p.v, p, 0), at(p.v, p, 1)] : [];
    if (!turn && !m?.frames) return ends;
    // After one full turn the poses repeat. A path has its own poses, a turn gets enough of them for its middle and its end.
    const span = Math.min(1, 360 / turn), n = Math.max(2, 2 * Math.ceil(Math.min(turn, 360) / SWEEP_STEP / 2));
    const times = m.frames ? m.frames.map(f => f[0]) : Array.from({ length: n + 1 }, (_, i) => span * i / n);
    // The hull has at most 48 points, so that many poses stay cheap.
    const hull = p.hull.map((x, i) => x + p.com[i % 3]);
    return [...ends, ...times.map(t => at(hull, p, t))];
  });
}
// Moves the model out from under the side panel, the bottom sheet and the bars. Zooms out only, never in.
function frameAroundPanel(only = null) {
  const area = freeArea(), { left, top, right, bottom } = area, cssW = canvas.clientWidth, cssH = canvas.clientHeight;
  framed = { cam: camKey(), area: JSON.stringify(area), width: cssW };
  const slides = DATA.parts.some(p => slideLen(p.motion) > 0), still = activeTab === 'try' && !slides && !only && !area.open;
  if ((still && !hasMech && !robotTree) || right - left < 120 || bottom - top < 60) return;
  // On a wide stage setView() composes the printer and the workbench beside the panel.
  if (activeTab === 'build' && cssW >= WIDE_STAGE) return;
  const bodies = only || shownBodies();
  const box = () => {
    const vp = cameraVp(cssW, cssH);
    let x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    for (const [v, m] of bodies) {
      const mvp = M4.mul(vp, m);
      for (let i = 0; i < v.length; i += 3) {
        const s = project2D(mvp, [v[i], v[i+1], v[i+2]], cssW, cssH);
        if (s) { x0 = Math.min(x0, s[0]); y0 = Math.min(y0, s[1]); x1 = Math.max(x1, s[0]); y1 = Math.max(y1, s[1]); }
      }
    }
    return x1 < x0 ? null : { x0, y0, x1, y1 };
  };
  // Try it has its own view of a model that only turns. It changes when a part would leave the stage.
  if (still) {
    const b = box();
    if (!b || (b.x0 >= left && b.x1 <= right && b.y0 >= top && b.y1 <= bottom)) return;
  }
  for (let k = 0; k < 4; k++) {
    let b = box();
    if (!b) break; // Nothing to look at. The camera stays where setView() put it.
    const over = Math.max((b.y1 - b.y0) / (bottom - top), (b.x1 - b.x0) / (right - left));
    if (over > 1.001) { cam.dist *= over; b = box() || b; }
    const fwd = V3.norm(V3.sub(cam.target, getEye())), rt = V3.norm(V3.cross(fwd, [0,0,1])), up = V3.cross(rt, fwd);
    const unit = 2 * cam.dist * Math.tan(FOV / 2) / cssH;
    const dx = (b.x0 + b.x1) / 2 - (left + right) / 2, dy = (b.y0 + b.y1) / 2 - (top + bottom) / 2;
    cam.target = V3.add(V3.add(cam.target, V3.scale(rt, dx * unit)), V3.scale(up, -dy * unit));
  }
  framed.cam = camKey();
}
// The box around bodies, each given as [vertices, matrix].
function boundsOf(bodies) {
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  for (const [v, m] of bodies) for (let i = 0; i < v.length; i += 3) {
    const at = matPt(m, [v[i], v[i+1], v[i+2]]);
    for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], at[k]); hi[k] = Math.max(hi[k], at[k]); }
  }
  return [lo, hi];
}
const STAYED_MM = 2; // less than this is only the parts settling on the desk
// In Try it the parts may have fallen or slid away. Looks at where they are now, not at where they started.
function resetTryView() {
  const bodies = DATA.parts.filter(p => p.layer !== 'cut' && partStyle(p)).map(p => [p.v, partMatrix(p)]);
  const [lo, hi] = boundsOf(bodies), [lo0, hi0] = boundsOf(bodies.map(([v]) => [v, M4.translate(0, 0, deskShift)]));
  if (![...lo, ...hi].every(Number.isFinite) || [0,1,2].every(k => Math.abs(lo[k] - lo0[k]) < STAYED_MM && Math.abs(hi[k] - hi0[k]) < STAYED_MM)) return setView('iso');
  const size = Math.max(radius, V3.len(V3.sub(hi, lo)) * 0.62); // as `radius` is made from the model
  setView('iso', V3.scale(V3.add(lo, hi), 0.5), size * 2.55);
  frameAroundPanel(tryIsMech() ? [...bodies, ...sweptBodies()] : bodies);
}
// Runs in every frame: after setView(), and when the panel or the stage changed its size.
// A camera that somebody moved only follows when `asked`.
function followPanel(asked = false) {
  if (cam.goal || document.getElementById('note-pop').classList.contains('open')) return;
  const fresh = !framed.area, untouched = framed.cam === camKey();
  // The numbers in the bar of Try it change its height all the time, so only another width counts there.
  if (activeTab === 'try' && !asked && !fresh && framed.width === canvas.clientWidth) return;
  const area = freeArea();
  if (JSON.stringify(area) === framed.area || !(untouched || (asked && area.open))) return;
  if (untouched && !fresh) setView(null);
  frameAroundPanel();
}
function flyTo(pt, dist) {
  // The point goes to the middle of what is visible, not under the sheet.
  const { left, top, right, bottom } = freeArea(), unit = 2 * dist * Math.tan(FOV / 2) / canvas.clientHeight;
  const fwd = V3.norm(V3.sub(cam.target, getEye())), rt = V3.norm(V3.cross(fwd, [0,0,1])), up = V3.cross(rt, fwd);
  const dx = (left + right - canvas.clientWidth) / 2 * unit, dy = (top + bottom - canvas.clientHeight) / 2 * unit;
  cam.goal = { target: V3.add(V3.add(pt, V3.scale(rt, -dx)), V3.scale(up, dy)), dist, t0: performance.now() };
}
// Travels from an earlier place to where the camera is now.
function glideFrom({ target, dist }) {
  if (REDUCED.matches) return;
  cam.goal = { target: cam.target, dist: cam.dist, t0: performance.now() };
  Object.assign(cam, { target: [...target], dist });
}

function pointerRay(e) {
  const r = canvas.getBoundingClientRect();
  const nx = ((e.clientX-r.left)/r.width)*2-1, ny = 1-((e.clientY-r.top)/r.height)*2;
  const eye = getEye(), fwd = V3.norm(V3.sub(cam.target, eye));
  const right = V3.norm(V3.cross(fwd, [0,0,1])), up = V3.cross(right, fwd);
  const tanH = Math.tan(FOV / 2);
  return { ro: eye, rd: V3.norm(V3.add(V3.add(fwd, V3.scale(right, nx*tanH*(r.width/Math.max(r.height,1)))), V3.scale(up, ny*tanH))), fwd };
}
function rayTri(ro, rd, a, b, c) {
  const e1=V3.sub(b,a), e2=V3.sub(c,a), p=V3.cross(rd,e2), det=V3.dot(e1,p);
  if (Math.abs(det)<1e-7) return null;
  const id=1/det, tv=V3.sub(ro,a), u=V3.dot(tv,p)*id; if(u<0||u>1)return null;
  const q=V3.cross(tv,e1), v=V3.dot(rd,q)*id; if(v<0||u+v>1)return null;
  const t=V3.dot(e2,q)*id; return t>0.5?t:null;
}

function partMatrix(p) {
  if (activeTab === 'try' && extReplay.on) return extMatrix(p);
  if (activeTab === 'build') {
    if (buildMode === 'bed') return bedMatrix(p);
    const away = assemblyRole(p) === 'active' ? 1 - moveIn() : 0, from = p.explode || [0,0,0];
    return M4.translate(from[0]*away, from[1]*away, from[2]*away);
  }
  if (activeTab === 'try' || (activeTab === 'circuit' && mj.on)) {
    if (mj.on) {
      const pose = mj.state.poses[p.id];
      return pose ? M4.fromPose(pose.origin, pose.quat) : M4.translate(0, 0, mj.info.zShiftMm || 0);
    }
    if (robotTree) return M4.mul(M4.translate(0, 0, deskShift), robotMatrix(p));
    if (hasMech) return M4.mul(M4.translate(0, 0, deskShift), motionTransform(p.motion, mech.t));
    return sim.body && looseParts.includes(p) ? M4.fromPose(sim.body.origin, sim.body.quat) : M4.translate(0, 0, deskShift);
  }
  // Editor / Firmware / Circuit / PCB
  const ex = p.explode || [0,0,0];
  let m = M4.mul(M4.translate(ex[0]*explodeAmt, ex[1]*explodeAmt, ex[2]*explodeAmt), robotTree ? robotMatrix(p) : motionTransform(p.motion, mech.t));
  if (typeof fwLive !== 'undefined' && fwLive.pressedBtns[p.id]) {
    m = M4.mul(M4.translate(0, 0, -0.85), m);
  }
  return m;
}

// A strength tab shows nothing but its own mesh, so nothing else can be meant. The ray meets the mesh as it is drawn,
// bent, and the place is given on the part as it was designed.
function pickStudy(st, { ro, rd, fwd }) {
  const model = getStressGpu(st);
  if (!model) return null;
  const { rest, bent } = model, corner = (list, i, j) => [list[i + j * 3], list[i + j * 3 + 1], list[i + j * 3 + 2]];
  let best = null;
  for (let i = 0; i < bent.length; i += 9) {
    const [a, b, c] = [0, 1, 2].map(j => corner(bent, i, j)), t = rayTri(ro, rd, a, b, c);
    if (t === null || (best && t >= best.t)) continue;
    const hitWorld = V3.add(ro, V3.scale(rd, t));
    if (section.on && V3.dot(section.normal, hitWorld) > section.d) continue;
    const e1 = V3.sub(b, a), e2 = V3.sub(c, a), n = V3.cross(e1, e2), nn = V3.dot(n, n), w = V3.sub(hitWorld, a);
    const v = V3.dot(V3.cross(w, e2), n) / nn, u = V3.dot(V3.cross(e1, w), n) / nn, share = [1 - v - u, v, u];
    best = { tri: i / 3, t, hitWorld, hitCad: share.reduce((sum, x, j) => V3.add(sum, V3.scale(corner(rest, i, j), x)), [0, 0, 0]) };
  }
  if (!best) return null;
  const part = DATA.parts.find(p => p.id === st.partId) || { id: st.partId, label: st.partLabel || st.partId };
  return { part, ...best, depth: V3.dot(V3.sub(best.hitWorld, ro), fwd) };
}
function pickSurface(e, onlyMoving = false) {
  const st = activeStudy();
  if (st) return onlyMoving ? null : pickStudy(st, pointerRay(e));
  if (!KERNEL_UP) return null;
  const { ro, rd, fwd } = pointerRay(e), shown = DATA.parts.map(p => Boolean(partStyle(p)) && (!onlyMoving || canGrab(p)));
  const hit = T3Kernel.bvhPick(ro, rd, DATA.parts.flatMap(p => [...partMatrix(p)]), shown, clipHeight());
  return hit && { ...hit, depth: V3.dot(V3.sub(hit.hitWorld, ro), fwd) };
}
// Search trees make a pick a hundred times faster. One part per idle moment, so that no frame waits for them.
const whenIdle = window.requestIdleCallback || (f => setTimeout(f, 30));
function growTrees() { if (T3Kernel.bvhBuild() > 0) whenIdle(growTrees); }
if (KERNEL_UP) T3Kernel.ready.then(() => { packParts(); whenIdle(growTrees); }); // after hand.js, which opens the scene in the same way
function rayPlanePt(ro, rd, o, n) {
  const d = V3.dot(rd, n); if (Math.abs(d)<1e-4) return null;
  const s = V3.dot(V3.sub(o, ro), n) / d; return s > 0 ? V3.add(ro, V3.scale(rd, s)) : null;
}
// How far along a line through `o` the pointer is, or null when one looks along the line.
function alongLine(ro, rd, o, dir) {
  const w = V3.sub(o, ro), b = V3.dot(dir, rd), across = 1 - b * b;
  return across < 0.02 ? null : (b * V3.dot(rd, w) - V3.dot(dir, w)) / across;
}
function angleInPlane(pt, pv, ax) {
  const n=V3.norm(ax), ref=Math.abs(n[2])<0.9?[0,0,1]:[1,0,0], u=V3.norm(V3.cross(ref,n)), v=V3.cross(n,u), d=V3.sub(pt,pv);
  return Math.atan2(V3.dot(d,v), V3.dot(d,u));
}

function showToast(msg, ms = 2600) {
  const el = document.getElementById('toast');
  el.textContent = msg; el.style.display = 'block';
  clearTimeout(showToast._t);
  showToast._t = setTimeout(() => { el.style.display = 'none'; }, ms);
}

// Pin-to-Edit popover & Freehand Sketch Stroke (P1.10)
let pendingNote = null;
let sketchPts = [];
function paintSketchSvg() {
  const svg = document.getElementById('sketch-svg');
  if (!svg) return;
  if (sketchPts.length < 2) { svg.innerHTML = ''; return; }
  const d = sketchPts.map((p, i) => `${i === 0 ? 'M' : 'L'}${p[0].toFixed(1)},${p[1].toFixed(1)}`).join(' ');
  svg.innerHTML = `<path d="${d}" fill="none" stroke="#3b82f6" stroke-width="3.2" stroke-linecap="round" stroke-linejoin="round" opacity="0.92"/>`;
}
function clearSketch() { sketchPts = []; paintSketchSvg(); }
function setAnnotateMode(on) {
  editorTool = on ? 'change' : 'select';
  measurePts = [];
  canvas.classList.toggle('crosshair', on);
  document.getElementById('annotate-bar')?.classList.toggle('open', on);
  if (!on) clearSketch();
}
document.getElementById('btn-ann-done')?.addEventListener('click', () => { setAnnotateMode(false); renderDock(); });
// The text that was put on the clipboard last, on a page without a server.
let copiedNote = null;
const NARROW_NOTE = 480; // px of stage width up to which the note opens above or below the point
const NOTE_GAP = 18; // px, leaves the pin of 22 px and the fingertip free
function openNotePop(e, hit, stroke = null) {
  const rect = canvas.getBoundingClientRect(), pop = document.getElementById('note-pop'), input = document.getElementById('np-input');
  const wasOpen = pop.classList.contains('open'), draft = wasOpen && pendingNote && input.value.trim();
  pendingNote = {
    // A stroke beside the model belongs to the part that the open draft is about.
    ...(!hit && draft ? { part: pendingNote.part, label: pendingNote.label, point: pendingNote.point } : {
      part: hit ? hit.part.id : null,
      label: hit ? hit.part.label : (stroke ? T('画面のスケッチ', 'Viewport sketch') : T('モデル', 'Model')),
      point: hit ? hit.hitCad.map(x => Number(x.toFixed(1))) : center.map(x => Number(x.toFixed(1))),
    }),
    ...(stroke && stroke.length > 1 ? {
      kind: 'sketch',
      stroke: stroke.map(p => [Number((p[0] / Math.max(rect.width, 1)).toFixed(3)), Number((p[1] / Math.max(rect.height, 1)).toFixed(3))]),
      camera: { yaw: Number(cam.yaw.toFixed(3)), pitch: Number(cam.pitch.toFixed(3)), dist: Number(cam.dist.toFixed(1)) },
    } : {}),
  };
  document.getElementById('np-loc').textContent = stroke
    ? T(`${pendingNote.label} · スケッチ`, `${pendingNote.label} · sketch (${stroke.length} pts)`)
    : `${pendingNote.label} · (${pendingNote.point.join(', ')}) mm`;
  dropCopied();
  showPin(null);
  pop.classList.add('open');
  const x = e.clientX - rect.left, y = e.clientY - rect.top, w = pop.offsetWidth, h = pop.offsetHeight;
  if (rect.width <= NARROW_NOTE) {
    // Beside the point there is no room. Above comes first, because the keyboard of a phone covers the lower half.
    const above = y - NOTE_GAP - h, below = y + NOTE_GAP, fits = above >= 12 || y > rect.height / 2;
    pop.style.left = Math.max(8, Math.min(rect.width - w - 8, x - w / 2)) + 'px';
    pop.style.top = (fits ? Math.max(12, above) : below) + 'px';
  } else {
    pop.style.left = Math.max(8, Math.min(rect.width - w - 15, x + 12)) + 'px';
    pop.style.top = Math.max(12, Math.min(rect.height - h - 12, y - 16)) + 'px';
  }
  input.focus();
}
// What was copied already is finished. Anything else that was written stays a draft.
function dropCopied() {
  const input = document.getElementById('np-input');
  if (copiedNote && input.value.startsWith(copiedNote.head)) input.value = input.value === copiedNote.text ? '' : input.value.slice(copiedNote.head.length);
  copiedNote = null;
}
// The text stays for the next time. Only `discardNote` throws it away.
function closeNotePop() {
  dropCopied();
  document.getElementById('note-pop').classList.remove('open');
  pendingNote = null;
  clearSketch();
}
function discardNote() {
  closeNotePop();
  document.getElementById('np-input').value = '';
}
// For the page that follows this one: the text, and the open note with its place.
function noteDraft() {
  const pop = document.getElementById('note-pop'), text = document.getElementById('np-input').value;
  if (!text.trim()) return null;
  const open = pop.classList.contains('open') && { note: pendingNote, place: document.getElementById('np-loc').textContent, left: pop.style.left, top: pop.style.top };
  return { text, tab: activeTab, open };
}
function restoreNoteDraft({ text, tab, open }) {
  const pop = document.getElementById('note-pop'), input = document.getElementById('np-input');
  input.value = text;
  if (!open || tab !== activeTab) return;
  pendingNote = open.note;
  document.getElementById('np-loc').textContent = open.place;
  pop.style.left = open.left; pop.style.top = open.top;
  pop.classList.add('open');
  input.focus();
}
document.getElementById('np-cancel').addEventListener('click', discardNote);
document.getElementById('np-input').addEventListener('keydown', e => {
  // Enter and Escape also confirm and cancel the conversion of a Japanese input method. 229 is what Safari reports then.
  if (e.isComposing || e.keyCode === 229) return;
  if (e.key === 'Enter' && !e.shiftKey) { e.preventDefault(); sendNote(); }
  if (e.key === 'Escape') { e.stopPropagation(); closeNotePop(); }
});
document.getElementById('np-send').addEventListener('click', sendNote);

// Numbered pins of the notes that were saved in this visit. They outlive a new version, because the answer often comes with it.
const keptPins = recall('open3dbuilds-pins', null);
const pins = { list: (keptPins?.list || []).map(p => ({ ...p, from: p.from || keptPins.version })), last: keptPins?.last || 0, savedAt: 0, status: null, open: null };
const isOldPin = p => Boolean(p.from) && p.from !== DATA.version;
const nextPinNumber = () => Math.max(pins.last, pins.list.at(-1)?.n || 0) + 1;
function setPins(list) {
  pins.list = list;
  // Hidden pins keep their numbers, so that "pin 1" never means two notes.
  pins.last = nextPinNumber() - 1;
  remember('open3dbuilds-pins', { version: DATA.version, list, last: pins.last });
  paintPins();
}
function pinStateText() {
  const s = pins.status;
  if (pins.list.some(p => p.reply)) return T('。AI が返信しました。ピンをタップ', ' · AI replied, click a pin to read it');
  if (s?.unreadNotes === 0) return T('。AI がメモを読みました', ' · AI has read your notes');
  if (s?.listening) return T('。AI が待っています', ' · AI listening');
  return T('。チャットで「メモを読んで」と伝えてください', ' — ask your AI to apply notes');
}
// On the print bed the parts lie somewhere else, so a pin would point at the printer.
const onPrintBed = () => activeTab === 'build' && buildMode === 'bed';
const paintPinPill = () => { document.getElementById('pin-pill').hidden = !pins.list.length || onPrintBed(); };
function paintPins() {
  const n = pins.list.length, box = document.getElementById('pins');
  paintPinPill();
  setText('pin-text', `${n > 1 ? T(`${n} 件ピン済み`, `${n} pinned`) : T('ピン済み', 'Pinned')}${pinStateText()}`);
  const name = p => T(`ピン ${p.n}`, `Pin ${p.n}`) + (p.reply ? T('、返信あり', ', replied') : '') + (isOldPin(p) ? T(`、${p.from} のメモ`, `, note on ${p.from}`) : '');
  const html = pins.list.map(p => `<button type="button" class="callout pin ${p.reply ? 'replied' : ''} ${isOldPin(p) ? 'old' : ''}" style="display:none" data-pin="${p.n}" title="${esc(p.reply || p.text || '')}" aria-label="${esc(name(p))}">${p.n}${p.reply ? ' ✓' : ''}</button>`).join('');
  // Only when something changed: a new button would lose the focus and a click that has begun.
  if (box.dataset.html !== html) { box.dataset.html = html; box.innerHTML = html; }
  showPin(pins.open);
}
function showPin(n) {
  const pin = pins.list.find(p => p.n === n), box = document.getElementById('pin-pop');
  pins.open = pin ? n : null;
  box.hidden = !pin;
  if (!pin) return;
  const reply = pin.reply || T('まだ返信はありません', 'No reply yet');
  const html = `<b>${T('ピン', 'Pin')} ${n}${pin.label ? ` · ${esc(pin.label)}` : ''}${isOldPin(pin) ? ` · ${esc(pin.from)}` : ''}</b>${esc(pin.text || '')}<div class="pp-reply ${pin.reply ? '' : 'none'}">${pin.reply ? '<b>AI</b>' : ''}${esc(reply)}</div>`;
  if (box.dataset.html !== html) { box.dataset.html = html; box.innerHTML = html; }
}
// Answers of the agent. They name the notes by the ids that `/note` gave them.
function takeReplies(replies) {
  const answered = [];
  const list = pins.list.map(p => {
    const found = p.id && replies.filter(r => Array.isArray(r?.ids) && r.ids.includes(p.id)).at(-1);
    const reply = found && (String(found.text || '').trim() || T('対応しました', 'Done'));
    if (!reply || reply === p.reply) return p;
    answered.push(p.n);
    return { ...p, reply };
  });
  if (!answered.length) return;
  setPins(list);
  showToast(T(`AI がピン ${answered.join('、')} に返信しました`, `AI replied to pin ${answered.join(', ')}`));
}
// Follows the model in every frame.
function placePins(vp, st, cssW, cssH) {
  const els = document.getElementById('pins').children, pop = document.getElementById('pin-pop');
  const onBed = onPrintBed();
  pins.list.forEach((pin, i) => {
    const p = DATA.parts.find(q => q.id === pin.part), el = els[i];
    // A strength tab shows one part only.
    const away = onBed || (st ? pin.part && pin.part !== st.partId : p && !partStyle(p));
    const at = away ? null : project2D(vp, p && !st ? matPt(partMatrix(p), pin.point) : pin.point, cssW, cssH);
    el.style.display = at ? '' : 'none';
    if (!at) { if (pin.n === pins.open) showPin(null); return; }
    el.style.left = at[0] + 'px'; el.style.top = at[1] + 'px';
    if (pin.n !== pins.open) return;
    pop.style.left = Math.max(8, Math.min(cssW - pop.offsetWidth - 8, at[0] - pop.offsetWidth / 2)) + 'px';
    pop.style.top = Math.max(8, Math.min(cssH - pop.offsetHeight - 8, at[1] + 8)) + 'px';
  });
}
document.getElementById('pins').addEventListener('click', e => {
  const n = Number(e.target.closest('[data-pin]')?.dataset.pin);
  if (n) showPin(pins.open === n ? null : n);
});
document.getElementById('pin-clear').addEventListener('click', () => setPins([]));

let sendingNote = false;
async function sendNote() {
  const text = document.getElementById('np-input').value.trim();
  if (!text || !pendingNote || sendingNote) return;
  if (!DATA.liveServer) return copyNote(text);
  const note = pendingNote, pin = nextPinNumber();
  sendingNote = true;
  try {
    const res = await fetch('/note', { method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify({...note, text, pin}) });
    if (!res.ok) throw new Error('HTTP ' + res.status);
    const answer = await res.json().catch(() => null);
    discardNote();
    showToast(T(`保存しました: ${note.label}`, `Note saved: ${note.label}`));
    pins.savedAt = performance.now(); pins.status = null;
    setPins([...pins.list, { n: pin, id: answer?.id || null, part: note.part, label: note.label, point: note.point, text }]);
    setAnnotateMode(false);
    renderDock();
  } catch { showToast(T('送れませんでした。下書きは残っています', 'Failed to send note — draft kept')); }
  finally { sendingNote = false; }
}
// Without a server nobody receives the note, so it becomes a text for the chat and stays on the screen.
async function copyNote(text) {
  const input = document.getElementById('np-input');
  const place = `${pendingNote.label} / ${pendingNote.point.join(', ')} mm`, head = T(`修正依頼（${place}）: `, `Edit note (${place}): `);
  input.value = text.startsWith(head) ? text : head + text;
  copiedNote = { head, text: input.value };
  input.focus(); input.select();
  let copied = false;
  // First, because Safari allows it only directly within the key press or click.
  try { copied = document.execCommand('copy'); } catch { /* The other way may still work. */ }
  if (!copied) try { await navigator.clipboard.writeText(copiedNote.text); copied = true; } catch { /* An embedded page may refuse both. */ }
  document.getElementById('np-loc').textContent = copied ? T('コピー済み · チャットに貼ってください', 'Copied · paste it into the chat') : T('まだ送られていません · コピーしてチャットへ', 'Not sent yet · copy it into the chat');
  showToast(copied ? T('コピーしました。チャットに貼ってください', 'Copied! Paste into chat to ask your AI')
    : T('まだ送られていません。この文をコピーしてチャットに貼ってください', 'Not sent yet. Copy this text and paste it into the chat'));
}

// Handles -----------------------------------------------------------------------------------
// Whatever a press on the 3D view can take hold of. The first one whose `take` answers keeps the pointer until it is let go.
//   take(e) -> g     the state of this drag, or nothing
//   move(e, g), end(e, g)
//   cancel(g)        a second finger came down (default: end)
//   press(g)         where it matters, comes after `take`; a finger may still become a pinch until then
//   on               the engine that holds g in its `grab`; it lets go by itself when it clears that
const pointers = new Map();
let held = null, pinch = null, tryHintDismissed = false;
// 80-150 ms: shorter lets slow pinches through, longer makes a held button feel late.
const PINCH_WAIT_MS = 120, PINCH_SLOP_PX = 6;
const left = e => e.button === 0;
const canPull = e => activeTab === 'try' && !tryRotateMode && !e.shiftKey && left(e);
const maxDistance = beds => Math.max(radius * 12, activeTab === 'build' ? bedSpan * beds : 0);
function zoomTo(dist, beds) {
  cam.goal = null;
  cam.dist = Math.max(subject().radius * 0.35, Math.min(maxDistance(beds), dist));
  stayAboveDesk();
}
function panBy(dx, dy) {
  const s = cam.dist * 0.002, before = cam.target[2];
  cam.target[0] += Math.sin(cam.yaw) * dx * s;
  cam.target[1] -= Math.cos(cam.yaw) * dx * s;
  cam.target[2] += dy * s;
  stayAboveDesk(before);
}
function orbitBy(dx, dy) {
  cam.yaw -= dx * 0.008;
  cam.pitch = Math.max(-1.5, Math.min(1.5, cam.pitch + dy * 0.008));
  stayAboveDesk();
}
// A tap or a stroke becomes a note.
const noteHandle = {
  take(e) {
    if (editorTool !== 'change' || !left(e)) return;
    // Otherwise a touch is followed by a mousedown that takes the focus from the note, and no keyboard opens.
    e.preventDefault();
    const r = canvas.getBoundingClientRect();
    sketchPts = [[e.clientX - r.left, e.clientY - r.top]];
    paintSketchSvg();
    return { hit: pickSurface(e), drawn: false };
  },
  move(e, g) {
    const r = canvas.getBoundingClientRect(), pt = [e.clientX - r.left, e.clientY - r.top], gap = p => Math.hypot(pt[0] - p[0], pt[1] - p[1]);
    if (gap(sketchPts[0]) > 6) g.drawn = true;
    if (g.drawn && sketchPts.length < 220 && gap(sketchPts.at(-1)) > 3) { sketchPts.push(pt); paintSketchSvg(); }
  },
  end(e, g) {
    const stroke = g.drawn && sketchPts.length > 2 ? [...sketchPts] : null;
    if (!stroke) clearSketch();
    if (stroke || g.hit) openNotePop(e, g.hit, stroke);
  },
  cancel: clearSketch,
};
const measureHandle = {
  take(e) {
    const hit = isModelTab() && editorTool === 'measure' && left(e) && pickSurface(e);
    if (!hit) return;
    if (measurePts.length >= 2) measurePts = [];
    measurePts.push(hit.hitWorld);
    if (measurePts.length === 2) showToast(`Distance: ${V3.len(V3.sub(measurePts[1], measurePts[0])).toFixed(2)} mm`);
    renderDock();
    return {};
  },
};
// The touchscreen and the buttons of the 3D gadget drive the running firmware.
const screenPoint = hit => {
  if (!screenQuad || hit?.part.id !== screenPart?.id) return null;
  const at = (x, a, b, n) => Math.max(0, Math.min(n, Math.round((x - a) / Math.max(b - a, 1e-3) * n)));
  return { x: at(hit.hitCad[0], screenQuad.ax, screenQuad.bx, 239), y: 159 - at(hit.hitCad[1], screenQuad.ay, screenQuad.by, 159) };
};
const touchScreen = (at, down, checkElectrical = true) => {
  Object.assign(fwLive, { touchX: at.x, touchY: at.y, touchDown: Boolean(down) });
  stepFirmwareLive({ touch: { ...at, down }, checkElectrical });
};
const pressButton = (id, down) => { fwLive.pressedBtns[id] = down; stepFirmwareLive({ buttons: { [id]: down }, checkElectrical: true }); };
const gadgetHandle = {
  take(e) {
    if (!(activeTab === 'firmware' || (activeTab === 'try' && tools.fwCompiled && !tryRotateMode)) || editorTool !== 'select' || e.shiftKey || !left(e)) return;
    const hit = pickSurface(e), at = screenPoint(hit);
    return at ? { at } : /^btn_/i.test(hit?.part.id) ? { id: hit.part.id } : null;
  },
  press(g) { if (g.at) touchScreen(g.at, 1); else { playClick(); pressButton(g.id, 1); } },
  move(e, g) {
    const at = g.at && screenPoint(pickSurface(e));
    if (at) touchScreen(g.at = at, 1, false);
  },
  end(e, g) { if (g.at) touchScreen(g.at, 0); else pressButton(g.id, 0); },
};
// Live MuJoCo: the engine pulls the part towards the pointer.
const partHandle = {
  on: mj,
  take(e) {
    const hit = canPull(e) && mj.on && pickSurface(e, true);
    if (!hit) return;
    const turning = mj.state.mode === 'mechanism' && hit.part.motion?.degrees;
    sendCmd({ cmd: 'grab_start', part: hit.part.id, world_mm: hit.hitWorld });
    clearInterval(mj.grabTimer);
    mj.grabTimer = setInterval(() => { if (mj.grab) sendCmd({ cmd: 'grab_move', target_mm: mj.grab.target }); }, GRAB_REPEAT_MS);
    return { part: hit.part, hit, depth: hit.depth, start: [...hit.hitWorld], axis: turning ? V3.norm(hit.part.motion.axis || [0,0,1]) : null, target: [...hit.hitWorld] };
  },
  move(e, g) { g.target = grabTarget(e, g); sendCmd({ cmd: 'grab_move', target_mm: g.target }); },
  end() { sendCmd({ cmd: 'grab_end' }); dropGrab(); },
};
// Offline mechanism: the pointer turns or slides the drive itself. t: 0 to 1 along its way.
const driveHandle = {
  on: mech,
  take(e) {
    const hit = canPull(e) && !mj.on && hasMech && pickSurface(e, true), m = hit?.part?.motion;
    if (!m?.degrees && !slideLen(m)) return;
    mech.auto = false; mech.vel = 0;
    const g = { part: hit.part, hit, lastTime: performance.now(), smoothVel: 0 };
    if (!m.degrees) return { ...g, slide: V3.norm(m.slide), length: slideLen(m), from: mech.t };
    const axis = V3.norm(m.axis || [0,0,1]), pv = V3.add(m.pivot || [0,0,0], [0, 0, deskShift]);
    const planeOrig = V3.add(pv, V3.scale(axis, V3.dot(V3.sub(hit.hitWorld, pv), axis)));
    return { ...g, degrees: m.degrees, axis, planeOrig, angle: angleInPlane(hit.hitWorld, planeOrig, axis) };
  },
  move(e, g) {
    const { ro, rd } = pointerRay(e), wrap = t => DATA.driver.loop ? ((t % 1) + 1) % 1 : Math.max(0, Math.min(1, t));
    let step;
    if (g.slide) {
      const along = alongLine(ro, rd, g.hit.hitWorld, g.slide);
      if (along === null) return;
      step = wrap(g.from + along / g.length) - mech.t;
    } else {
      const pt = rayPlanePt(ro, rd, g.planeOrig, g.axis);
      if (!pt) return;
      const angle = angleInPlane(pt, g.planeOrig, g.axis), turned = angle - g.angle;
      g.angle = angle;
      step = Math.atan2(Math.sin(turned), Math.cos(turned)) * 180 / Math.PI / g.degrees;
    }
    const now = performance.now();
    g.smoothVel = g.smoothVel * 0.55 + step / Math.max(0.008, (now - g.lastTime) / 1000) * 0.45;
    g.lastTime = now;
    tick(mech.t = wrap(mech.t + step), true);
  },
  end(e, g) { mech.vel = Math.max(-4.5, Math.min(4.5, g.smoothVel)); },
  cancel() {},
};
// Offline loose parts: a spring between the part and the pointer.
const bodyHandle = {
  on: sim,
  take(e) {
    const hit = canPull(e) && !mj.on && !hasMech && pickSurface(e, true);
    return hit && { hit, localPt: V3.sub(hit.hitCad, sim.body.com), target: [...hit.hitWorld], depth: hit.depth, forceN: 0 };
  },
  move(e, g) {
    const { ro, rd, fwd } = pointerRay(e);
    g.target = V3.add(ro, V3.scale(rd, g.depth / Math.max(0.15, V3.dot(rd, fwd))));
    g.target[2] = Math.max(1.0, g.target[2]);
  },
  end() {},
};
const viewHandle = {
  take: e => ({ x: e.clientX, y: e.clientY, pan: e.shiftKey || e.button === 2, moved: false }),
  move(e, g) {
    const dx = e.clientX - g.x, dy = e.clientY - g.y;
    if (Math.abs(dx) + Math.abs(dy) > 2) g.moved = true;
    g.x = e.clientX; g.y = e.clientY;
    if (g.pan) panBy(dx, dy); else orbitBy(dx, dy);
  },
  end(e, g) {
    const hit = !g.moved && activeTab === 'editor' && editorTool === 'select' && pickSurface(e);
    if (hit) lightPart(hit.part.id, true);
    else if (hit === null) lightPart(null);
  },
  cancel() {},
};
const HANDLES = [noteHandle, measureHandle, forceArrow, gadgetHandle, partHandle, driveHandle, bodyHandle, viewHandle];

const alive = () => !held.h.on || held.h.on.grab === held.g;
function press() {
  clearTimeout(held?.timer);
  if (held?.waits) { held.waits = false; held.h.press(held.g); }
}
function letGo(e, how) {
  if (!held) return;
  const { h, g, waits } = held, was = alive();
  clearTimeout(held.timer);
  held = null;
  if (waits || !was) return;
  if (h.on) { h.on.grab = null; canvas.classList.remove('grabbing-part'); }
  if (how === 'cancel' && h.cancel) h.cancel(g); else h.end?.(e, g);
}
function fingers() {
  const [a, b] = [...pointers.values()];
  return { dist: Math.max(1, Math.hypot(b.x - a.x, b.y - a.y)), mid: [(a.x + b.x) / 2, (a.y + b.y) / 2] };
}
canvas.addEventListener('pointerdown', e => {
  canvas.setPointerCapture(e.pointerId);
  cam.goal = null;
  closeMenus();
  showPin(null);
  pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
  if (pointers.size === 2) { letGo(e, 'cancel'); pinch = fingers(); }
  if (pointers.size > 1) return;
  for (const h of HANDLES) {
    const g = h.take(e);
    if (!g) continue;
    held = { h, g, x: e.clientX, y: e.clientY, waits: Boolean(h.press) };
    if (h.on) { h.on.grab = g; tryHintDismissed = true; canvas.classList.add('grabbing-part'); }
    if (e.pointerType === 'touch') held.timer = setTimeout(press, PINCH_WAIT_MS); else press();
    return;
  }
});
canvas.addEventListener('pointermove', e => {
  if (pointers.has(e.pointerId)) pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
  if (pinch && pointers.size >= 2) {
    const now = fingers();
    zoomTo(cam.dist * (pinch.dist / now.dist), 3.2);
    panBy(now.mid[0] - pinch.mid[0], now.mid[1] - pinch.mid[1]);
    pinch = now;
  } else if (held && alive()) {
    if (held.waits && Math.hypot(e.clientX - held.x, e.clientY - held.y) <= PINCH_SLOP_PX) return;
    press();
    held.h.move?.(e, held.g);
  } else if (activeTab === 'try' && !tryRotateMode) {
    mech.hover = pickSurface(e, true);
    mech.hoverId = mech.hover ? mech.hover.part.id : null;
    canvas.classList.toggle('hover-part', Boolean(mech.hover));
  } else { endHover(); if (e.pointerType !== 'touch') hoverArrow(e); }
});
function endHover() {
  mech.hoverId = null; mech.hover = null;
  canvas.classList.remove('hover-part');
  hoverArrow(null);
}
canvas.addEventListener('pointerleave', endHover);
function endPointer(e) {
  pointers.delete(e.pointerId);
  endHover();
  if (e.type === 'pointerup') press();
  letGo(e, 'end');
  if (pointers.size < 2) pinch = null;
}
canvas.addEventListener('pointerup', endPointer);
canvas.addEventListener('pointercancel', endPointer);
canvas.addEventListener('wheel', e => { e.preventDefault(); zoomTo(cam.dist * Math.exp(e.deltaY * 0.0012), 3); }, { passive: false });

// Letters of every language stay. File systems allow 255 bytes for a name, and one character may take four.
const STEM_CHARS = 60;
function fileStem(title) {
  const clean = (title || '').normalize('NFC').replace(/[^\p{L}\p{M}\p{N}_-]+/gu, '-');
  return [...clean].slice(0, STEM_CHARS).join('').replace(/^-+|-+$/g, '') || 't3-build';
}

