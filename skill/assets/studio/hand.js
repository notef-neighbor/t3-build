// What the hand of Try it does: it turns the crank, holds what the pointer grabs, shows where the pointer could grab,
// and closes its fingers on what is there. The others: hand_draw.js (looks), hand_plan.js and hand_space.js (way).
const HAND_MS = { reach: 520, grab: 200, leave: 340, flick: 420 };
let handOn = true;
// key: what the hand is about; plan: how it holds that; at, turn, side, gap, curl: where it is; close: how much of the way to
// the touch its fingers have gone, and hold: from where they feel for it; from: where this move began; pose: what gets drawn.
const handState = { alpha: 0, key: null, plan: null, at: null, turn: null, side: 1, gap: 0, curl: 0, close: 0, hold: null, from: null, t0: 0, ms: 1, leaving: null, elbow: null, pose: null };
// Without the kernel there is no hand. T3Kernel.ready has told the visitor why.
let handUp = false;
(globalThis.T3Kernel ? T3Kernel.ready : Promise.resolve(false)).then(ok => { if (ok) { openRoom(); openHand(); handUp = true; } });

// CAD coordinates of the resting model to the world. A free assembly is carried by the grabbed part itself.
function handBase(part) {
  if (!tryIsMech()) return partMatrix(part);
  const still = DATA.parts.find(p => !p.layer && isStill(p.motion) && (!mj.on || mj.state.poses[p.id]));
  return still ? partMatrix(still) : M4.translate(0, 0, mj.on ? mj.info.zShiftMm || 0 : deskShift);
}
const rotOf = m => p => [m[0]*p[0]+m[4]*p[1]+m[8]*p[2], m[1]*p[0]+m[5]*p[1]+m[9]*p[2], m[2]*p[0]+m[6]*p[1]+m[10]*p[2]];
function hitNormal(hit) {
  const { v, f } = hit.part, p = [0, 1, 2].map(k => { const i = f[hit.tri + k] * 3; return [v[i], v[i+1], v[i+2]]; });
  return V3.norm(V3.cross(V3.sub(p[1], p[0]), V3.sub(p[2], p[0])));
}

function desiredHandTarget() {
  if (!handOn) return null;
  const held = mj.grab || mech.grab || sim.grab;
  if (held) return { key: held, hit: held.hit, part: held.hit.part, lift: 0, alpha: 1, ms: HAND_MS.grab };
  const flicked = performance.now() - mech.flickAt < HAND_MS.flick, driven = mj.on ? mj.state.driving : mech.auto;
  if (tryIsMech() && (flicked || driven) && crankPart()) return { key: 'crank', part: crankPart().part, lift: 0, alpha: 1, ms: flicked ? HAND_MS.grab : HAND_MS.reach };
  if (mech.hover) return { key: 'hover', hit: mech.hover, part: mech.hover.part, lift: 15, alpha: 0.5, ms: HAND_MS.reach };
  return null;
}

function rigidInverse(m) {
  const [x, y, z] = invRigidPt(m, [0, 0, 0]);
  return new Float32Array([m[0],m[4],m[8],0, m[1],m[5],m[9],0, m[2],m[6],m[10],0, x,y,z,1]);
}
// Where a direction of the hand points. A left hand is mirrored in x.
const turned = (turn, side, p) => V3.add(V3.add(V3.scale(turn[0], p[0] * side), V3.scale(turn[1], p[1])), V3.scale(turn[2], p[2]));

// The best way to hold a target. The way to the crank stays the same as long as camera and pose do, so it is kept.
const KEPT_WAYS = 24; // views and poses whose way is kept (8 to 100 is fine)
const keptWays = new Map();
function gripView({ part, hit }, base) {
  const eye = invRigidPt(base, getEye()), look = invRigidDir(base, V3.norm(V3.sub(getEye(), cam.target))), up = invRigidDir(base, [0, 0, 1]);
  const view = { eye, look, up, ground: V3.dot(invRigidPt(base, [0, 0, 0]), up), aspect: canvas.clientWidth / Math.max(1, canvas.clientHeight) };
  const place = M4.mul(rigidInverse(base), partMatrix(part));
  if (hit) return { view, place, key: null };
  // The way to a knob covers its whole motion. A place near the rim is held as it lies now, to about 2 degrees and 1 mm.
  const pose = crankPart().ends.some(e => e.knob) ? [] : Array.from(place, (x, i) => Math.round(i > 11 ? x : x * 32));
  const seen = [...eye, ...[...look, ...up, view.ground, view.aspect].map(x => x * 100)].map(Math.round);
  return { view, place, key: `${part.id} ${seen} ${pose}` };
}
function bestGrip(want, base, now = null) {
  const { view, place, key } = gripView(want, base), kept = key && !now;
  if (kept && keptWays.has(key)) return keptWays.get(key);
  const best = planHand(want, place, { ...view, now });
  if (kept) {
    if (keptWays.size >= KEPT_WAYS) keptWays.delete(keptWays.keys().next().value);
    keptWays.set(key, best);
  }
  return best;
}
// A Flick is over after 0.2 s, and work that starts together with it would eat its frames. So everything it needs is
// made ready before: the room around the model at once, one step per frame, and the way as soon as the view rests.
const VIEW_RESTS_MS = 150; // 80 to 400 is fine
const ready = { steps: null, key: null, since: 0 };
function prepareCrank(now) {
  const crank = handOn && tryIsMech() ? crankPart() : null;
  if (!crank) return;
  ready.steps ||= [() => modelSpace(crank.ends.some(e => e.knob) ? crank.part : null)];
  if (ready.steps.length) return void ready.steps.shift()();
  const want = { part: crank.part }, base = handBase(crank.part), { key } = gripView(want, base);
  if (key !== ready.key) Object.assign(ready, { key, since: now });
  else if (now - ready.since > VIEW_RESTS_MS && !keptWays.has(key)) bestGrip(want, base);
}

// Finds the approach for a target and starts to move there.
function takeGrip(want, now) {
  const h = handState, { part, hit } = want, base = handBase(part), rot = rotOf(base);
  const visible = h.alpha > 0.05 && h.turn;
  const best = bestGrip(want, base, visible ? { side: h.side, turn: h.turn.map(e => invRigidDir(base, e)) } : null);
  Object.assign(h, { key: want.key, plan: null, leaving: null });
  if (!best) { h.alpha = 0; return; }
  h.plan = { ...best, part, hit };
  const angle = visible ? best.turn.reduce((s, e, k) => s + V3.dot(rot(e), h.turn[k]), 0) : -1; // 1 + 2 cos
  const goOn = visible && best.side === h.side && best.grip === h.grip && angle > 0.6;
  if (!goOn) { h.alpha = 0; h.elbow = null; }
  Object.assign(h, { side: best.side, grip: best.grip, arm: best.arm, close: 0, from: goOn ? { at: h.at, turn: h.turn, gap: h.gap, curl: h.curl } : null, t0: now, ms: REDUCED.matches ? 1 : want.ms });
}
function resetHand() { Object.assign(handState, { alpha: 0, key: null, plan: null, leaving: null, hold: null, close: 0, pose: null }); }

const easeInOut = u => u * u * (3 - 2 * u), blend = (a, b, u) => a + (b - a) * u;
function mixTurn(a, b, u) {
  const mix = k => V3.add(V3.scale(a[k], 1 - u), V3.scale(b[k], u)), z = V3.norm(mix(2)), x = V3.norm(V3.cross(mix(1), z));
  return [x, V3.cross(z, x), z];
}
// Away from the model, a little toward the elbow.
const retreat = (h, mm) => V3.scale(V3.norm(V3.add(h.out, V3.scale(turned(h.turn, h.side, h.arm), 0.45))), mm * handScale);
const FINGERS_CLOSE = 0.6; // share of the way after which they do (0.4 to 0.8 is fine)

function moveHand(now, dt) {
  const h = handState, want = desiredHandTarget(), ease = ms => 1 - Math.exp(-dt * 1000 / ms), opened = gap => Math.min(HAND_WIDEST - 2, gap + 13);
  if (want) {
    const hit = want.hit, old = h.plan?.hit;
    // A hand that hovers follows the pointer. It turns only when the surface under the pointer is really another one.
    const other = want.key === 'hover' && h.key === 'hover' && hit !== old && now - h.t0 > 160 && (!old || hit.part !== old.part
      || V3.dot(hitNormal(hit), hitNormal(old)) < 0.8 || V3.len(V3.sub(hit.hitCad, old.hitCad)) > 22);
    if (want.key !== h.key || other) takeGrip(want, now);
    else if (want.key === 'hover' && h.plan && !h.plan.knob && hit.part === h.plan.part) h.plan.local = hit.hitCad;
  } else if (h.key) {
    h.leaving = h.plan ? { t0: now, at: h.at, gap: h.gap, close: h.close } : null;
    h.key = h.plan = null;
  }
  if (want && h.plan) {
    const p = h.plan, base = handBase(p.part), rot = rotOf(base), u = Math.min(1, (now - h.t0) / h.ms), e = easeInOut(u);
    const turn = p.turn.map(rot), gap = p.gap + (want.lift ? 6 : 0);
    const place = matPt(partMatrix(p.part), p.local);
    h.out = rot(p.out);
    const goal = V3.add(V3.add(place, rot(p.offset)), V3.scale(h.out, want.lift * handScale));
    // The fingers feel for the model where the hand will be. One that only shows where it could grab keeps them open.
    h.close = want.lift ? 0 : easeInOut(Math.max(0, (u - FINGERS_CLOSE) / (1 - FINGERS_CLOSE)));
    h.hold = { turn: p.turn, side: h.side, at: invRigidPt(base, goal), held: p.knob ? DATA.parts.indexOf(p.part) : -1, end: p.end, knobAt: invRigidPt(base, place), up: invRigidDir(base, [0, 0, 1]) };
    h.hold.ground = V3.dot(invRigidPt(base, [0, 0, 0]), h.hold.up);
    if (u < 1 && h.from) {
      const far = V3.sub(goal, h.from.at), arc = V3.scale(h.out, 14 * handScale * Math.sin(Math.PI * u) * Math.min(1, V3.len(far) / 30));
      Object.assign(h, { at: V3.add(V3.add(h.from.at, V3.scale(far, e)), arc), turn: mixTurn(h.from.turn, turn, e), gap: blend(h.from.gap, gap, e), curl: blend(h.from.curl, p.curl, e) });
    } else if (u < 1) {
      h.turn = turn;
      Object.assign(h, { at: V3.add(goal, retreat(h, 62 * (1 - e))), gap: blend(opened(p.gap), gap, easeInOut(Math.max(0, u * 2.2 - 1.2))), curl: p.curl });
    } else Object.assign(h, { at: want.key === 'hover' ? V3.add(h.at, V3.scale(V3.sub(goal, h.at), ease(45))) : goal, turn, gap, curl: p.curl });
    h.alpha += (want.alpha - h.alpha) * ease(70);
    if (Math.abs(want.alpha - h.alpha) < 0.01) h.alpha = want.alpha;
  } else if (h.leaving) {
    const l = h.leaving, u = Math.min(1, (now - l.t0) / HAND_MS.leave), e = REDUCED.matches ? 0 : u * u;
    Object.assign(h, { at: V3.add(l.at, retreat(h, 48 * e)), gap: blend(l.gap, opened(l.gap), Math.min(1, u * 2.5)), close: l.close * (1 - Math.min(1, u * 2.5)) });
    h.alpha = Math.min(h.alpha, 1 - easeInOut(u));
    if (u >= 1) resetHand();
  }
}

// The bones of this moment. The elbow follows slowly, so the forearm swings while the hand goes round.
function posedHand(dt) {
  const h = handState, { bones: m, touch } = T3Kernel.handPose({ ...h, ...h.hold }), rig = HAND.rig, s = handScale;
  const wrist = boneMul(m, 0, rig.wrist), world = p => V3.add(h.at, V3.scale(turned(h.turn, h.side, p), s));
  const idle = V3.add(world(wrist), V3.scale(turned(h.turn, h.side, h.arm), 250 * s));
  h.elbow = h.elbow ? V3.add(h.elbow, V3.scale(V3.sub(idle, h.elbow), 1 - Math.exp(-dt / 0.8))) : idle;
  const pull = V3.norm(V3.sub(h.elbow, world(wrist))), dir = h.turn.map(e => V3.dot(e, pull));
  dir[0] *= h.side;
  const sway = V3.cross(h.arm, dir), sin = Math.min(0.6, V3.len(sway)), half = Math.asin(sin) / 2;
  if (sin > 1e-4) {
    const q = [Math.cos(half), ...V3.scale(V3.norm(sway), Math.sin(half))], o = HAND_FOREARM * 12;
    for (let c = 0; c < 4; c++) {
      const col = [m[o+c*3], m[o+c*3+1], m[o+c*3+2]];
      m.set(c < 3 ? Q.rot(q, col) : V3.add(Q.rot(q, V3.sub(col, wrist)), wrist), o + c * 3);
    }
  }
  const [x, y, z] = h.turn, k = s * h.side;
  return { bones: m, touch, side: h.side, model: new Float32Array([x[0]*k,x[1]*k,x[2]*k,0, y[0]*s,y[1]*s,y[2]*s,0, z[0]*s,z[1]*s,z[2]*s,0, ...h.at, 1]) };
}
// Once per frame, before anything is drawn that may lie in the shadow of the hand.
function updateHand(now, dt) {
  if (activeTab === 'try' && handUp) {
    moveHand(now, dt);
    if (!handState.key && !handState.leaving) prepareCrank(now);
    handState.pose = handState.alpha > 0.02 ? posedHand(dt) : null;
  } else handState.pose = null;
  castHandShadow(handState.pose, handState.alpha);
}
