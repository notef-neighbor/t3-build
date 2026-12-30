// What the hand of Try it does: it turns the crank, holds what the pointer grabs, shows where the pointer could grab,
// and opens its pinch to the width of the knob. The others: hand_draw.js (looks), hand_plan.js and hand_space.js (way).
const HAND_MS = { reach: 520, grab: 200, leave: 340, flick: 420 };
let handOn = true;
// key: what the hand is about; plan: how it holds that; at, turn, side, gap, curl: where it is; from: where this move
// began; pose: what gets drawn.
const handState = { alpha: 0, key: null, plan: null, at: null, turn: null, side: 1, gap: 0, curl: 0, from: null, t0: 0, ms: 1, leaving: null, elbow: null, pose: null };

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

// The way a point of a part goes while the mechanism runs. A loose part stays where it is held.
function wayOf(part, local) {
  const m = part.motion;
  if (!tryIsMech() || isStill(m)) return [local];
  const turns = Math.min(1, 360 / Math.max(1, Math.abs(m.degrees || 360)));
  return Array.from({ length: PLAN.stops }, (_, i) => matPt(motionTransform(m, i / PLAN.stops * turns), local));
}
// How deep the pinch goes, how far the free fingers fold (stops of HAND_CURLS) and what both cost, the cheapest first.
const holdsOf = depths => depths.flatMap(([depth, cost]) => HAND_CURLS.map((c, curl) => ({ depth, curl, cost: cost + 0.2 * c }))).sort((a, b) => a.cost - b.cost);
const shapesOf = gap => HAND_CURLS.map(curl => handShape(gap, curl));
function knobTask(part, e) {
  const deep = Math.min(e.length * 0.5, 6), fit = axis => { const gap = pinchFor(e.wide, axis); return { gap, low: 0, shapes: shapesOf(gap) }; };
  return { knob: true, local: e.end, path: wayOf(part, e.end), axes: [{ z: e.z, cost: 0 }], rolls: [0, -15, 15, -30, 30], pitches: [0, 12, 24, -12], fit,
    holds: holdsOf([1, 0.8, 0.6, 0.45, 0.3].map(f => [Math.max(2, deep * f), (1 - f) * 0.35])),
    tipMargin: PLAN.tipMargin, space: modelSpace(part), own: aroundKnob(part, e) };
}
// Fingertips on a surface. They may also come from above or from the side of the camera, and stop a little earlier.
function spotTask(part, local, normal, place, eye, up) {
  const here = matPt(place, local), look = V3.norm(V3.sub(eye, here)), out = rotOf(place)(normal);
  const n = V3.dot(out, look) < 0 ? V3.scale(out, -1) : out, lean = z => ({ z, cost: 0.8 * (1 - V3.dot(z, n)) });
  const axes = [n, V3.norm(V3.add(n, V3.scale(up, 0.7))), V3.norm(V3.add(n, V3.scale(look, 0.7))), up, look].map(lean);
  if (tryIsMech() && part.motion?.degrees) axes.push(...[1, -1].map(s => lean(V3.scale(V3.norm(part.motion.axis || [0,0,1]), s))));
  const gap = 13, tips = tipsAt(gap), shapes = shapesOf(gap);
  const fit = ([x, y, z]) => {
    let low = Infinity;
    for (let i = 0; i < tips.length; i += 3) low = Math.min(low, tips[i]*x + tips[i+1]*y + tips[i+2]*z);
    return { gap, low: handScale * low, shapes };
  };
  return { local, path: [here, ...wayOf(part, local).slice(1)], axes, rolls: [0, -20, 20], pitches: [0], fit,
    holds: holdsOf([0, 2, 4, 7, 12, 20, 34, 52].map(l => [-l, 0.12 * l])), tipMargin: PLAN.touchMargin, space: modelSpace() };
}

// The best way to hold a target. The way to the crank stays the same as long as camera and pose do, so it is kept.
const KEPT_WAYS = 24; // views and poses whose way is kept (8 to 100 is fine)
const keptWays = new Map();
function gripView({ part, hit }, base) {
  const eye = invRigidPt(base, getEye()), look = invRigidDir(base, V3.norm(V3.sub(getEye(), cam.target))), up = invRigidDir(base, [0, 0, 1]);
  const view = { eye, look, up, ground: V3.dot(invRigidPt(base, [0, 0, 0]), up), aspect: canvas.clientWidth / Math.max(1, canvas.clientHeight), scale: handScale };
  const place = M4.mul(rigidInverse(base), partMatrix(part));
  if (hit) return { view, place, key: null };
  // The way to a knob covers its whole motion. A place near the rim is held as it lies now, to about 2 degrees and 1 mm.
  const pose = crankPart().ends.some(e => e.knob) ? [] : Array.from(place, (x, i) => Math.round(i > 11 ? x : x * 32));
  const seen = [...eye, ...[...look, ...up, view.ground, view.aspect].map(x => x * 100)].map(Math.round);
  return { view, place, key: `${part.id} ${seen} ${pose}` };
}
function bestGrip(want, base, now = null) {
  const { part, hit } = want, { view, place, key } = gripView(want, base), kept = key && !now;
  if (kept && keptWays.has(key)) return keptWays.get(key);
  const crank = crankPart();
  let ends = crank?.part === part ? crank.ends.filter(e => e.knob) : [];
  // Someone who grabs the crank beside its knob does not mean the knob.
  if (hit) ends = ends.filter(e => { const d = V3.sub(hit.hitCad, e.end); return -V3.dot(d, e.z) < e.length && V3.len(V3.cross(d, e.z)) < e.wide / 2 + 1; });
  const tasks = ends.length ? crank.ends.filter(e => e.knob).map(e => knobTask(part, e))
    : hit ? [spotTask(part, hit.hitCad, hitNormal(hit), place, view.eye, view.up)] : crank.ends.map(e => spotTask(part, e.end, e.z, place, view.eye, view.up));
  const best = planHand(tasks, { ...view, now });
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
  ready.steps ||= [() => modelSight([0, 0, 0], [0, 0, 1], [1, 0, 0], [0, 1, 0]), () => modelSpace(crank.ends.some(e => e.knob) ? crank.part : null)];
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
  h.plan = { part, hit, local: best.task.local, knob: best.task.knob, offset: V3.scale(best.z, -best.depth), turn: best.turn, gap: best.gap, curl: best.curl, clip: best.clip };
  const angle = visible ? best.turn.reduce((s, e, k) => s + V3.dot(rot(e), h.turn[k]), 0) : -1; // 1 + 2 cos
  const goOn = visible && best.side === h.side && angle > 0.6;
  if (!goOn) { h.alpha = 0; h.elbow = null; }
  Object.assign(h, { side: best.side, from: goOn ? { at: h.at, turn: h.turn, gap: h.gap, curl: h.curl } : null, t0: now, ms: REDUCED.matches ? 1 : want.ms });
}
function resetHand() { Object.assign(handState, { alpha: 0, key: null, plan: null, leaving: null, pose: null }); }

const easeInOut = u => u * u * (3 - 2 * u), blend = (a, b, u) => a + (b - a) * u;
function mixTurn(a, b, u) {
  const mix = k => V3.add(V3.scale(a[k], 1 - u), V3.scale(b[k], u)), z = V3.norm(mix(2)), x = V3.norm(V3.cross(mix(1), z));
  return [x, V3.cross(z, x), z];
}
// Away from the model, a little toward the elbow.
const retreat = (turn, mm) => V3.scale(V3.add(V3.scale(turn[2], 0.82), V3.scale(turn[1], -0.57)), mm * handScale);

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
    h.leaving = h.plan ? { t0: now, at: h.at, turn: h.turn, gap: h.gap } : null;
    h.key = h.plan = null;
  }
  if (want && h.plan) {
    const p = h.plan, base = handBase(p.part), rot = rotOf(base), u = Math.min(1, (now - h.t0) / h.ms), e = easeInOut(u);
    const turn = p.turn.map(rot), gap = p.gap + (want.lift ? 6 : 0);
    const goal = V3.add(V3.add(matPt(partMatrix(p.part), p.local), rot(p.offset)), V3.scale(turn[2], want.lift * handScale));
    if (u < 1 && h.from) {
      const far = V3.sub(goal, h.from.at), arc = V3.scale(turn[2], 14 * handScale * Math.sin(Math.PI * u) * Math.min(1, V3.len(far) / 30));
      Object.assign(h, { at: V3.add(V3.add(h.from.at, V3.scale(far, e)), arc), turn: mixTurn(h.from.turn, turn, e), gap: blend(h.from.gap, gap, e), curl: blend(h.from.curl, p.curl, e) });
    } else if (u < 1) {
      Object.assign(h, { at: V3.add(goal, retreat(turn, 62 * (1 - e))), turn, gap: blend(opened(p.gap), gap, easeInOut(Math.max(0, u * 2.2 - 1.2))), curl: p.curl });
    } else Object.assign(h, { at: want.key === 'hover' ? V3.add(h.at, V3.scale(V3.sub(goal, h.at), ease(45))) : goal, turn, gap, curl: p.curl });
    h.alpha += (want.alpha - h.alpha) * ease(70);
    if (Math.abs(want.alpha - h.alpha) < 0.01) h.alpha = want.alpha;
  } else if (h.leaving) {
    const l = h.leaving, u = Math.min(1, (now - l.t0) / HAND_MS.leave), e = REDUCED.matches ? 0 : u * u;
    Object.assign(h, { at: V3.add(l.at, retreat(l.turn, 48 * e)), gap: blend(l.gap, opened(l.gap), Math.min(1, u * 2.5)) });
    h.alpha = Math.min(h.alpha, 1 - easeInOut(u));
    if (u >= 1) resetHand();
  }
}

// The bones of this moment. The elbow follows slowly, so the forearm swings while the hand goes round.
function posedHand(dt) {
  const h = handState, m = handBones(h.gap, h.curl), rig = HAND.rig, s = handScale;
  const wrist = boneMul(m, 0, rig.wrist), world = p => V3.add(h.at, V3.scale(turned(h.turn, h.side, p), s));
  const idle = V3.add(world(wrist), V3.scale(turned(h.turn, h.side, rig.arm), 250 * s));
  h.elbow = h.elbow ? V3.add(h.elbow, V3.scale(V3.sub(idle, h.elbow), 1 - Math.exp(-dt / 0.8))) : idle;
  const pull = V3.norm(V3.sub(h.elbow, world(wrist))), dir = h.turn.map(e => V3.dot(e, pull));
  dir[0] *= h.side;
  const sway = V3.cross(rig.arm, dir), sin = Math.min(0.6, V3.len(sway)), half = Math.asin(sin) / 2;
  if (sin > 1e-4) {
    const q = [Math.cos(half), ...V3.scale(V3.norm(sway), Math.sin(half))], o = HAND_FOREARM * 12;
    for (let c = 0; c < 4; c++) {
      const col = [m[o+c*3], m[o+c*3+1], m[o+c*3+2]];
      m.set(c < 3 ? Q.rot(q, col) : V3.add(Q.rot(q, V3.sub(col, wrist)), wrist), o + c * 3);
    }
  }
  const [x, y, z] = h.turn, k = s * h.side;
  return { bones: m, side: h.side, model: new Float32Array([x[0]*k,x[1]*k,x[2]*k,0, y[0]*s,y[1]*s,y[2]*s,0, z[0]*s,z[1]*s,z[2]*s,0, ...h.at, 1]) };
}
// Once per frame, before anything is drawn that may lie in the shadow of the hand.
function updateHand(now, dt) {
  if (activeTab === 'try') {
    moveHand(now, dt);
    if (!handState.key && !handState.leaving) prepareCrank(now);
    handState.pose = handState.alpha > 0.02 ? posedHand(dt) : null;
  } else handState.pose = null;
  castHandShadow(handState.pose, handState.alpha);
}
