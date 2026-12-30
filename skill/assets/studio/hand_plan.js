// Which part the hand of Try it turns, and the way it comes: into neither the model nor the desk, with the fingertips
// and most of the model still in sight. All points are in CAD coordinates of the resting model.
const PLAN = {
  stops: 14,         // places along the way of the contact point that get checked
  azimuths: 24,      // directions of the forearm around the axis of the knob
  // Air in mm between the model and ...
  margin: 2.2,       // ... the hand, whose balls lie up to 2 mm below the skin
  tipMargin: 1.0,    // ... the two fingertips that hold a knob
  touchMargin: -0.6, // ... the two fingertips on a surface, whose place the grid knows to about a millimeter
  armMargin: 5.0,    // ... the forearm, which sways while the hand goes round
  deskMargin: 2.0,   // ... the hand and the desk
  worst: 2.5,        // mm; a hand that lacks more air than this does not show up at all
  widest: 34,        // mm; what is wider does not fit between thumb and index finger
  blockers: 12,      // balls to ask first (6 to 24 make little difference)
};
// What makes one way look worse than another. The best ways cost about 1 in total.
const LOOKS = {
  away: 1.6,                 // thumb and index finger turned to the side; twice as much when turned away from the camera
  model: 3.6, picture: 1.2,  // hiding the whole model, filling the whole picture
  contact: 0.15,             // each mm of flesh in front of the contact point, 1.5 at most
  level: 0.25, sinks: 0.8,   // a forearm that leaves the picture sideways instead of upward, or downward
  under: 1.2,                // a forearm that comes up from the desk
  roll: 0.006, pitch: 0.012, // each degree away from the relaxed hold
  left: 0.15,                // the left hand
  change: 0.25,              // a hand on the screen that has to turn; 0.3 for one that becomes the other hand
};

// Both ends of a turning part along its axis: a knob for two fingers, or a place near the rim to push.
function gripEnds(p) {
  const m = p.motion, axis = V3.norm(m.axis || [0,0,1]), pivot = m.pivot || [0,0,0], pts = [];
  for (let i = 0; i < p.v.length; i += 3) pts.push([p.v[i], p.v[i+1], p.v[i+2]]);
  return [1, -1].map(sign => {
    const z = V3.scale(axis, sign), [e1, e2] = planeBasis(z), high = q => V3.dot(V3.sub(q, pivot), z);
    const top = pts.reduce((a, q) => Math.max(a, high(q)), -Infinity), cap = pts.filter(q => high(q) > top - 3);
    const middle = e => { const s = cap.map(q => V3.dot(q, e)); return (s.reduce((a, b) => Math.min(a, b)) + s.reduce((a, b) => Math.max(a, b))) / 2; };
    const end = V3.add(V3.add(V3.scale(e1, middle(e1)), V3.scale(e2, middle(e2))), V3.scale(z, top + V3.dot(pivot, z)));
    const off = q => { const d = V3.sub(q, end); return Math.hypot(V3.dot(d, e1), V3.dot(d, e2)); };
    const capR = cap.reduce((a, q) => Math.max(a, off(q)), 0), shoulder = capR * 1.35 + 1.5;
    const length = top - pts.reduce((a, q) => off(q) > shoulder ? Math.max(a, high(q)) : a, pts.reduce((a, q) => Math.min(a, high(q)), Infinity));
    const stem = pts.filter(q => high(q) > top - Math.min(length, 14) + 0.01), wide = 2 * stem.reduce((a, q) => Math.max(a, off(q)), 0);
    const aside = V3.len(V3.cross(V3.sub(end, pivot), z));
    if (wide <= PLAN.widest && length >= 4 && aside >= 2) return { knob: true, end, z, wide, length, aside };
    const far = cap.reduce((a, q) => V3.len(V3.cross(V3.sub(q, pivot), z)) > V3.len(V3.cross(V3.sub(a, pivot), z)) ? q : a);
    const radial = V3.sub(V3.sub(far, pivot), V3.scale(z, V3.dot(V3.sub(far, pivot), z))), reach = V3.len(radial);
    return { knob: false, end: V3.sub(far, V3.scale(V3.norm(radial), Math.min(5, reach * 0.4))), z, wide: 12, length: 0, aside: reach };
  });
}
// What else of the crank goes round the knob while the hand holds it.
function aroundKnob(part, e) {
  const pts = surfacePoints(part, 1.5), rest = [];
  for (let i = 0; i < pts.length; i += 3) {
    const d = V3.sub([pts[i], pts[i+1], pts[i+2]], e.end);
    if (-V3.dot(d, e.z) > e.length || V3.len(V3.cross(d, e.z)) > e.wide / 2 + 0.8) rest.push(pts[i], pts[i+1], pts[i+2]);
  }
  return makeSpace(emit => revolve(rest, e.end, e.z, 1.5, emit), 1.5);
}
// The part a person would turn: a knob or handle first, then what sits farthest from its own axis.
let foundCrank;
function crankPart() {
  if (foundCrank !== undefined) return foundCrank;
  const span = Math.abs(DATA.driver?.span || 360);
  const rated = DATA.parts.filter(p => p.motion?.degrees && !p.layer && p.v.length).map(p => {
    const ends = gripEnds(p), name = /knob|handle|grip/i.test(p.id) ? 8 : /crank|lever/i.test(p.id) ? 2 : 0;
    const score = name + (ends.some(e => e.knob) ? 5 : 0) + (Math.abs(p.motion.degrees) === span ? 3 : 0) + Math.min(2, ends[0].aside / 30);
    return { part: p, ends, score };
  });
  return foundCrank = rated.sort((a, b) => b.score - a.score)[0] || null;
}

// Axes of the hand: `z` out of the model, `arm` where the forearm leaves. Pitch lifts the arm, roll turns the hand
// around the line between both fingertips. A left hand is mirrored in x.
function handTurn(z, arm, side, roll, pitch) {
  const y = V3.scale(arm, -1), x = V3.cross(y, z), [ax, ay] = HAND.rig.across;
  const by = (axis, deg) => [Math.cos(deg * Math.PI / 360), ...V3.scale(axis, Math.sin(deg * Math.PI / 360))];
  const lift = by(x, -pitch), pinch = V3.norm(V3.add(V3.scale(x, ax * side), V3.scale(Q.rot(lift, y), ay)));
  const q = Q.mul(by(pinch, roll), lift);
  return [x, y, z].map(e => Q.rot(q, e));
}
function turned(turn, side, p) {
  const x = p[0] * side;
  return [turn[0][0]*x+turn[1][0]*p[1]+turn[2][0]*p[2], turn[0][1]*x+turn[1][1]*p[1]+turn[2][1]*p[2], turn[0][2]*x+turn[1][2]*p[1]+turn[2][2]*p[2]];
}
function rigidInverse(m) {
  const [x, y, z] = invRigidPt(m, [0, 0, 0]);
  return new Float32Array([m[0],m[4],m[8],0, m[1],m[5],m[9],0, m[2],m[6],m[10],0, x,y,z,1]);
}

// Every way to come for a task, with what it costs by its looks. `look` points from the model to the camera.
const HAND_FACE = [-0.9, 0.27, 0.32]; // from here both fingertips and the ring that they form are best seen
function approaches(task, { eye, look, up, now }) {
  const right = V3.norm(V3.cross(up, look)), top = V3.cross(look, right), view = V3.norm(V3.sub(eye, task.path[0])), list = [], fits = new Map();
  for (const { z, cost: tilt } of task.axes) {
    const [e1, e2] = planeBasis(z);
    for (let i = 0; i < PLAN.azimuths; i++) for (const side of [1, -1]) for (const roll of task.rolls) for (const pitch of task.pitches) {
      const a = i * 2 * Math.PI / PLAN.azimuths, turn = handTurn(z, V3.add(V3.scale(e1, Math.cos(a)), V3.scale(e2, Math.sin(a))), side, roll, pitch);
      const arm = turned(turn, side, HAND.rig.arm), high = V3.dot(arm, top);
      const cost = tilt + LOOKS.roll * Math.abs(roll) + LOOKS.pitch * Math.abs(pitch) + (side < 0 ? LOOKS.left : 0)
        + LOOKS.away * (1 - V3.dot(view, turned(turn, side, HAND_FACE)))
        + LOOKS.level * (1 - high) + LOOKS.sinks * Math.max(0, -high) + LOOKS.under * Math.max(0, 0.1 - V3.dot(arm, up))
        + (!now ? 0 : now.side !== side ? 0.3 : LOOKS.change * (3 - V3.dot(turn[0], now.turn[0]) - V3.dot(turn[1], now.turn[1]) - V3.dot(turn[2], now.turn[2])));
      const key = `${side} ${roll} ${pitch}`; // the axis lies the same way in the hand, wherever the forearm points
      if (!fits.has(key)) fits.set(key, task.fit([side * V3.dot(turn[0], z), V3.dot(turn[1], z), V3.dot(turn[2], z)]));
      list.push({ task, turn, side, z, view, fit: fits.get(key), cost });
    }
  }
  return list;
}

// The cheapest approach: { task, turn, side, z, depth, curl, gap, clip in mm, cost }, or null if the hand would stick
// in the model whichever way it comes. A task holds the way of the contact point, the axes, rolls and pitches to try,
// `holds` (depth, curl and what they cost), `space` and `own` (mm of air at a place), and `fit`, which tells the pinch
// and the shapes of the hand for a direction of the axis as the hand sees it.
function planHand(tasks, scene) {
  const { scale: s, eye, look, up, ground, aspect } = scene, right = V3.norm(V3.cross(up, look)), top = V3.cross(look, right);
  const at = [0, 1, 2].map(() => new Float64Array(handBalls.length + tipSkin.length));
  // The hand as balls: places from the contact point in mm, one list for each axis.
  const placeBall = ({ turn: [X, Y, Z], side, z }, { xyz }, depth, i) => {
    const a = xyz[i*3] * side * s, b = xyz[i*3+1] * s, d = xyz[i*3+2] * s;
    for (let k = 0; k < 3; k++) at[k][i] = X[k]*a + Y[k]*b + Z[k]*d - z[k]*depth;
  };
  const place = (c, shape, depth) => { for (let i = 0; i < shape.count; i++) placeBall(c, shape, depth, i); };

  // What it costs to hide the model and the rest of the picture, as an average over a few places along the way.
  // Spots are sorted by their place across the picture, so that a ball only looks at those near it.
  const half = Math.tan(FOV / 2), seen = modelSight(eye, look, right, top), spots = seen.map(([u, v, far]) => ({ u, v, far, cost: LOOKS.model / seen.length }));
  for (let i = 0; i < 12; i++) for (let j = 0; j < 8; j++) spots.push({ u: (i - 5.5) / 6 * half * aspect, v: (j - 3.5) / 4 * half, far: Infinity, cost: LOOKS.picture / 96 });
  spots.sort((a, b) => a.u - b.u);
  const [us, vs, fars, costs] = ['u', 'v', 'far', 'cost'].map(k => Float64Array.from(spots, q => q[k])), taken = new Uint8Array(spots.length);
  const hides = (c, limit) => {
    const shape = c.fit.shapes[0], stops = c.task.path.filter((_, i) => i % 5 === 0);
    place(c, shape, c.task.holds[0].depth + c.fit.low);
    let sum = 0;
    for (const q of stops) {
      taken.fill(0);
      for (let i = 0; i < shape.count; i++) {
        const r = shape.r[i] * s + 1, x = q[0] + at[0][i] - eye[0], y = q[1] + at[1][i] - eye[1], z = q[2] + at[2][i] - eye[2];
        const far = -(x*look[0] + y*look[1] + z*look[2]);
        if (far < r + 5) { if (x*x + y*y + z*z < 4*r*r) return Infinity; continue; }
        const u = (x*right[0] + y*right[1] + z*right[2]) / far, v = (x*top[0] + y*top[1] + z*top[2]) / far, a = r / far;
        let j = 0;
        for (let end = spots.length; j < end;) { const mid = (j + end) >> 1; if (us[mid] < u - a) j = mid + 1; else end = mid; }
        for (; j < spots.length && us[j] <= u + a; j++) {
          if (taken[j] || fars[j] < far || (us[j] - u) ** 2 + (vs[j] - v) ** 2 > a * a) continue;
          taken[j] = 1; sum += costs[j] / stops.length;
        }
      }
      if (sum > limit) return Infinity;
    }
    return sum;
  };
  // The air in mm that ball `i` lacks where it has least along the way. Beyond PLAN.worst the rest does not matter.
  const lacks = ({ task: { path, space, own, local, tipMargin } }, shape, i) => {
    const x = at[0][i], y = at[1][i], z = at[2][i], r = shape.r[i] * s, kind = shape.kind[i];
    const need = r + (kind === 1 ? tipMargin : kind === 2 ? PLAN.armMargin : PLAN.margin);
    let most = own ? need - own(local[0] + x, local[1] + y, local[2] + z) : 0;
    for (let k = 0; k < path.length && most <= PLAN.worst; k++) {
      const px = path[k][0] + x, py = path[k][1] + y, pz = path[k][2] + z;
      most = Math.max(most, need - space(px, py, pz), r + PLAN.deskMargin + ground - (px*up[0] + py*up[1] + pz*up[2]));
    }
    return most;
  };
  // Where one way is blocked, the next one mostly is by the same few balls. They are asked first, the latest in front.
  const blockers = [];
  const blocked = (c, { depth, curl }) => {
    const shape = c.fit.shapes[curl];
    for (let n = 0; n < blockers.length; n++) {
      const i = blockers[n];
      placeBall(c, shape, depth + c.fit.low, i);
      if (lacks(c, shape, i) > PLAN.worst) { blockers.splice(n, 1); blockers.unshift(i); return true; }
    }
    return false;
  };
  // What it costs to come too close, or to cover the contact point. null: more than `limit`, or into the model.
  const clears = (c, { depth, curl }, limit) => {
    const { view } = c, shape = c.fit.shapes[curl];
    place(c, shape, depth + c.fit.low);
    let clip = 0, total = 0, over = 0;
    for (let i = 0; i < shape.count; i++) {
      const x = at[0][i], y = at[1][i], z = at[2][i], r = shape.r[i] * s, most = lacks(c, shape, i);
      if (most > PLAN.worst) {
        if (!blockers.includes(i) && blockers.unshift(i) > PLAN.blockers) blockers.pop();
        return null;
      }
      if (most > 0) { clip = Math.max(clip, most); total += most; }
      const t = x*view[0] + y*view[1] + z*view[2];
      if (t > 0 && shape.kind[i] !== 1) over = Math.max(over, r - Math.sqrt(Math.max(0, x*x + y*y + z*z - t*t)));
      if (2 * clip + 0.15 * total + Math.min(1.5, LOOKS.contact * over) > limit) return null;
    }
    return { clip, cost: 2 * clip + 0.15 * total + Math.min(1.5, LOOKS.contact * over) };
  };
  let best = null, least = Infinity;
  for (const c of tasks.flatMap(t => approaches(t, scene)).sort((a, b) => a.cost - b.cost)) {
    if (c.cost >= least) break;
    // Cheap to ask, and mostly the end of it. What the view hides takes far longer.
    if (!c.task.holds.some(hold => !blocked(c, hold) && (best || clears(c, hold, Infinity)))) continue;
    const cost = c.cost + hides(c, least - c.cost);
    for (const hold of c.task.holds) {
      if (cost + hold.cost >= least) break;
      const free = clears(c, hold, least - cost - hold.cost);
      if (!free) continue;
      least = cost + hold.cost + free.cost;
      best = { ...c, depth: hold.depth + c.fit.low, curl: HAND_CURLS[hold.curl], gap: c.fit.gap, clip: free.clip, cost: least };
    }
  }
  return best;
}
