//! The way the hand comes: into neither the model nor the desk, with the fingers and most of the model still in sight.
//! All places are in the axes of the resting model.
use crate::{grip::*, hand::*, io3, math::*, rig::*, space::sight, IO};
use alloc::{vec, vec::Vec};
use core::cell::Cell;

const AZIMUTHS: usize = 24; // directions of the forearm around the axis of a grip
// Air in mm between the model and ...
const MARGIN: f64 = 2.2; // ... the hand, whose balls lie up to 2 mm below the skin
const ARM_MARGIN: f64 = 5.0; // ... the forearm, which sways while the hand goes round
const DESK_MARGIN: f64 = 2.0; // ... the hand and the desk
const WORST: f64 = 2.5; // mm; a hand that lacks more air than this does not show up at all
const BLOCKERS: usize = 12; // balls to ask first (6 to 24 make little difference)
// What makes one way look worse than another. The best ways cost about 1 in total.
const AWAY: f64 = 1.6; // the grip turned to the side; twice as much when turned away from the camera
const HIDES_MODEL: f64 = 3.6;
const HIDES_PICTURE: f64 = 1.2;
const COVERS: f64 = 0.15; // each mm of flesh in front of the contact point, 1.5 at most
const LEVEL: f64 = 0.25; // a forearm that leaves the picture sideways instead of upward
const SINKS: f64 = 0.8; // ... or downward
const UNDER: f64 = 1.2; // a forearm that comes up from the desk
const ROLL: f64 = 0.006; // each degree away from the relaxed hold
const PITCH: f64 = 0.012;
const LEFT: f64 = 0.15; // the left hand
const CHANGE: f64 = 0.25; // a hand on the screen that has to turn
const OTHER_HAND: f64 = 0.3; // ... or becomes the other hand
const HALF_VIEW: f64 = 0.31; // half the field of view of the page, in radians

/// Where the x, y and z axis of the hand point.
pub type Turn = [V3; 3];
/// A left hand is mirrored in x.
#[inline(always)]
pub fn turned(t: &Turn, side: f64, p: V3) -> V3 { let x = p[0] * side; [0, 1, 2].map(|k| t[0][k] * x + t[1][k] * p[1] + t[2][k] * p[2]) }
/// `z` out of the model, `arm` where the forearm leaves. Pitch lifts the arm, roll turns the hand around the line between the
/// fingertips of a pinch, or around the fingers of another grip.
fn hand_turn(across: [f64; 2], z: V3, arm: V3, side: f64, roll: f64, pitch: f64) -> Turn {
    let y = scale(arm, -1.0);
    let x = cross(y, z);
    let lift = by(x, -pitch);
    let line = norm(add(scale(x, across[0] * side), scale(qrot(lift, y), across[1])));
    let q = qmul(by(line, roll), lift);
    [qrot(q, x), qrot(q, y), qrot(q, z)]
}
/// From the axes of a grip to the axes of the hand.
fn in_hand(w: &Turn, form: &Turn, side: f64) -> Turn {
    [0, 1, 2].map(|k| {
        let flip = |j: usize| if (j == 0) != (k == 0) { side } else { 1.0 };
        add(add(scale(w[0], form[0][k] * flip(0)), scale(w[1], form[1][k] * flip(1))), scale(w[2], form[2][k] * flip(2)))
    })
}

struct Way { task: usize, turn: Turn, side: f64, z: V3, view: V3, gap: f64, low: f64, shapes: usize }
struct Scene { eye: V3, look: V3, up: V3, right: V3, top: V3, ground: f64, aspect: f64, now: Option<(f64, Turn)> }
/// The pinch and the shapes of the hand for a direction of the axis as the hand sees it.
struct Fit { side: f64, roll: f64, pitch: f64, gap: f64, low: f64, shapes: usize }

fn fit(h: &mut Hand, task: &Task, axis: V3) -> (f64, f64, usize) {
    let lowest = |list: &[[f32; 3]]| list.iter().fold(f64::INFINITY, |a, p| a.min(dot(f6(*p), axis)));
    let (gap, low) = match &task.knob {
        Some(e) => (h.pinch_for(e.wide, axis), 0.0),
        None if task.grip == PINCH => { let s = h.scale; (13.0, s * lowest(h.tips_at(13.0))) }
        None => { let s = h.scale; (0.0, s * lowest(&h.form(task.grip).feel)) }
    };
    (gap, low, h.shapes(task.grip, gap))
}
/// Every way to come for a task, with what it costs by its looks.
fn approaches(h: &mut Hand, t: usize, task: &Task, s: &Scene, out: &mut Vec<Way>, costs: &mut Vec<f64>) {
    let view = norm(sub(s.eye, task.path[0]));
    let (form, face, bone, across) = { let a = h.across; let f = h.form(task.grip); (f.frame, f.face, f.arm, if task.grip == PINCH { a } else { [0.0, 1.0] }) };
    let mut fits: Vec<Fit> = Vec::new();
    for &(z, tilt) in &task.axes {
        let (e1, e2) = plane_basis(z);
        let round = (0..if task.arms.is_empty() { AZIMUTHS } else { 0 }).map(|i| { let a = i as f64 * 2.0 * PI / AZIMUTHS as f64; (add(scale(e1, cos(a)), scale(e2, sin(a))), 0.0) });
        for (arm, more) in round.chain(task.arms.iter().copied()) { for side in [1.0, -1.0] { for &roll in task.rolls { for &pitch in task.pitches {
            let w = hand_turn(across, z, arm, side, roll, pitch);
            let turn = if task.grip == PINCH { w } else { in_hand(&w, &form, side) };
            let arm = turned(&turn, side, bone);
            let high = dot(arm, s.top);
            let change = match &s.now {
                None => 0.0,
                Some(n) if n.0 != side => OTHER_HAND,
                Some(n) => CHANGE * (3.0 - dot(turn[0], n.1[0]) - dot(turn[1], n.1[1]) - dot(turn[2], n.1[2])),
            };
            costs.push(more + tilt + ROLL * roll.abs() + PITCH * pitch.abs() + if side < 0.0 { LEFT } else { 0.0 }
                + AWAY * (1.0 - dot(view, turned(&turn, side, face)))
                + LEVEL * (1.0 - high) + SINKS * (-high).max(0.0) + UNDER * (0.1 - dot(arm, s.up)).max(0.0) + change);
            // The axis lies the same way in the hand, wherever the forearm points.
            let k = fits.iter().position(|f| f.side == side && f.roll == roll && f.pitch == pitch).unwrap_or_else(|| {
                let (gap, low, shapes) = fit(h, task, [side * dot(turn[0], z), dot(turn[1], z), dot(turn[2], z)]);
                fits.push(Fit { side, roll, pitch, gap, low, shapes });
                fits.len() - 1
            });
            out.push(Way { task: t, turn, side, z, view, gap: fits[k].gap, low: fits[k].low, shapes: fits[k].shapes });
        } } } }
    }
}

struct Search<'a> { h: &'a Hand, s: &'a Scene, tasks: &'a [Task], at: Vec<V3>, blockers: Vec<usize>, us: Vec<f64>, spots: Vec<[f64; 4]>, taken: Vec<bool>, asked: Cell<u32> }
impl Search<'_> {
    #[inline(always)]
    fn ball(&self, c: &Way, p: [f32; 3], depth: f64) -> V3 {
        let s = self.h.scale;
        mad(turned(&c.turn, c.side, [p[0] as f64 * s, p[1] as f64 * s, p[2] as f64 * s]), c.z, -depth)
    }
    fn shape(&self, c: &Way, stage: usize) -> &Shape { &self.h.shapes[c.shapes].2[stage] }
    /// What it costs to hide the model and the rest of the picture, as an average over a few places along the way.
    /// Spots are sorted by their place across the picture, so that a ball only looks at those near it.
    fn hides(&mut self, c: &Way, limit: f64) -> f64 {
        let (task, s, sh) = (&self.tasks[c.task], self.s, &self.h.shapes[c.shapes].2[0]);
        let depth = task.holds[0].depth + c.low;
        self.at.clear();
        for i in 0..sh.r.len() { let b = self.ball(c, sh.xyz[i], depth); self.at.push(b); }
        let stops = task.path.len().div_ceil(5);
        let mut sum = 0.0;
        for q in task.path.iter().step_by(5) {
            self.taken.fill(false);
            for i in 0..sh.r.len() {
                let r = sh.r[i] as f64 * self.h.scale + 1.0;
                let p = sub(add(*q, self.at[i]), s.eye);
                let far = -dot(p, s.look);
                if far < r + 5.0 { if dot(p, p) < 4.0 * r * r { return f64::INFINITY; } continue; }
                let (u, v, a) = (dot(p, s.right) / far, dot(p, s.top) / far, r / far);
                let mut j = self.us.partition_point(|x| *x < u - a);
                while j < self.us.len() && self.us[j] <= u + a {
                    let q = &self.spots[j];
                    let (du, dv) = (q[0] - u, q[1] - v);
                    if !self.taken[j] && q[2] >= far && du * du + dv * dv <= a * a { self.taken[j] = true; sum += q[3] / stops as f64; }
                    j += 1;
                }
            }
            if sum > limit { return f64::INFINITY; }
        }
        sum
    }
    /// The air in mm that a ball lacks where it has least along the way. Beyond WORST the rest does not matter.
    #[inline(always)]
    fn lacks(&self, t: &Task, p: V3, r: f64, kind: u8) -> f64 {
        let need = r + match kind { 1 => t.tip_margin, 2 => ARM_MARGIN, _ => MARGIN };
        let mut most = t.own.map_or(0.0, |o| need - o.air(add(t.local, p)));
        let mut asked = 0;
        for q in &t.path {
            if most > WORST { break; }
            let a = add(*q, p);
            asked += 1;
            most = most.max(t.space.map_or(f64::NEG_INFINITY, |s| need - s.air(a))).max(r + DESK_MARGIN + self.s.ground - dot(a, self.s.up));
        }
        self.asked.set(self.asked.get() + asked);
        most
    }
    /// Where one way is blocked, the next one mostly is by the same few balls. They are asked first, the latest in front.
    fn blocked(&mut self, c: &Way, hold: Hold) -> bool {
        for n in 0..self.blockers.len() {
            let i = self.blockers[n];
            let sh = self.shape(c, hold.stage);
            let p = self.ball(c, sh.xyz[i], hold.depth + c.low);
            if self.lacks(&self.tasks[c.task], p, sh.r[i] as f64 * self.h.scale, sh.kind[i]) > WORST {
                let b = self.blockers.remove(n);
                self.blockers.insert(0, b);
                return true;
            }
        }
        false
    }
    /// What it costs to come too close, or to cover the contact point. None: more than `limit`, or into the model.
    fn clears(&mut self, c: &Way, hold: Hold, limit: f64) -> Option<(f64, f64)> {
        let (mut clip, mut total, mut over) = (0f64, 0f64, 0f64);
        for i in 0..self.shape(c, hold.stage).r.len() {
            let sh = self.shape(c, hold.stage);
            let (p, r, kind) = (self.ball(c, sh.xyz[i], hold.depth + c.low), sh.r[i] as f64 * self.h.scale, sh.kind[i]);
            let most = self.lacks(&self.tasks[c.task], p, r, kind);
            if most > WORST {
                if !self.blockers.contains(&i) { self.blockers.insert(0, i); self.blockers.truncate(BLOCKERS); }
                return None;
            }
            if most > 0.0 { clip = clip.max(most); total += most; }
            let t = dot(p, c.view);
            if t > 0.0 && kind != 1 { over = over.max(r - sqrt((dot(p, p) - t * t).max(0.0))); }
            if 2.0 * clip + 0.15 * total + (COVERS * over).min(1.5) > limit { return None; }
        }
        Some((clip, 2.0 * clip + 0.15 * total + (COVERS * over).min(1.5)))
    }
    fn best(&mut self, ways: &[Way], costs: &[f64]) -> Option<(usize, Hold, f64, f64)> {
        let (mut best, mut least) = (None, f64::INFINITY);
        for &w in &order_by(costs) {
            let (c, looks) = (&ways[w as usize], costs[w as usize]);
            if looks >= least { break; }
            let holds = &self.tasks[c.task].holds;
            // Cheap to ask, and mostly the end of it. What the view hides takes far longer.
            if !holds.iter().any(|&hold| !self.blocked(c, hold) && (best.is_some() || self.clears(c, hold, f64::INFINITY).is_some())) { continue; }
            let cost = looks + self.hides(c, least - looks);
            for &hold in holds {
                if cost + hold.cost >= least { break; }
                if let Some((clip, more)) = self.clears(c, hold, least - cost - hold.cost) { least = cost + hold.cost + more; best = Some((w as usize, hold, clip, least)); }
            }
        }
        best
    }
}
/// How far a hand has to move out, or in, so that its skin just lies on the model. The balls only tell this to 2 mm, and where a finger comes
/// aslant its lowest point is not the one that touches. A pressing fingertip gives way a little.
fn lift(h: &Hand, grip: u32, task: &Task, turn: &Turn, side: f64, z: V3, at: V3, hold: Hold) -> f64 {
    let (Some(space), p) = (task.space, h.rig.pose(h, grip, 0.0, STAGES[hold.stage])) else { return 0.0 };
    let balls: Vec<V3> = h.pads.iter().map(|q| add(at, scale(turned(turn, side, put(&p, q.bone, q.inside)), h.scale))).collect();
    let (mut up, apart) = if grip == PRESS { (-2.0, -0.2) } else { (hold.depth.max(-8.0), 0.5) };
    // Around something thin a hand that moves out too far would cut in with its bent fingers, so the best place counts, not the last.
    let mut best = (f64::INFINITY, up);
    for _ in 0..8 {
        let lack = balls.iter().fold(0f64, |a, q| a.max(TIP_BALL * h.scale + apart - space.air(mad(*q, z, up))));
        if lack < best.0 { best = (lack, up); }
        if lack < 0.05 { break; }
        up += lack;
    }
    best.1
}

/// The best way to hold with one grip. IO in: 0 eye, 3 look, 6 up, 9 height of the desk, 10 aspect, 11 is there a place, 12 place on
/// the part, 15 its normal, 18 is there a hand, 19 its side, 20 its turn, 29 does the mechanism run. `place`: matrix of the part.
/// IO out: 0 turn, 9 side, 10 out of the model, 13 from the place to the hand, 16 curl, 17 gap, 18 clip, 19 cost, 20 end of the knob or -1,
/// 21 place on the part, 24 forearm in the hand. 27 places asked for their air, also when no way is free and it returns 0.
#[no_mangle]
pub unsafe extern "C" fn hand_plan(part: usize, grip: u32, place: *const f32) -> u32 {
    let Some(h) = hand() else { return 0 };
    let (eye, look, up) = (io3(0), io3(3), io3(6));
    let right = norm(cross(up, look));
    let now = if IO[18] != 0.0 { Some((IO[19], [io3(20), io3(23), io3(26)])) } else { None };
    let s = Scene { eye, look, up, right, top: cross(look, right), ground: IO[9], aspect: IO[10], now };
    let (hit, runs, grip) = (IO[11] != 0.0, IO[29] != 0.0, grip & 3);
    let mut spot = Spot { part, local: io3(12), normal: io3(15), place: &*(place as *const M4), eye, up, runs };
    let both: &[End] = if crate::scene::PARTS[part].motion.degrees != 0.0 { ends(part) } else { &[] };
    // Who grabs a crank beside its knob does not mean the knob.
    let knob = grip == PINCH && both.iter().any(|e| if hit { e.holds(spot.local) } else { e.knob });
    let tasks: Vec<Task> = if knob { both.iter().filter(|e| e.knob).map(|e| knob_task(h, part, e, runs)).collect() } else if hit {
        match grip { WRAP => wrap_tasks(h, &spot), PALM => vec![palm_task(h, &spot)], _ => vec![spot_task(h, grip, &spot)] }
    } else { both.iter().map(|e| { spot.local = e.end; spot.normal = e.z; spot_task(h, grip, &spot) }).collect() };
    let (mut ways, mut costs) = (Vec::new(), Vec::new());
    for (i, t) in tasks.iter().enumerate() { approaches(h, i, t, &s, &mut ways, &mut costs); }

    let half = sin(HALF_VIEW) / cos(HALF_VIEW);
    let seen = sight(eye, look, right, s.top, h.radius, h.low);
    let mut spots: Vec<[f64; 4]> = seen.iter().map(|q| [q[0], q[1], q[2], HIDES_MODEL / seen.len() as f64]).collect();
    for i in 0..12 { for j in 0..8 { spots.push([(i as f64 - 5.5) / 6.0 * half * s.aspect, (j as f64 - 3.5) / 4.0 * half, f64::INFINITY, HIDES_PICTURE / 96.0]); } }
    let spots: Vec<_> = order_by(&spots.iter().map(|q| q[0]).collect::<Vec<_>>()).iter().map(|&i| spots[i as usize]).collect();
    let mut q = Search {
        h, s: &s, tasks: &tasks, at: Vec::new(), blockers: Vec::with_capacity(BLOCKERS + 1), us: spots.iter().map(|q| q[0]).collect(),
        taken: vec![false; spots.len()], spots, asked: Cell::new(0),
    };
    let best = q.best(&ways, &costs);
    IO[27] = q.asked.get() as f64;
    let Some((w, hold, clip, cost)) = best else { return 0 };
    let (c, t) = (&ways[w], &tasks[ways[w].task]);
    let (contact, arm) = { let f = h.form(grip); (f.contact, f.arm) };
    let mut out = sub(scale(c.z, -(hold.depth + c.low)), scale(turned(&c.turn, c.side, contact), h.scale));
    if grip == PINCH { out = scale(c.z, -(hold.depth + c.low)); } else {
        out = mad(out, c.z, lift(h, grip, t, &c.turn, c.side, c.z, add(t.path[0], out), hold));
    }
    let end = t.knob.map_or(-1.0, |k| if both[0].knob && both[0].z == k.z { 0.0 } else { 1.0 });
    for k in 0..3 {
        IO[k * 3..k * 3 + 3].copy_from_slice(&c.turn[k]);
        IO[10 + k] = c.z[k]; IO[13 + k] = out[k]; IO[21 + k] = t.local[k]; IO[24 + k] = arm[k];
    }
    IO[9] = c.side;
    IO[16..21].copy_from_slice(&[if grip == PINCH { h.curls[hold.stage] } else { STAGES[hold.stage] }, c.gap, clip, cost, end]);
    1
}
