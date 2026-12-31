//! The hand as joints: every bone keeps its length, and every finger closes by itself until it touches the model.
//!
//! Four grips. A pinch comes from the key poses of hand_mesh.json. The three others are joint angles, given here.
use crate::{grip::ends, hand::*, io3, math::*, plan::*, space::around, view, view_mut, IO};
use alloc::vec::Vec;

pub const PINCH: u32 = 0; // thumb and index finger on a knob or a spot
pub const WRAP: u32 = 1; // palm and all fingers around a handle or a body
pub const PRESS: u32 = 2; // the index finger on a button
pub const PALM: u32 = 3; // the open hand on a flat side

pub const KEYS: usize = 18; // key poses: 3 curls × 6 gaps
/// The wrist carries the forearm, the thumb and four fingers with three bones each.
const PARENT: [usize; BONES] = [0, 0, 0, 2, 3, 0, 5, 6, 0, 8, 9, 0, 11, 12, 0, 14, 15];
const FIRST: [usize; 5] = [2, 5, 8, 11, 14]; // thumb, index, middle, ring, little finger
/// How far a hand is closed before it moves in. The last one lets a wrap into narrow places.
pub const STAGES: [f64; 3] = [0.0, 0.18, 0.36];
/// Curl of free fingers that touch nothing during a pinch: a resting hand folds more toward the little finger.
const RELAXED: [f64; 5] = [0.0, 0.0, 0.32, 0.42, 0.50];
const SKIN: f64 = 0.45; // mm between skin and model that count as touching (0.3 to 0.8: the room is known to about 0.3 mm)
const APART: f64 = 1.2; // mm that the free fingers of a pinch keep, because nothing there is meant to be touched (0.8 to 2)
const OVER_DESK: f64 = 1.0; // mm that closing fingers stay above the desk
const FINE: f64 = 0.8; // mm; the shortest step of a fingertip while it closes

/// Degrees, open and closed. Finger: spread to the thumb, twist, bend of its three joints. Thumb: out, down, roll, bend of the last two, lean.
struct Angles { thumb: [[f64; 6]; 2], fingers: [[[f64; 5]; 2]; 4], wrist: f64 }
const ANGLES: [Angles; 3] = [
    Angles { // wrap
        thumb: [[46.0, 46.0, -62.0, 4.0, 4.0, 0.0], [20.0, 66.0, -84.0, 34.0, 48.0, 0.0]],
        fingers: [[[4.0, 0.0, 10.0, 16.0, 8.0], [0.0, 2.0, 82.0, 100.0, 62.0]], [[0.0, 0.0, 10.0, 16.0, 8.0], [0.0, 0.0, 85.0, 102.0, 64.0]],
            [[-4.0, -1.0, 10.0, 16.0, 8.0], [-1.0, -1.0, 85.0, 102.0, 62.0]], [[-9.0, -4.0, 10.0, 16.0, 8.0], [-3.0, -4.0, 84.0, 98.0, 60.0]]],
        wrist: -24.0,
    },
    Angles { // press
        thumb: [[24.0, 50.0, -74.0, 26.0, 34.0, 0.0]; 2],
        fingers: [[[1.0, 0.0, 30.0, 24.0, 12.0]; 2], [[-1.0, 0.0, 64.0, 82.0, 38.0]; 2], [[-3.0, -1.0, 70.0, 86.0, 40.0]; 2], [[-7.0, -4.0, 70.0, 84.0, 38.0]; 2]],
        wrist: -30.0,
    },
    Angles { // palm
        thumb: [[52.0, -4.0, -32.0, 2.0, 0.0, 0.0]; 2],
        fingers: [[[7.0, 0.0, -6.0, 4.0, 2.0], [5.0, 0.0, 26.0, 30.0, 18.0]], [[0.0, 0.0, -6.0, 4.0, 2.0], [0.0, 0.0, 26.0, 30.0, 18.0]],
            [[-7.0, -2.0, -6.0, 4.0, 2.0], [-5.0, -2.0, 26.0, 30.0, 18.0]], [[-16.0, -5.0, -6.0, 4.0, 2.0], [-12.0, -5.0, 26.0, 30.0, 18.0]]],
        wrist: -62.0,
    },
];

pub type Posed = [(Quat, V3); BONES]; // turn and shift of every bone from the sculpted hand
#[inline(always)]
pub fn put(p: &Posed, bone: usize, at: V3) -> V3 { add(qrot(p[bone].0, at), p[bone].1) }

pub struct Rig { pub joint: [V3; BONES], pub rest: [Quat; BONES], keys: [[Quat; BONES]; KEYS], root: [(V3, Quat); KEYS] }

fn quat_of(m: &[f32]) -> Quat {
    let a = |r: usize, c: usize| m[c * 3 + r] as f64;
    let t = a(0, 0) + a(1, 1) + a(2, 2);
    if t > 0.0 { return qnorm([t + 1.0, a(2, 1) - a(1, 2), a(0, 2) - a(2, 0), a(1, 0) - a(0, 1)]); }
    let i = if a(0, 0) > a(1, 1) && a(0, 0) > a(2, 2) { 0 } else if a(1, 1) > a(2, 2) { 1 } else { 2 };
    let (j, k) = ((i + 1) % 3, (i + 2) % 3);
    let mut q = [a(k, j) - a(j, k), 0.0, 0.0, 0.0];
    q[1 + i] = 1.0 + a(i, i) - a(j, j) - a(k, k);
    q[1 + j] = a(j, i) + a(i, j);
    q[1 + k] = a(k, i) + a(i, k);
    qnorm(q)
}
fn qdot(a: Quat, b: Quat) -> f64 { a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3] }
fn blend(list: impl Iterator<Item = (Quat, f64)>) -> Quat {
    let (mut sum, mut first) = ([0.0; 4], None);
    for (q, w) in list {
        let s = if qdot(*first.get_or_insert(q), q) < 0.0 { -w } else { w };
        for k in 0..4 { sum[k] += q[k] * s; }
    }
    qnorm(sum)
}

/// Where a finger has room to close.
struct Reach<'a> { turn: Turn, side: f64, at: V3, scale: f64, air: &'a dyn Fn(V3) -> f64 }

impl Rig {
    pub fn new(poses: &[f32], joint: [V3; BONES], rest: [Quat; BONES]) -> Self {
        let one = [1.0, 0.0, 0.0, 0.0];
        let (mut keys, mut root) = ([[one; BONES]; KEYS], [([0.0; 3], one); KEYS]);
        for k in 0..KEYS {
            let m = &poses[k * BONES * 12..];
            let q: [Quat; BONES] = core::array::from_fn(|b| quat_of(&m[b * 12..b * 12 + 9]));
            for b in 1..BONES { keys[k][b] = qmul(conj(q[PARENT[b]]), q[b]); }
            root[k] = ([m[9] as f64, m[10] as f64, m[11] as f64], q[0]);
        }
        Rig { joint, rest, keys, root }
    }
    /// Turn of a bone against its parent, both seen from the sculpted hand.
    fn local(&self, h: &Hand, grip: u32, gap: f64, b: usize, curl: f64) -> Quat {
        if grip == PINCH {
            let (curls, gaps) = (between(&h.curls, if b < FIRST[2] { 0.0 } else { curl }), between(&h.gaps, gap));
            return blend(curls.iter().flat_map(|&(c, w)| gaps.iter().map(move |&(g, u)| (c * 6 + g, w * u))).filter(|x| x.1 > 0.0).map(|(k, w)| (self.keys[k][b], w)));
        }
        let (a, x, y, z) = (&ANGLES[grip as usize - 1], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        // Bending is a negative turn around the axis across the finger.
        let bend = |d: f64| by(x, -d);
        let rel = if b == 1 { qmul(by(x, a.wrist), by(z, 180.0)) } else {
            let (f, j) = ((b - 2) / 3, (b - 2) % 3);
            if f == 0 {
                let t = |k: usize| a.thumb[0][k] + (a.thumb[1][k] - a.thumb[0][k]) * curl;
                match j { 0 => qmul(qmul(by(z, t(0)), bend(t(1))), by(y, t(2))), 1 => qmul(by(z, t(5)), bend(t(3))), _ => bend(t(4)) }
            } else {
                let t = |k: usize| a.fingers[f - 1][0][k] + (a.fingers[f - 1][1][k] - a.fingers[f - 1][0][k]) * curl;
                match j { 0 => qmul(qmul(by(z, t(0)), by(y, t(1))), bend(t(2))), _ => bend(t(2 + j)) }
            }
        };
        qmul(qmul(self.rest[PARENT[b]], rel), conj(self.rest[b]))
    }
    fn bone(&self, h: &Hand, grip: u32, gap: f64, out: &mut Posed, b: usize, curl: f64) {
        let parent = out[PARENT[b]];
        let q = qmul(parent.0, self.local(h, grip, gap, b, curl));
        out[b] = (q, sub(put(out, PARENT[b], self.joint[b]), qrot(q, self.joint[b])));
    }
    pub fn pose(&self, h: &Hand, grip: u32, gap: f64, curl: f64) -> Posed { self.pose_each(h, grip, gap, &[curl; BONES]) }
    fn pose_each(&self, h: &Hand, grip: u32, gap: f64, curls: &[f64; BONES]) -> Posed {
        let mut out: Posed = [([1.0, 0.0, 0.0, 0.0], [0.0; 3]); BONES];
        if grip == PINCH {
            let gaps = between(&h.gaps, gap);
            out[0] = (blend(gaps.iter().map(|&(g, u)| (self.root[g].1, u))), gaps.iter().fold([0.0; 3], |a, &(g, u)| mad(a, self.root[g].0, u)));
        }
        for b in 1..BONES { self.bone(h, grip, gap, &mut out, b, curls[b]); }
        out
    }
    /// Closes the fingers from `curls` until they touch. A joint whose bone touches stops, the ones after it go on.
    /// Every step is as long as the air allows, so nothing thin gets skipped. Returns the fingers that touch, one bit each.
    fn close(&self, h: &Hand, grip: u32, gap: f64, to: &Reach, curls: &mut [f64; BONES]) -> u32 {
        let fingers = match grip { PINCH => 2..5, WRAP => 0..5, PALM => 1..5, _ => 0..0 };
        let (start, skin) = (*curls, if grip == PINCH { APART } else { SKIN });
        let mut p = self.pose_each(h, grip, gap, curls);
        let (mut touch, mut most) = (0, 0f64);
        for f in fingers.clone() {
            // A free finger of a pinch folds no further than a resting one, touch or not. So it moves smoothly while a crank goes round.
            let (first, most_closed) = (FIRST[f], if grip == PINCH { RELAXED[f].max(start[FIRST[f]]) } else { 1.0 });
            let pads: Vec<&Pad> = h.pads.iter().filter(|q| q.bone >= first && q.bone < first + 3).collect();
            let lengths = [len(sub(self.joint[first + 1], self.joint[first])), len(sub(self.joint[first + 2], self.joint[first + 1])), 26.0];
            // Sets the joints from `k` on and tells the least air, and at which joint.
            let least = |p: &mut Posed, k: usize, c: f64| {
                for b in first + k..first + 3 { self.bone(h, grip, gap, p, b, c); }
                pads.iter().filter(|q| q.bone >= first + k).fold((f64::INFINITY, k), |a, q| {
                    let air = (to.air)(mad(to.at, turned(&to.turn, to.side, put(p, q.bone, q.inside)), to.scale)) - TIP_BALL * to.scale;
                    if air < a.0 { (air, q.bone - first) } else { a }
                })
            };
            let mut k = 0;
            let mut c = start[first];
            // Something moved in: open to where there is room, or most of it. A thumb may spread a little further than its open pose.
            let (widest, mut free) = (if f == 0 { -0.5 } else { 0.0 }, (least(&mut p, 0, c).0, c));
            let mut open = c;
            while free.0 <= skin && open > widest {
                open = (open - 1.0 / 16.0).max(widest);
                let air = least(&mut p, 0, open).0;
                if air > free.0 { free = (air, open); }
            }
            c = free.1;
            for b in first..first + 3 { curls[b] = c; }
            while k < 3 {
                let speed = (k..3).fold(1.0, |s, j| {
                    let (a, b) = (self.local(h, grip, gap, first + j, 0.0), self.local(h, grip, gap, first + j, 1.0));
                    s + 2.4 * acos(qdot(a, b).abs().min(1.0)) * lengths[j..].iter().sum::<f64>() * to.scale
                });
                let (mut air, mut at) = least(&mut p, k, c);
                while air > skin && c < most_closed {
                    let next = (c + (air - skin).max(FINE) / speed).min(most_closed);
                    let new = least(&mut p, k, next);
                    if new.0 <= 0.0 { least(&mut p, k, c); at = new.1; air = 0.0; break; } // one step back
                    c = next;
                    (air, at) = new;
                }
                for b in first + k..first + 3 { curls[b] = c; }
                if air > skin { break; }
                touch |= 1 << f;
                k = at + 1;
            }
            if touch >> f & 1 == 1 { most = most.max(curls[first]); }
        }
        // Fingers that find nothing follow the others. Their way there was free.
        for f in fingers {
            if touch >> f & 1 == 1 { continue; }
            let c = match grip { PINCH => RELAXED[f], WRAP => if touch == 0 { 0.5 } else { most + 0.08 }, _ => 0.12 };
            for b in FIRST[f]..FIRST[f] + 3 { curls[b] = c.min(curls[b]).max(start[b]); }
        }
        touch
    }
}

/// What a grip looks like before it closes: where it touches, and its axes there (x across, y to the fingers, z out of the model).
pub struct Form { pub contact: V3, pub frame: Turn, pub feel: Vec<[f32; 3]>, pub face: V3, pub arm: V3 }
impl Form {
    pub fn new(h: &Hand, grip: u32) -> Self {
        if grip == PINCH { return Form { contact: [0.0; 3], frame: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], feel: Vec::new(), face: [-0.9, 0.27, 0.32], arm: h.arm }; }
        let (r, p) = (&h.rig, h.rig.pose(h, grip, 0.0, 0.0));
        let palm = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|e| qrot(r.rest[0], e));
        // The pulp of a pressing finger leans to its tip.
        let tip = qrot(qmul(p[INDEX_TIP].0, r.rest[INDEX_TIP]), [0.0, -0.62, 0.78]);
        let z = if grip == PRESS { norm(tip) } else { palm[2] };
        let y = norm(mad(palm[1], z, -dot(palm[1], z)));
        let frame = [cross(y, z), y, z];
        let seen = |q: V3| { let d = sub(q, r.joint[0]); [dot(d, frame[0]), dot(d, frame[1]), dot(d, frame[2])] };
        let lies = |q: &Pad, s: V3| match grip { PRESS => q.bone == INDEX_TIP, WRAP => q.bone == 0 && s[1] > 48.0 && s[1] < 86.0, _ => q.bone != 1 && s[1] > 8.0 };
        let on: Vec<V3> = h.pads.iter().map(|q| (q, put(&p, q.bone, q.skin))).filter(|(q, s)| lies(q, seen(*s))).map(|(_, s)| s).collect();
        let deep = on.iter().copied().reduce(|a, b| if dot(b, z) < dot(a, z) { b } else { a }).unwrap_or([0.0; 3]);
        let middle = match grip { WRAP => [3.0, 66.0], _ => [4.0, 52.0] }; // mm from the wrist, across and along the palm
        let contact = if grip == PRESS { deep } else {
            add(r.joint[0], add(add(scale(frame[0], middle[0]), scale(frame[1], middle[1])), scale(z, seen(deep)[2])))
        };
        // From here a grip is best seen, in its own axes.
        let look: V3 = match grip { WRAP => [-0.50, -0.10, 0.86], PRESS => [-0.62, 0.10, 0.78], _ => [-0.25, -0.15, 0.96] };
        let face = [0, 1, 2].map(|k| frame[0][k] * look[0] + frame[1][k] * look[1] + frame[2][k] * look[2]);
        Form { contact, frame, feel: on.iter().map(|q| f3(sub(*q, contact))).collect(), face, arm: qrot(p[1].0, h.arm) }
    }
}

/// The hand for one picture. `mats`: 12 floats per bone, columns first. `curl`: how far it was closed on the way in.
/// `close` 0 to 1: how much of the way to the touch the fingers have gone. `place`: turn (9), side, place of the hand in the axes of
/// the resting model. `held` and `end`: the knob that a pinch turns, or -1. Returns the fingers that touch, thumb first, one bit each.
/// IO in: 0 where the knob is now, 3 up, 6 height of the desk. IO out: 17 curls.
#[no_mangle]
pub unsafe extern "C" fn hand_pose(grip: u32, gap: f64, curl: f64, close: f64, place: *const f64, held: i32, end: i32, mats: *mut f32) -> u32 {
    let Some(h) = hand() else { return 0 };
    let (grip, mut curls, mut touch) = (grip & 3, [curl; BONES], 0);
    if close > 0.0 {
        let t = view(place, 13);
        let v = |k: usize| [t[k], t[k + 1], t[k + 2]];
        let knob = if grip == PINCH && held >= 0 && end >= 0 { Some(ends(held as usize)[end as usize & 1]) } else { None };
        let (space, own) = (around(if knob.is_some() { held } else { -1 }, h.radius), knob.and_then(|e| crate::grip::around_knob(held as usize, &e)));
        // The knob goes round its axis with the hand, everything else of its part is in `own`, which starts at the resting place.
        let (here, up, desk) = (io3(0), io3(3), IO[6] + OVER_DESK);
        let air = |q: V3| {
            let mut a = space.map_or(f64::INFINITY, |s| s.air(q)).min(dot(q, up) - desk);
            if let Some(e) = &knob {
                let d = sub(q, here);
                a = a.min(e.air(d));
                if let Some(o) = own { a = a.min(o.air(add(e.end, d))); }
            }
            a
        };
        let to = Reach { turn: [v(0), v(3), v(6)], side: t[9], at: v(10), scale: h.scale, air: &air };
        touch = h.rig.close(h, grip, gap, &to, &mut curls);
        for c in &mut curls { *c = curl + (*c - curl) * close.min(1.0); }
    }
    let p = h.rig.pose_each(h, grip, gap, &curls);
    for (o, (q, t)) in view_mut(mats, BONES * 12).chunks_exact_mut(12).zip(&p) {
        for (c, e) in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].into_iter().enumerate() { o[c * 3..c * 3 + 3].copy_from_slice(&f3(qrot(*q, e))); }
        o[9..].copy_from_slice(&f3(*t));
    }
    IO[..BONES].copy_from_slice(&curls);
    touch
}
