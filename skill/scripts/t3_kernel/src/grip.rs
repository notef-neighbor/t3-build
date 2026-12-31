//! What there is to hold: knobs, places near a rim, spots under the pointer, bodies for the whole hand.
use crate::{hand::*, math::*, rig::*, scene::*, space::*, IO};
use alloc::{boxed::Box, vec, vec::Vec};

const WIDEST: f64 = 34.0; // mm; what is wider does not fit between thumb and index finger
const BULGE: f64 = 2.0; // mm; the balls of the hand reach so far out of its skin. `lift` in plan.rs settles what lies on the model
const STOPS: usize = 14; // places along the way of the contact point that get checked

#[derive(Clone, Copy, Default)]
pub struct End { pub knob: bool, pub end: V3, pub z: V3, pub wide: f64, pub length: f64, pub aside: f64 }
impl End {
    /// Whether a place on the part belongs to the knob.
    pub fn holds(&self, at: V3) -> bool {
        let d = sub(at, self.end);
        self.knob && -dot(d, self.z) < self.length && len(cross(d, self.z)) < self.wide / 2.0 + 1.0
    }
    /// Air around the knob itself, seen from its free end.
    pub fn air(&self, d: V3) -> f64 {
        let (h, r) = (dot(d, self.z), len(cross(d, self.z)));
        let (a, b) = (r - self.wide / 2.0, h.max(-h - self.length));
        if a < 0.0 && b < 0.0 { a.max(b) } else { let (a, b) = (a.max(0.0), b.max(0.0)); sqrt(a * a + b * b) }
    }
}
/// Both ends of a turning part along its axis: a knob for two fingers, or a place near the rim to push.
fn grip_ends(p: &Part) -> [End; 2] {
    let (axis, pivot, n) = (norm(p.motion.axis), p.motion.pivot, p.v.len() / 3);
    [1.0, -1.0].map(|sign| {
        let z = scale(axis, sign);
        let (e1, e2) = plane_basis(z);
        let high = |q: V3| dot(sub(q, pivot), z);
        let all = || (0..n as u32).map(|i| p.at(i));
        let top = all().fold(f64::NEG_INFINITY, |a, q| a.max(high(q)));
        let cap = || all().filter(|q| high(*q) > top - 3.0);
        let middle = |e: V3| { let (a, b) = cap().fold((f64::INFINITY, f64::NEG_INFINITY), |s, q| (s.0.min(dot(q, e)), s.1.max(dot(q, e)))); (a + b) / 2.0 };
        let end = add(add(scale(e1, middle(e1)), scale(e2, middle(e2))), scale(z, top + dot(pivot, z)));
        let off = |q: V3| { let d = sub(q, end); let (a, b) = (dot(d, e1), dot(d, e2)); sqrt(a * a + b * b) };
        let shoulder = cap().fold(0f64, |a, q| a.max(off(q))) * 1.35 + 1.5;
        let low = all().fold(f64::INFINITY, |a, q| a.min(high(q)));
        let length = top - all().filter(|q| off(*q) > shoulder).fold(low, |a, q| a.max(high(q)));
        let wide = 2.0 * all().filter(|q| high(*q) > top - length.min(14.0) + 0.01).fold(0f64, |a, q| a.max(off(q)));
        let aside = len(cross(sub(end, pivot), z));
        if wide <= WIDEST && length >= 4.0 && aside >= 2.0 { return End { knob: true, end, z, wide, length, aside }; }
        let rim = |q: V3| len(cross(sub(q, pivot), z));
        let far = cap().reduce(|a, q| if rim(q) > rim(a) { q } else { a }).unwrap_or(end);
        let d = sub(far, pivot);
        let radial = sub(d, scale(z, dot(d, z)));
        let reach = len(radial);
        End { knob: false, end: sub(far, scale(norm(radial), (reach * 0.4).min(5.0))), z, wide: 12.0, length: 0.0, aside: reach }
    })
}
static mut ENDS: Vec<(usize, Box<[End; 2]>)> = Vec::new();
pub unsafe fn ends(i: usize) -> &'static [End; 2] {
    let k = ENDS.iter().position(|e| e.0 == i).unwrap_or_else(|| { ENDS.push((i, Box::new(grip_ends(&PARTS[i])))); ENDS.len() - 1 });
    &ENDS[k].1
}
/// Bit 0 and 1: a knob at either end. IO[0]: how far the first end lies from the axis.
#[no_mangle]
pub unsafe extern "C" fn hand_ends(i: usize) -> u32 { let e = ends(i); IO[0] = e[0].aside; e[0].knob as u32 | (e[1].knob as u32) << 1 }

static mut AROUND: Vec<(usize, V3, Option<Box<Space>>)> = Vec::new();
pub unsafe fn forget() { AROUND = Vec::new(); ENDS = Vec::new(); }
/// What else of the crank goes round the knob while the hand holds it. Made once per knob.
pub unsafe fn around_knob(i: usize, e: &End) -> Option<&'static Space> {
    let k = AROUND.iter().position(|a| a.0 == i && a.1 == e.z).unwrap_or_else(|| {
        let made = Space::new(|out| {
            let mut rings = Rings::new(e.end, e.z, 1.5);
            surface_points(&PARTS[i], 1.5, |p| {
                let d = sub(p, e.end);
                if -dot(d, e.z) > e.length || len(cross(d, e.z)) > e.wide / 2.0 + 0.8 { rings.add(p, out); }
            });
        }, |_, _| (), 1.5);
        AROUND.push((i, e.z, made.map(Box::new)));
        AROUND.len() - 1
    });
    AROUND[k].2.as_deref()
}

/// One thing to hold. `arms`: where the forearm may leave; empty for all around.
pub struct Task {
    pub grip: u32, pub knob: Option<End>, pub local: V3, pub path: Vec<V3>, pub axes: Vec<(V3, f64)>, pub arms: Vec<(V3, f64)>,
    pub rolls: &'static [f64], pub pitches: &'static [f64], pub holds: Vec<Hold>, pub tip_margin: f64, pub space: Option<&'static Space>, pub own: Option<&'static Space>,
}
/// How deep the hand goes, how far it is closed, and what both cost.
#[derive(Clone, Copy)]
pub struct Hold { pub depth: f64, pub stage: usize, pub cost: f64 }
/// All pairs of depth and closing, the cheapest first.
fn holds(close: [f64; 3], depths: impl Iterator<Item = (f64, f64)>) -> Vec<Hold> {
    let all: Vec<_> = depths.flat_map(|(depth, cost)| [0, 1, 2].map(|stage| Hold { depth, stage, cost: cost + 0.2 * close[stage] })).collect();
    order_by(&all.iter().map(|h| h.cost).collect::<Vec<_>>()).iter().map(|&i| all[i as usize]).collect()
}
/// The way a point of a part goes while the mechanism runs. A loose part stays where it is held.
unsafe fn way(part: usize, local: V3, runs: bool) -> Vec<V3> {
    let m = &PARTS[part].motion;
    if !runs || !m.moves { return vec![local]; }
    let turns = (360.0 / (if m.degrees == 0.0 { 360.0 } else { m.degrees.abs() }).max(1.0)).min(1.0);
    (0..STOPS).map(|i| mat_pt(&m.at(i as f64 / STOPS as f64 * turns), local)).collect()
}
pub unsafe fn knob_task(h: &Hand, i: usize, e: &End, runs: bool) -> Task {
    let deep = (e.length * 0.5).min(6.0);
    Task {
        grip: PINCH, knob: Some(*e), local: e.end, path: way(i, e.end, runs), axes: vec![(e.z, 0.0)], arms: Vec::new(),
        rolls: &[0.0, -15.0, 15.0, -30.0, 30.0], pitches: &[0.0, 12.0, 24.0, -12.0],
        holds: holds(h.curls, [1.0, 0.8, 0.6, 0.45, 0.3].into_iter().map(|f| ((deep * f).max(2.0), (1.0 - f) * 0.35))),
        tip_margin: 1.0, space: around(i as i32, h.radius), own: around_knob(i, e),
    }
}
/// The place on a part that is meant, and who looks at it.
pub struct Spot<'a> { pub part: usize, pub local: V3, pub normal: V3, pub place: &'a M4, pub eye: V3, pub up: V3, pub runs: bool }
impl Spot<'_> {
    fn here(&self) -> V3 { mat_pt(self.place, self.local) }
    /// Out of the surface, on the side of the camera.
    fn out(&self) -> (V3, V3) {
        let look = norm(sub(self.eye, self.here()));
        let out = rot_of(self.place, self.normal);
        (if dot(out, look) < 0.0 { scale(out, -1.0) } else { out }, look)
    }
}
/// Fingertips on a surface. They may also come from above or from the side of the camera, and stop a little earlier.
/// A pressing finger comes the same way, but closer to straight on.
pub unsafe fn spot_task(h: &Hand, grip: u32, s: &Spot) -> Task {
    let (n, look) = s.out();
    let lean = |z: V3| (z, if grip == PRESS { 1.6 } else { 0.8 } * (1.0 - dot(z, n)));
    let mut axes: Vec<_> = [n, norm(mad(n, s.up, 0.7)), norm(mad(n, look, 0.7)), s.up, look].into_iter().map(lean).collect();
    if grip == PRESS { axes.truncate(3); }
    let m = &PARTS[s.part].motion;
    if s.runs && m.degrees != 0.0 && grip == PINCH { let a = norm(m.axis); axes.push(lean(a)); axes.push(lean(scale(a, -1.0))); }
    let mut path = way(s.part, s.local, s.runs);
    path[0] = s.here();
    let close = if grip == PINCH { h.curls } else { STAGES };
    Task {
        grip, knob: None, local: s.local, path, axes, arms: Vec::new(), rolls: &[0.0, -20.0, 20.0], pitches: if grip == PRESS { &[0.0, 15.0, -15.0] } else { &[0.0] },
        holds: holds(close, [0.0, 2.0, 4.0, 7.0, 12.0, 20.0, 34.0, 52.0].into_iter().map(|l| (-l, 0.12 * l))), tip_margin: -0.6, space: around(-1, h.radius), own: None,
    }
}
/// The open hand on a flat side.
pub unsafe fn palm_task(h: &Hand, s: &Spot) -> Task {
    let (n, _) = s.out();
    Task {
        grip: PALM, knob: None, local: s.local, path: vec![s.here()], axes: vec![(n, 0.0)], arms: Vec::new(), rolls: &[0.0], pitches: &[0.0, 8.0],
        holds: holds(STAGES, [0.0, 1.0, 2.0, 4.0].into_iter().map(|l| (-l, 0.3 * l))), tip_margin: -BULGE, space: around(-1, h.radius), own: None,
    }
}

/// The body that a loose part belongs to: the line through its middle along which it is slimmest.
struct Body { middle: V3, axis: V3, half: f64, girth: f64 }
unsafe fn body() -> Option<Body> {
    let corners = || PARTS.iter().filter(|p| p.real()).flat_map(|p| (0..p.v.len() as u32 / 3).map(|i| p.at(i)));
    [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]].into_iter().filter_map(|axis| {
        let (e1, e2) = plane_basis(axis);
        let span = [e1, e2, axis].map(|e| corners().fold((f64::INFINITY, f64::NEG_INFINITY), |s, q| (s.0.min(dot(q, e)), s.1.max(dot(q, e)))));
        if span[0].0 > span[0].1 { return None; }
        let mid = span.map(|s| (s.0 + s.1) / 2.0);
        let middle = add(add(scale(e1, mid[0]), scale(e2, mid[1])), scale(axis, mid[2]));
        let girth = corners().fold(0f64, |a, q| a.max(len(cross(sub(q, middle), axis))));
        Some(Body { middle, axis, half: (span[2].1 - span[2].0) / 2.0, girth })
    }).reduce(|a, b| if b.girth < a.girth { b } else { a })
}
/// Which grip fits a loose part, by its size alone. A part of a running mechanism is pinched.
#[no_mangle]
pub unsafe extern "C" fn hand_suggest(part: usize, runs: u32) -> u32 {
    if runs != 0 && PARTS[part].motion.moves { return PINCH; }
    let (Some(b), Some(h)) = (body(), hand()) else { return PINCH };
    let (long, girth) = (2.0 * b.half / h.scale, 2.0 * b.girth / h.scale); // as a life-size hand feels it
    if long < 55.0 || girth < 14.0 { PINCH } else if girth <= 84.0 { WRAP } else if girth >= 95.0 { PALM } else { PINCH }
}
/// The whole hand around a body, from twelve sides, at the place that is meant or as close to it as the hand fits.
pub unsafe fn wrap_tasks(h: &Hand, s: &Spot) -> Vec<Task> {
    let (Some(b), space) = (body(), around(-1, h.radius)) else { return Vec::new() };
    let (e1, e2) = plane_basis(b.axis);
    let (n, _) = s.out();
    // Half a hand is 42 mm wide. It stays on a longer body and in the middle of a shorter one.
    let room = (b.half - 42.0 * h.scale).max(0.0);
    let meant = dot(sub(s.local, b.middle), b.axis);
    let mut out = Vec::new();
    for shift in [0.0, -14.0, 14.0, -30.0, 30.0] {
        let along = (meant + shift).clip(-room, room);
        if shift != 0.0 && room == 0.0 { break; }
        let line = mad(b.middle, b.axis, along);
        let surface = |from: V3, d: V3, far: f64| PARTS.iter().filter(|p| p.real()).filter_map(|p| p.ray(from, d, far, |_| false)).map(|h| h.t).reduce(f64::min);
        for i in 0..12 {
            let a = i as f64 * PI / 6.0;
            let d = add(scale(e1, cos(a)), scale(e2, sin(a)));
            let far = b.girth + 20.0;
            let from = mad(line, d, far);
            let Some(t) = surface(from, scale(d, -1.0), far) else { continue };
            let local = mad(from, d, -t);
            for side in [1.0, -1.0] {
                let arm = scale(cross(b.axis, d), side);
                let arms = [(0.0, 0.0), (18.0, 0.1), (-18.0, 0.1)].map(|(deg, cost)| (qrot(by(d, deg), arm), cost)).to_vec();
                // What is wide has to lie further back in the hand, so that the fingers get around it.
                let half = [-25.0, 0.0, 25.0].into_iter().filter_map(|l| surface(mad(mad(line, b.axis, l * h.scale), arm, -far), arm, far)).fold(0f64, |m, t| m.max(far - t));
                let local = mad(local, arm, -(half - 24.0 * h.scale).max(0.0));
                out.push(Task {
                    grip: WRAP, knob: None, local, path: vec![local], axes: vec![(d, 0.5 * (1.0 - dot(d, n)) + shift.abs() * 0.004)], arms,
                    rolls: &[0.0, -14.0, 14.0], pitches: &[0.0, 10.0, -10.0],
                    holds: holds(STAGES, [0.0, 1.5, 4.0, 8.0].into_iter().map(|l| (-l, 0.15 * l))), tip_margin: -BULGE, space, own: None,
                });
            }
        }
    }
    out
}
