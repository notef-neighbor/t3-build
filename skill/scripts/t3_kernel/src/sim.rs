//! The free assembly on the desk, with the numbers of `stepLivePhysics` in try.js, and poses between two recorded frames.
use crate::{io3, math::*, view, view_mut, IO};
use alloc::vec::Vec;

struct Body { mass: f64, inv_i: V3, com: V3, pos: V3, quat: Quat, vel: V3, ang: V3, hull: &'static [f32] }
static mut BODY: Option<Body> = None;
const G: f64 = 9810.0;

/// IO: mass, inverse inertia, center of mass, lift. `hull`: points from the center of mass.
#[no_mangle]
pub unsafe extern "C" fn body_open(hull: *const f32, n: usize) {
    let com = io3(4);
    BODY = Some(Body { mass: IO[0], inv_i: io3(1), com, pos: [com[0], com[1], com[2] + IO[7]], quat: [1.0, 0.0, 0.0, 0.0], vel: [0.0; 3], ang: [0.0; 3], hull: view(hull, n * 3) });
}
impl Body {
    fn push(&mut self, j: V3, r: V3) {
        self.vel = mad(self.vel, j, 1.0 / self.mass);
        let t = qrot(conj(self.quat), cross(r, j));
        self.ang = add(self.ang, qrot(self.quat, [t[0] * self.inv_i[0], t[1] * self.inv_i[1], t[2] * self.inv_i[2]]));
    }
    fn give(&self, arm: V3) -> f64 { let l = qrot(conj(self.quat), arm); l[0]*l[0]*self.inv_i[0] + l[1]*l[1]*self.inv_i[1] + l[2]*l[2]*self.inv_i[2] }
}
/// One picture. IO in: tilt in degrees, friction, bounce, grabbed (0/1), local place, target. IO out: place of the CAD origin, quaternion, pull in N,
/// hardest hit in N, largest tilt in degrees.
#[no_mangle]
pub unsafe extern "C" fn body_step(dt: f64) {
    let Some(b) = BODY.as_mut() else { return };
    let (tilt, friction, bounce, held) = (IO[0] * PI / 180.0, IO[1], IO[2], IO[3] != 0.0);
    let (local, target) = (io3(4), io3(7));
    let subs = 8; let dt = dt.min(0.033) / subs as f64;
    let (gx, gz) = (G * sin(tilt), -G * cos(tilt)); let (slow, still) = (exp(-0.35 * dt), exp(-0.9 * dt));
    let (mut pull, mut hit) = (0.0, 0f64);
    let (mut touch, mut least_up) = (Vec::<V3>::with_capacity(64), 1f64);
    for _ in 0..subs {
        b.vel[0] += gx * dt; b.vel[2] += gz * dt;
        if held {
            let r = qrot(b.quat, local); let v = add(b.vel, cross(b.ang, r));
            let mut f = sub(scale(sub(target, add(b.pos, r)), b.mass * 220.0), scale(v, b.mass * 24.0));
            let (l, cap) = (len(f), b.mass * G * 14.0); if l > cap { f = scale(f, cap / l); }
            pull = len(f) / 1e6; b.push(scale(f, dt), r);
        }
        b.vel = scale(b.vel, slow); b.ang = scale(b.ang, still); b.pos = mad(b.pos, b.vel, dt);
        let d = qmul([0.0, b.ang[0], b.ang[1], b.ang[2]], b.quat);
        b.quat = qnorm([0, 1, 2, 3].map(|k| b.quat[k] + 0.5 * d[k] * dt));
        touch.clear();
        let mut deepest = 0f64;
        for p in b.hull.chunks_exact(3) {
            let r = qrot(b.quat, [p[0] as f64, p[1] as f64, p[2] as f64]); let z = b.pos[2] + r[2];
            if z < 0.0 { touch.push(r); deepest = deepest.max(-z); }
        }
        least_up = least_up.min(1.0 - 2.0 * (b.quat[1] * b.quat[1] + b.quat[2] * b.quat[2]));
        if touch.is_empty() { continue; }
        b.pos[2] += deepest * 0.78;
        let share = 1.0 / sqrt(touch.len() as f64); let mut sum = 0.0;
        for &r in &touch {
            let v = add(b.vel, cross(b.ang, r));
            if v[2] >= 0.0 { continue; }
            let jn = -(1.0 + if v[2].abs() > 120.0 { bounce } else { 0.0 }) * v[2] / (1.0 / b.mass + b.give([r[1], -r[0], 0.0])) * share;
            sum += jn; b.push([0.0, 0.0, jn], r);
            let v = add(b.vel, cross(b.ang, r)); let l = sqrt(v[0] * v[0] + v[1] * v[1]);
            if l > 1e-3 { let d = [v[0] / l, v[1] / l, 0.0]; let jt = (-l / (1.0 / b.mass + b.give(cross(r, d))) * share).clip(-friction * jn, friction * jn); b.push(scale(d, jt), r); }
        }
        hit = hit.max(sum / dt / 1e6);
        if !held && len(b.vel) < 12.0 && len(b.ang) < 0.25 { b.vel = scale(b.vel, 0.85); b.ang = scale(b.ang, 0.82); }
    }
    let o = sub(b.pos, qrot(b.quat, b.com));
    IO[..10].copy_from_slice(&[o[0], o[1], o[2], b.quat[0], b.quat[1], b.quat[2], b.quat[3], pull, hit, acos(least_up.clip(-1.0, 1.0)) * 180.0 / PI]);
}
/// Poses of n parts between two frames (7 f32 each: place, quaternion) as matrices.
#[no_mangle]
pub unsafe extern "C" fn replay(a: *const f32, b: *const f32, n: usize, u: f64, lift: f64, out: *mut f32) {
    for ((a, b), o) in view(a, n * 7).chunks_exact(7).zip(view(b, n * 7).chunks_exact(7)).zip(view_mut(out, n * 16).chunks_exact_mut(16)) {
        let q = |s: &[f32]| [s[3] as f64, s[4] as f64, s[5] as f64, s[6] as f64];
        let mut p = [0, 1, 2].map(|k| a[k] as f64 + (b[k] - a[k]) as f64 * u); p[2] += lift;
        o.copy_from_slice(&from_pose(p, slerp(q(a), q(b), u)));
    }
}
