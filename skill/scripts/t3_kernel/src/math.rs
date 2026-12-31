//! Vectors, matrices, quaternions, and the few helpers that `alloc` would make large.
use alloc::{vec, vec::Vec};
pub type V3 = [f64; 3];
pub type M4 = [f32; 16];
/// `clamp` of core can panic with a text, and that alone brings 4 KB of number formatting.
pub trait Clip { fn clip(self, lo: Self, hi: Self) -> Self; }
impl Clip for f64 { #[inline(always)] fn clip(self, lo: f64, hi: f64) -> f64 { self.max(lo).min(hi) } }
impl Clip for f32 { #[inline(always)] fn clip(self, lo: f32, hi: f32) -> f32 { self.max(lo).min(hi) } }
pub const PI: f64 = core::f64::consts::PI;

#[cfg(target_arch = "wasm32")]
pub use web::*;
#[cfg(not(target_arch = "wasm32"))]
pub use crate::native::{acos, cbrt, ceil, cos, exp, floor, sin, sqrt, sqrtf};
#[cfg(target_arch = "wasm32")]
mod web {
// From the page: instantiate(bytes, { m: Math }). Smaller, and both sides get the same last digit.
mod libm {
    #[link(wasm_import_module = "m")]
    extern "C" {
        pub fn sin(x: f64) -> f64; pub fn cos(x: f64) -> f64; pub fn acos(x: f64) -> f64;
        pub fn cbrt(x: f64) -> f64; pub fn exp(x: f64) -> f64;
    }
}
pub fn sin(x: f64) -> f64 { unsafe { libm::sin(x) } }
pub fn cos(x: f64) -> f64 { unsafe { libm::cos(x) } }
pub fn acos(x: f64) -> f64 { unsafe { libm::acos(x) } }
pub fn cbrt(x: f64) -> f64 { unsafe { libm::cbrt(x) } }
pub fn exp(x: f64) -> f64 { unsafe { libm::exp(x) } }
// core has no stable sqrt/floor yet (core_float_math). These vector instructions fold to the scalar ones.
use core::arch::wasm32::*;
#[inline(always)] pub fn sqrt(x: f64) -> f64 { f64x2_extract_lane::<0>(f64x2_sqrt(f64x2_splat(x))) }
#[inline(always)] pub fn sqrtf(x: f32) -> f32 { f32x4_extract_lane::<0>(f32x4_sqrt(f32x4_splat(x))) }
#[inline(always)] pub fn floor(x: f64) -> f64 { f64x2_extract_lane::<0>(f64x2_floor(f64x2_splat(x))) }
#[inline(always)] pub fn ceil(x: f64) -> f64 { f64x2_extract_lane::<0>(f64x2_ceil(f64x2_splat(x))) }
}
/// As Math.round of JavaScript.
#[inline(always)] pub fn round(x: f64) -> f64 { floor(x + 0.5) }

#[inline(always)] pub fn add(a: V3, b: V3) -> V3 { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
#[inline(always)] pub fn sub(a: V3, b: V3) -> V3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
#[inline(always)] pub fn scale(a: V3, s: f64) -> V3 { [a[0] * s, a[1] * s, a[2] * s] }
#[inline(always)] pub fn dot(a: V3, b: V3) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
#[inline(always)] pub fn cross(a: V3, b: V3) -> V3 { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }
#[inline(always)] pub fn len(a: V3) -> f64 { sqrt(dot(a, a)) }
pub fn norm(a: V3) -> V3 { let l = len(a); if l == 0.0 { a } else { [a[0] / l, a[1] / l, a[2] / l] } }
#[inline(always)] pub fn mad(a: V3, b: V3, s: f64) -> V3 { [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s] }
pub fn plane_basis(axis: V3) -> (V3, V3) {
    let e1 = norm(cross(if axis[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] }, axis));
    (e1, cross(axis, e1))
}

// Quaternions: w first.
pub type Quat = [f64; 4];
pub fn qmul(a: Quat, b: Quat) -> Quat {
    [a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
     a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]]
}
/// A turn around a unit axis.
pub fn by(axis: V3, degrees: f64) -> Quat { let a = degrees * PI / 360.0; let s = sin(a); [cos(a), axis[0] * s, axis[1] * s, axis[2] * s] }
pub fn conj(q: Quat) -> Quat { [q[0], -q[1], -q[2], -q[3]] }
pub fn qnorm(q: Quat) -> Quat {
    let l = sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if l == 0.0 { q } else { [q[0]/l, q[1]/l, q[2]/l, q[3]/l] }
}
#[inline(always)]
pub fn qrot(q: Quat, v: V3) -> V3 {
    let [w, x, y, z] = q;
    let t = [2.0*(y*v[2]-z*v[1]), 2.0*(z*v[0]-x*v[2]), 2.0*(x*v[1]-y*v[0])];
    [v[0]+w*t[0]+(y*t[2]-z*t[1]), v[1]+w*t[1]+(z*t[0]-x*t[2]), v[2]+w*t[2]+(x*t[1]-y*t[0])]
}
pub fn slerp(a: Quat, b: Quat, u: f64) -> Quat {
    let d = a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3];
    let near = if d < 0.0 { -1.0 } else { 1.0 };
    let d = d.abs().min(1.0);
    let (wa, wb) = if d > 0.9995 { (1.0 - u, near * u) } else {
        let t = acos(d); let s = sin(t); (sin((1.0 - u) * t) / s, near * sin(u * t) / s)
    };
    qnorm([0, 1, 2, 3].map(|k| a[k] * wa + b[k] * wb))
}

/// Unit normal of a triangle, zero if it has no area.
pub fn face_normal(c: &[[f32; 3]; 3]) -> [f32; 3] {
    let (e, g) = ([0, 1, 2].map(|k| c[1][k] - c[0][k]), [0, 1, 2].map(|k| c[2][k] - c[0][k]));
    let a = [e[1]*g[2]-e[2]*g[1], e[2]*g[0]-e[0]*g[2], e[0]*g[1]-e[1]*g[0]];
    let l = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    if l > 0.0 { a.map(|x| x / l) } else { a }
}

/// Column-major, as WebGL wants it. Stored in f32 like the Float32Array of the page.
pub fn from_pose(p: V3, q: Quat) -> M4 {
    let [w, x, y, z] = q;
    let (x2, y2, z2) = (x + x, y + y, z + z);
    let (xx, xy, xz, yy, yz, zz, wx, wy, wz) = (x*x2, x*y2, x*z2, y*y2, y*z2, z*z2, w*x2, w*y2, w*z2);
    [1.0-(yy+zz), xy+wz, xz-wy, 0.0, xy-wz, 1.0-(xx+zz), yz+wx, 0.0, xz+wy, yz-wx, 1.0-(xx+yy), 0.0, p[0], p[1], p[2], 1.0].map(|v| v as f32)
}
pub fn translate(p: V3) -> M4 { from_pose(p, [1.0, 0.0, 0.0, 0.0]) }
pub const IDENT: M4 = [1.0,0.0,0.0,0.0, 0.0,1.0,0.0,0.0, 0.0,0.0,1.0,0.0, 0.0,0.0,0.0,1.0];
pub fn mul(a: &M4, b: &M4) -> M4 {
    let mut o = [0f32; 16];
    for c in 0..4 { for r in 0..4 {
        o[c*4+r] = (a[r] as f64*b[c*4] as f64 + a[4+r] as f64*b[c*4+1] as f64 + a[8+r] as f64*b[c*4+2] as f64 + a[12+r] as f64*b[c*4+3] as f64) as f32;
    } }
    o
}
#[inline(always)]
pub fn mat_pt(m: &M4, p: V3) -> V3 {
    [0, 1, 2].map(|r| m[r] as f64*p[0] + m[4+r] as f64*p[1] + m[8+r] as f64*p[2] + m[12+r] as f64)
}
pub fn rot_of(m: &M4, p: V3) -> V3 { [0, 1, 2].map(|r| m[r] as f64*p[0] + m[4+r] as f64*p[1] + m[8+r] as f64*p[2]) }
pub fn inv_dir(m: &M4, d: V3) -> V3 { [0, 1, 2].map(|c| m[c*4] as f64*d[0] + m[c*4+1] as f64*d[1] + m[c*4+2] as f64*d[2]) }
pub fn inv_pt(m: &M4, p: V3) -> V3 { inv_dir(m, [p[0]-m[12] as f64, p[1]-m[13] as f64, p[2]-m[14] as f64]) }

/// Indices 0..n ordered by key, equal keys in their old order (heap sort; the one of `alloc` is ten times the code).
pub fn order_by(keys: &[f64]) -> Vec<u32> {
    let mut o: Vec<u32> = (0..keys.len() as u32).collect();
    let less = |a: u32, b: u32| { let (x, y) = (keys[a as usize], keys[b as usize]); x < y || (x == y && a < b) };
    let sift = |o: &mut [u32], mut i: usize, n: usize| loop {
        let mut c = 2 * i + 1;
        if c >= n { break; }
        if c + 1 < n && less(o[c], o[c + 1]) { c += 1; }
        if !less(o[i], o[c]) { break; }
        o.swap(i, c); i = c;
    };
    let n = o.len();
    for i in (0..n / 2).rev() { sift(&mut o, i, n); }
    for end in (1..n).rev() { o.swap(0, end); sift(&mut o, 0, end); }
    o
}

/// Hash map from a whole number to the place in a list.
pub struct Table { slots: Vec<(i64, u32)>, used: usize }
const EMPTY: i64 = i64::MIN;
impl Table {
    pub fn new() -> Self { Table { slots: vec![(EMPTY, 0); 256], used: 0 } }
    fn find(slots: &[(i64, u32)], key: i64) -> usize {
        let mask = slots.len() - 1;
        let mut i = ((key as u64).wrapping_mul(0x9E3779B97F4A7C15) >> 40) as usize & mask;
        while slots[i].0 != EMPTY && slots[i].0 != key { i = (i + 1) & mask; }
        i
    }
    /// The place that is known for the key, or None after noting `place` for it.
    pub fn put(&mut self, key: i64, place: u32) -> Option<u32> {
        if self.used * 2 > self.slots.len() {
            let mut bigger = vec![(EMPTY, 0); self.slots.len() * 4];
            for &(k, v) in &self.slots { if k != EMPTY { let i = Self::find(&bigger, k); bigger[i] = (k, v); } }
            self.slots = bigger;
        }
        let i = Self::find(&self.slots, key);
        if self.slots[i].0 == key { return Some(self.slots[i].1); }
        self.slots[i] = (key, place); self.used += 1;
        None
    }
}
