//! Stress of a part for any force f, without solving again: vm² = fᵀQf with six numbers per tetrahedron in the order
//! xx, yy, zz, xy, xz, yz (the last three count twice). Plus bending, colors, a cut, and the direction that hurts most.
#[cfg(not(target_arch = "wasm32"))]
use crate::native::*;
use crate::{math::*, view, view_mut, IO};
use alloc::{vec, vec::Vec};
#[cfg(target_arch = "wasm32")]
use core::arch::wasm32::*;

pub struct Fea {
    nodes: &'static [f32], tets: &'static [u32], disp: &'static [f32], tris: &'static [u32], owner: &'static [u32],
    frame: [V3; 3], q: Vec<f32>, wide: Vec<[v128; 6]>, vm2: Vec<f32>, at: Vec<f32>,
}
pub static mut FEA: Vec<Fea> = Vec::new();

const JET: [[f32; 3]; 5] = [[0.18, 0.34, 0.78], [0.08, 0.68, 0.82], [0.2, 0.78, 0.42], [0.94, 0.74, 0.1], [0.93, 0.28, 0.25]];
#[inline(always)]
fn jet(t: f32) -> [f32; 3] {
    let x = t.clip(0.0, 1.0) * 4.0;
    let i = (x as usize).min(3);
    let u = x - i as f32;
    [0, 1, 2].map(|k| JET[i][k] + (JET[i + 1][k] - JET[i][k]) * u)
}

/// Q as floats: `scale` null. Q as i16: `q` points to them and each is worth `scale[element]` (or `scale[0]` with one).
/// `disp`: shift of each node for 1 N along x, y and z, 9 floats. `tets` may be null, then a cut stays open.
/// `owner`: the element behind each surface triangle. `frame`: rows of a matrix, or null. Then `q` and `disp` belong to the force
/// `frame · f`, which keeps the small stress of a long part in 16 bits. Every force given and returned stays the plain f. Returns a handle.
#[no_mangle]
pub unsafe extern "C" fn fea_open(nodes: *const f32, n: usize, tets: *const u32, q: *const u8, scale: *const f32, scales: usize, e: usize,
    disp: *const f32, tris: *const u32, owner: *const u32, m: usize, frame: *const f64) -> usize {
    let q: Vec<f32> = if scale.is_null() { view(q as *const f32, e * 6).to_vec() } else {
        let s = view(scale, scales);
        view(q as *const i16, e * 6).iter().enumerate().map(|(i, &x)| x as f32 * s[if scales == 1 { 0 } else { i / 6 }]).collect()
    };
    let nodes = view(nodes, n * 3);
    // Four elements side by side, the last group filled up with zeros.
    let lane = |g: usize, k: usize, j: usize| q.get((g * 4 + j) * 6 + k).copied().unwrap_or(0.0);
    let wide = (0..e.div_ceil(4)).map(|g| core::array::from_fn(|k| f32x4(lane(g, k, 0), lane(g, k, 1), lane(g, k, 2), lane(g, k, 3)))).collect();
    let frame = if frame.is_null() { [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] } else { let r = view(frame, 9); [0, 3, 6].map(|k| [r[k], r[k + 1], r[k + 2]]) };
    let made = Fea {
        frame,
        nodes, tets: view(tets, if tets.is_null() { 0 } else { e * 4 }), disp: view(disp, n * 9), tris: view(tris, m * 3), owner: view(owner, m),
        q, wide, vm2: vec![0.0; e.div_ceil(4) * 4], at: nodes.to_vec(),
    };
    match FEA.iter().position(|s| s.nodes.is_empty()) { Some(i) => { FEA[i] = made; i } None => { FEA.push(made); FEA.len() - 1 } }
}
/// Forgets a part. After that the caller may release its lists, and the next `fea_open` takes the handle again.
#[no_mangle]
pub unsafe extern "C" fn fea_close(i: usize) {
    FEA[i] = Fea { frame: [[0.0; 3]; 3], nodes: &[], tets: &[], disp: &[], tris: &[], owner: &[], q: Vec::new(), wide: Vec::new(), vm2: Vec::new(), at: Vec::new() };
}

/// The largest stress in MPa for a force in N. IO[0]: the element that carries it.
#[no_mangle]
pub unsafe extern "C" fn fea_stress(i: usize, fx: f32, fy: f32, fz: f32) -> f32 {
    let s = &mut FEA[i];
    let [fx, fy, fz] = s.force(fx, fy, fz);
    let w = [fx * fx, fy * fy, fz * fz, 2.0 * fx * fy, 2.0 * fx * fz, 2.0 * fy * fz].map(|x| f32x4_splat(x));
    let mut top = f32x4_splat(0.0);
    for (q, out) in s.wide.iter().zip(s.vm2.chunks_exact_mut(4)) {
        let mut v = f32x4_mul(q[0], w[0]);
        for k in 1..6 { v = f32x4_add(v, f32x4_mul(q[k], w[k])); }
        v128_store(out.as_mut_ptr() as *mut v128, v);
        top = f32x4_pmax(top, v);
    }
    // Rounded numbers may give a little less than nothing where there is no stress.
    let top = f32x4_extract_lane::<0>(top).max(f32x4_extract_lane::<1>(top)).max(f32x4_extract_lane::<2>(top)).max(f32x4_extract_lane::<3>(top));
    IO[0] = s.vm2.iter().position(|v| *v == top).unwrap_or(0) as f64;
    sqrtf(top)
}
/// Stress of every element in MPa, after `fea_stress`.
#[no_mangle]
pub unsafe extern "C" fn fea_each(i: usize, out: *mut f32) {
    let s = &FEA[i];
    for (o, v) in view_mut(out, s.q.len() / 6).iter_mut().zip(&s.vm2) { *o = sqrtf(v.max(0.0)); }
}
/// Bends the part (after `fea_stress`) and writes 9 floats per surface triangle each: places, normals, colors. `red`: MPa of the last color.
#[no_mangle]
pub unsafe extern "C" fn fea_paint(i: usize, fx: f32, fy: f32, fz: f32, bend: f32, red: f32, pos: *mut f32, nor: *mut f32, col: *mut f32) {
    let s = &mut FEA[i];
    let [fx, fy, fz] = s.force(fx, fy, fz);
    for ((o, p), d) in s.at.chunks_exact_mut(3).zip(s.nodes.chunks_exact(3)).zip(s.disp.chunks_exact(9)) {
        for k in 0..3 { o[k] = p[k] + bend * (d[k] * fx + d[3 + k] * fy + d[6 + k] * fz); }
    }
    let m = s.owner.len();
    let (pos, nor, col) = (view_mut(pos, m * 9), view_mut(nor, m * 9), view_mut(col, m * 9));
    for (i, t) in s.tris.chunks_exact(3).enumerate() {
        let p = [0, 1, 2].map(|j| s.node(t[j]));
        put(pos, nor, col, i, &p, face_normal(&p), s.color(s.owner[i] as usize, red));
    }
}
impl Fea {
    fn force(&self, x: f32, y: f32, z: f32) -> [f32; 3] { self.frame.map(|r| dot(r, [x as f64, y as f64, z as f64]) as f32) }
    /// Q of one element for the plain force: Fᵀ·Q·F.
    fn plain(&self, e: usize) -> [f64; 6] {
        let q: [f64; 6] = core::array::from_fn(|k| self.q[e * 6 + k] as f64);
        let (m, f) = ([[q[0], q[3], q[4]], [q[3], q[1], q[5]], [q[4], q[5], q[2]]], &self.frame);
        let col = |k: usize| [f[0][k], f[1][k], f[2][k]];
        let mul = |k: usize| m.map(|r| dot(r, col(k)));
        let (x, y, z) = (mul(0), mul(1), mul(2));
        [dot(col(0), x), dot(col(1), y), dot(col(2), z), dot(col(0), y), dot(col(0), z), dot(col(1), z)]
    }
    #[inline(always)]
    fn node(&self, i: u32) -> [f32; 3] { let o = i as usize * 3; [self.at[o], self.at[o + 1], self.at[o + 2]] }
    #[inline(always)]
    fn color(&self, element: usize, red: f32) -> [f32; 3] { jet(sqrtf(self.vm2[element].max(0.0)) / red) }
}
#[inline(always)]
fn put(pos: &mut [f32], nor: &mut [f32], col: &mut [f32], at: usize, p: &[[f32; 3]; 3], n: [f32; 3], c: [f32; 3]) {
    for j in 0..3 { let o = at * 9 + j * 3; pos[o..o+3].copy_from_slice(&p[j]); nor[o..o+3].copy_from_slice(&n); col[o..o+3].copy_from_slice(&c); }
}

/// The bent part without what lies beyond the plane n·x = d: first the rest of the surface, then the face of the cut.
/// Room for `most` triangles; twice the surface plus twice the elements always is enough. Returns their number, IO[0]: those of the surface.
#[no_mangle]
pub unsafe extern "C" fn fea_cut(i: usize, nx: f32, ny: f32, nz: f32, d: f32, red: f32, pos: *mut f32, nor: *mut f32, col: *mut f32, most: usize) -> usize {
    let s = &FEA[i];
    let (pos, nor, col) = (view_mut(pos, most * 9), view_mut(nor, most * 9), view_mut(col, most * 9));
    let high = |p: [f32; 3]| p[0] * nx + p[1] * ny + p[2] * nz - d;
    let cross_at = |a: [f32; 3], b: [f32; 3]| { let (h, g) = (high(a), high(b)); let u = h / (h - g); [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * u) };
    let mut count = 0;
    for (t, own) in s.tris.chunks_exact(3).zip(s.owner) {
        let p = [0, 1, 2].map(|j| s.node(t[j]));
        let (n, c) = (face_normal(&p), s.color(*own as usize, red));
        let (mut ring, mut k) = ([[0f32; 3]; 4], 0);
        for j in 0..3 {
            let (a, b) = (p[j], p[(j + 1) % 3]);
            let (ha, hb) = (high(a), high(b));
            if ha <= 0.0 { ring[k] = a; k += 1; }
            if (ha <= 0.0) != (hb <= 0.0) { ring[k] = cross_at(a, b); k += 1; }
        }
        for j in 2..k { if count < most { put(pos, nor, col, count, &[ring[0], ring[j - 1], ring[j]], n, c); count += 1; } }
    }
    IO[0] = count as f64;
    let n = [nx, ny, nz];
    for (e, t) in s.tets.chunks_exact(4).enumerate() {
        let p = [0, 1, 2, 3].map(|j| s.node(t[j]));
        let h = p.map(|x| high(x) <= 0.0);
        let below = h.iter().filter(|x| **x).count();
        if below == 0 || below == 4 { continue; }
        // Points where the plane crosses an edge, going round: every corner above with every one below.
        let (mut up, mut lo, mut nu, mut nl) = ([0usize; 4], [0usize; 4], 0, 0);
        for j in 0..4 { if h[j] { lo[nl] = j; nl += 1; } else { up[nu] = j; nu += 1; } }
        let on = |a: usize, b: usize| cross_at(p[a], p[b]);
        let ring = match nu {
            1 => [on(up[0], lo[0]), on(up[0], lo[1]), on(up[0], lo[2]), [0.0; 3]],
            3 => [on(up[0], lo[0]), on(up[1], lo[0]), on(up[2], lo[0]), [0.0; 3]],
            _ => [on(up[0], lo[0]), on(up[0], lo[1]), on(up[1], lo[1]), on(up[1], lo[0])],
        };
        let c = s.color(e, red);
        for tri in [[0, 1, 2], [0, 2, 3]].iter().take(if nu == 2 { 2 } else { 1 }) {
            if count >= most { break; }
            let mut p = tri.map(|k| ring[k]);
            let m = face_normal(&p);
            if m[0] * nx + m[1] * ny + m[2] * nz < 0.0 { p.swap(1, 2); }
            put(pos, nor, col, count, &p, n, c);
            count += 1;
        }
    }
    count
}

/// The direction in which one newton hurts most, exactly: the largest eigenvalue over all elements.
/// IO out: x, y, z, element. Returns MPa per N.
#[no_mangle]
pub unsafe extern "C" fn fea_weakest(i: usize) -> f64 {
    let s = &FEA[i];
    let (mut top, mut at) = (0f64, 0);
    for e in 0..s.q.len() / 6 {
        let q = s.plain(e);
        // No eigenvalue is larger than the root of the sum of all squares.
        if q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + 2.0 * (q[3]*q[3] + q[4]*q[4] + q[5]*q[5]) <= top * top { continue; }
        let l = largest(q);
        if l > top { top = l; at = e; }
    }
    if top <= 0.0 { IO[..4].copy_from_slice(&[0.0, 0.0, 1.0, 0.0]); return 0.0; }
    let q = s.plain(at);
    let v = direction(q, top);
    IO[..4].copy_from_slice(&[v[0], v[1], v[2], at as f64]);
    // From the direction itself, so that both fit together to the last digit.
    let f = [v[0]*v[0], v[1]*v[1], v[2]*v[2], 2.0*v[0]*v[1], 2.0*v[0]*v[2], 2.0*v[1]*v[2]];
    sqrt((0..6).fold(0.0, |a, k| a + q[k] * f[k]).max(0.0))
}
fn largest([a, b, c, d, f, g]: [f64; 6]) -> f64 {
    let m = (a + b + c) / 3.0;
    let p = sqrt(((a - m) * (a - m) + (b - m) * (b - m) + (c - m) * (c - m) + 2.0 * (d * d + f * f + g * g)) / 6.0);
    if p < 1e-30 { return m; }
    let (x, y, z, d, f, g) = ((a - m) / p, (b - m) / p, (c - m) / p, d / p, f / p, g / p);
    let det = x * (y * z - g * g) - d * (d * z - g * f) + f * (d * g - y * f);
    m + 2.0 * p * cos(acos((det / 2.0).clip(-1.0, 1.0)) / 3.0)
}
/// Unit vector that belongs to the eigenvalue `l`. Two or three equal ones leave a choice, any of them is right.
fn direction([a, b, c, d, f, g]: [f64; 6], l: f64) -> V3 {
    let r = [[a - l, d, f], [d, b - l, g], [f, g, c - l]];
    let longest = |v: [V3; 3]| v.into_iter().fold([0.0; 3], |a, b| if dot(b, b) > dot(a, a) { b } else { a });
    let v = longest([cross(r[0], r[1]), cross(r[0], r[2]), cross(r[1], r[2])]);
    let row = longest(r);
    if len(v) > 1e-9 * dot(row, row) { return norm(v); }
    if len(row) > 1e-12 * l { return plane_basis(norm(row)).0; }
    [0.0, 0.0, 1.0]
}
