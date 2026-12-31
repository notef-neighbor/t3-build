//! Parts of the model: how they move, picking, snapping, buffers for the GPU, boxes around what is shown.
use crate::{bvh::*, io3, math::*, view, view_mut, IO};
use alloc::vec::Vec;

#[derive(Clone, Default)]
pub struct Motion { pub moves: bool, pub pivot: V3, pub axis: V3, pub degrees: f64, pub slide: V3, pub frames: Vec<[f64; 5]> }
pub struct Part { pub v: &'static [f32], pub f: &'static [u32], pub layer: u32, pub motion: Motion, tree: Option<Bvh> }
pub static mut PARTS: Vec<Part> = Vec::new();

impl Part {
    #[inline(always)]
    pub fn at(&self, i: u32) -> V3 { let o = i as usize * 3; [self.v[o] as f64, self.v[o + 1] as f64, self.v[o + 2] as f64] }
    /// Cutouts and other references are no obstacle.
    pub fn real(&self) -> bool { self.layer < 2 }
    fn corner(&self) -> impl Fn(usize) -> [f32; 3] { let v = self.v; move |i| [v[i * 3], v[i * 3 + 1], v[i * 3 + 2]] }
    fn grow(&mut self) { if self.tree.is_none() { self.tree = Some(Bvh::new(self.corner(), self.f)); } }
    /// With its tree, or triangle by triangle as long as that is not built: slower, never a pause.
    pub fn ray(&self, ro: V3, rd: V3, far: f64, skip: impl Fn(f64) -> bool) -> Option<Hit> {
        match &self.tree { Some(t) => t.ray(ro, rd, far, skip), None => ray_all(self.corner(), self.f, ro, rd, far, skip) }
    }
    fn nearest(&self, p: V3, far: f64) -> Option<Near> {
        match &self.tree { Some(t) => t.nearest(p, far), None => nearest_all(self.corner(), self.f, p, far) }
    }
    pub fn normal(&self, tri: u32) -> V3 {
        let [a, b, c] = [0, 1, 2].map(|k| self.at(self.f[tri as usize * 3 + k]));
        norm(cross(sub(b, a), sub(c, a)))
    }
}
/// layer: 0 solid, 1 board and components, 2 cutouts and other references. IO: moves, pivot, axis, degrees, slide.
/// `frames`: time, degrees and shift of each recorded pose. Returns the number of the part.
#[no_mangle]
pub unsafe extern "C" fn part_add(v: *const f32, nv: usize, f: *const u32, nf: usize, layer: u32, frames: *const f64, n: usize) -> usize {
    let frames = view(frames, n * 5).chunks_exact(5).map(|f| core::array::from_fn(|k| f[k])).collect();
    let motion = Motion { moves: IO[0] != 0.0, pivot: io3(1), axis: io3(4), degrees: IO[7], slide: io3(8), frames };
    PARTS.push(Part { v: view(v, nv * 3), f: view(f, nf * 3), layer, motion, tree: None });
    PARTS.len() - 1
}
/// Forgets the model and everything that was worked out about it.
#[no_mangle]
pub unsafe extern "C" fn scene_clear() { PARTS = Vec::new(); crate::space::forget(); crate::grip::forget(); }

impl Motion {
    pub fn full_turn(&self) -> bool { self.degrees.abs() >= 360.0 && self.frames.is_empty() && self.slide == [0.0; 3] }
    pub fn at(&self, t: f64) -> M4 {
        if !self.moves { return IDENT; }
        let (deg, shift) = if self.frames.len() >= 2 {
            let f = &self.frames;
            let mut i = 1;
            while i < f.len() - 1 && f[i][0] < t { i += 1; }
            let u = ((t - f[i-1][0]) / (f[i][0] - f[i-1][0]).max(1e-6)).clip(0.0, 1.0);
            let mix = |k: usize| f[i-1][k] + (f[i][k] - f[i-1][k]) * u;
            (mix(1), [mix(2), mix(3), mix(4)])
        } else { (self.degrees * t, scale(self.slide, t)) };
        let turn = from_pose([0.0; 3], by(norm(self.axis), deg));
        mul(&translate(add(shift, self.pivot)), &mul(&turn, &translate(scale(self.pivot, -1.0))))
    }
}
/// Matrices of all parts for a moment of the drive: 16 floats each, lifted by `lift` mm.
#[no_mangle]
pub unsafe extern "C" fn parts_pose(t: f64, lift: f64, out: *mut f32) {
    let up = translate([0.0, 0.0, lift]);
    for (p, o) in PARTS.iter().zip(view_mut(out, PARTS.len() * 16).chunks_exact_mut(16)) { o.copy_from_slice(&mul(&up, &p.motion.at(t))); }
}

/// Builds the tree of one part. The page does one per idle frame.
#[no_mangle]
pub unsafe extern "C" fn part_tree(i: usize) { PARTS[i].grow(); }
/// Builds the next missing tree and returns how many are still missing.
#[no_mangle]
pub unsafe extern "C" fn part_tree_next() -> usize {
    if let Some(p) = PARTS.iter_mut().find(|p| p.tree.is_none()) { p.grow(); }
    PARTS.iter().filter(|p| p.tree.is_none()).count()
}
/// Nearest visible surface under a ray. IO in: origin, direction. `mats`: matrix per part, `shown`: 1 per part that counts.
/// Returns the part or -1. IO out: t, first index of the triangle, place in the world, place in the part.
#[no_mangle]
pub unsafe extern "C" fn pick(mats: *const f32, shown: *const u8, clip_z: f64) -> i32 {
    let (ro, rd) = (io3(0), io3(3));
    let (mut best, mut far) = (-1, f64::INFINITY);
    for (i, p) in PARTS.iter().enumerate() {
        if *shown.add(i) == 0 || p.f.is_empty() { continue; }
        let m: &M4 = &*(mats.add(i * 16) as *const M4);
        let (o, d) = (inv_pt(m, ro), inv_dir(m, rd));
        if let Some(h) = p.ray(o, d, far, |t| ro[2] + rd[2] * t > clip_z) {
            far = h.t; best = i as i32;
            let (w, c) = (mad(ro, rd, h.t), mad(o, d, h.t));
            IO[..8].copy_from_slice(&[h.t, h.tri as f64 * 3.0, w[0], w[1], w[2], c[0], c[1], c[2]]);
        }
    }
    best
}
/// Nearest place on one part, in its own coordinates. IO in: place. IO out: place, normal, distance. Returns the triangle or -1.
#[no_mangle]
pub unsafe extern "C" fn snap(i: usize, far: f64) -> i32 {
    let p = &PARTS[i];
    let Some(n) = p.nearest(io3(0), far) else { return -1 };
    let (c, m) = (n.at, p.normal(n.tri));
    IO[..7].copy_from_slice(&[c[0], c[1], c[2], m[0], m[1], m[2], sqrt(n.dd)]);
    n.tri as i32
}

/// Triangles without shared corners, with normals: 9 floats per triangle each. `cos` below 1 rounds edges that turn less.
#[no_mangle]
pub unsafe extern "C" fn part_soup(i: usize, cos: f32, pos: *mut f32, nor: *mut f32) {
    let p = &PARTS[i];
    let n = p.f.len() / 3;
    let (pos, nor) = (view_mut(pos, n * 9), view_mut(nor, n * 9));
    let mut face = Vec::with_capacity(n);
    let corner = p.corner();
    for (t, (o, m)) in p.f.chunks_exact(3).zip(pos.chunks_exact_mut(9).zip(nor.chunks_exact_mut(9))) {
        let c = [0, 1, 2].map(|k| corner(t[k] as usize));
        let u = face_normal(&c);
        for k in 0..3 { o[k*3..k*3+3].copy_from_slice(&c[k]); m[k*3..k*3+3].copy_from_slice(&u); }
        face.push(u);
    }
    if cos < 1.0 { smooth(pos, nor, &face, cos); }
}
/// Every corner takes the mean of the faces that meet there and turn less than the crease, by the angle that they fill.
fn smooth(pos: &[f32], nor: &mut [f32], face: &[[f32; 3]], cos: f32) {
    let corners = pos.len() / 3;
    let (mut table, mut id, mut count) = (Table::new(), Vec::with_capacity(corners), Vec::new());
    for c in pos.chunks_exact(3) {
        let k = |x: f32| (round(x as f64 * 1e3) as i64) & 0x1f_ffff; // 1 µm; places repeat after 2 m
        let key = (k(c[0]) << 42) ^ (k(c[1]) << 21) ^ k(c[2]);
        let new = count.len() as u32;
        let at = table.put(key, new).unwrap_or(new);
        if at == new { count.push(0u32); }
        id.push(at); count[at as usize] += 1;
    }
    let mut start = Vec::with_capacity(count.len() + 1);
    let mut sum = 0;
    for c in &count { start.push(sum); sum += c; }
    start.push(sum);
    let (mut fill, mut list) = (start.clone(), alloc::vec![0u32; corners]);
    for (c, &v) in id.iter().enumerate() { list[fill[v as usize] as usize] = c as u32; fill[v as usize] += 1; }
    let at = |c: usize| [pos[c*3] as f64, pos[c*3+1] as f64, pos[c*3+2] as f64];
    let angle: Vec<f32> = (0..corners).map(|c| {
        let b = c - c % 3;
        let (p, q, r) = (at(c), at(b + (c + 1) % 3), at(b + (c + 2) % 3));
        acos(dot(norm(sub(q, p)), norm(sub(r, p))).clip(-1.0, 1.0)) as f32
    }).collect();
    for (c, &v) in id.iter().enumerate() {
        let (own, mut n) = (face[c / 3], [0f32; 3]);
        for &o in &list[start[v as usize] as usize..start[v as usize + 1] as usize] {
            let f = face[o as usize / 3];
            if f[0]*own[0] + f[1]*own[1] + f[2]*own[2] >= cos { for k in 0..3 { n[k] += f[k] * angle[o as usize]; } }
        }
        let l = sqrtf(n[0]*n[0] + n[1]*n[1] + n[2]*n[2]);
        if l > 1e-6 { for k in 0..3 { nor[c*3+k] = n[k] / l; } }
    }
}
/// Box around the shown parts: in the world (vp null), or on the screen with a view matrix. IO out: low corner, high corner.
#[no_mangle]
pub unsafe extern "C" fn parts_box(mats: *const f32, shown: *const u8, vp: *const f32) {
    let (mut lo, mut hi) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
    for (i, p) in PARTS.iter().enumerate() {
        if *shown.add(i) == 0 { continue; }
        let mut m = *(mats.add(i * 16) as *const M4);
        if !vp.is_null() { m = mul(&*(vp as *const M4), &m); }
        for c in p.v.chunks_exact(3) {
            let mut q = [0, 1, 2].map(|r| m[r] * c[0] + m[4 + r] * c[1] + m[8 + r] * c[2] + m[12 + r]);
            if !vp.is_null() {
                let w = m[3] * c[0] + m[7] * c[1] + m[11] * c[2] + m[15];
                if w <= 0.1 { continue; }
                q = q.map(|x| x / w);
            }
            for k in 0..3 { lo[k] = lo[k].min(q[k]); hi[k] = hi[k].max(q[k]); }
        }
    }
    for k in 0..3 { IO[k] = lo[k] as f64; IO[3 + k] = hi[k] as f64; }
}
