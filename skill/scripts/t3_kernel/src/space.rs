//! Where there is room around the model over its whole motion: millimeters of air at a place, negative inside.
use crate::{io3, math::*, scene::*};
use alloc::{boxed::Box, vec, vec::Vec};

const MOTION_STEPS: usize = 36; // steps of a motion that is no full turn
const TIGHT: f64 = 0.35; // of a cell; points so close leave no gap between two cells on either side of a surface (at most 0.35)
pub struct Space { o: V3, h: f64, dim: [usize; 3], mean: Vec<[f32; 3]>, from: Vec<u32>, inside: Vec<bool> }

/// Points on the triangles of a part, at most `step` mm apart. Rows run along the longest edge.
pub fn surface_points(p: &Part, step: f64, mut emit: impl FnMut(V3)) {
    for f in p.f.chunks_exact(3) {
        let t = [p.at(f[0]), p.at(f[1]), p.at(f[2])];
        let l = [0, 1, 2].map(|k| len(sub(t[(k + 1) % 3], t[k])));
        let k = if l[0] >= l[1] && l[0] >= l[2] { 0 } else if l[1] >= l[2] { 1 } else { 2 };
        let (a, ab, ac) = (t[k], sub(t[(k + 1) % 3], t[k]), sub(t[(k + 2) % 3], t[k]));
        let rows = ceil(len(cross(ab, ac)) / l[k].max(1e-9) / step).max(1.0);
        for r in 0..rows as usize {
            let w = (r as f64 + 0.5) / rows; let n = ceil(l[k] * (1.0 - w) / step).max(1.0);
            for s in 0..n as usize { emit(mad(mad(a, ab, (s as f64 + 0.5) / n * (1.0 - w)), ac, w)); }
        }
    }
}
/// The rings that points draw when they turn around an axis.
pub struct Rings { pivot: V3, axis: V3, e: (V3, V3), step: f64, seen: Table }
impl Rings {
    pub fn new(pivot: V3, axis: V3, step: f64) -> Self { Rings { pivot, axis, e: plane_basis(axis), step, seen: Table::new() } }
    pub fn add(&mut self, p: V3, out: &mut dyn FnMut(V3)) {
        let (d, (e1, e2)) = (sub(p, self.pivot), self.e); let (h, a, b) = (dot(d, self.axis), dot(d, e1), dot(d, e2)); let r = sqrt(a * a + b * b);
        if self.seen.put((round(r / self.step * 2.0) * 65536.0 + round(h / self.step * 2.0)) as i64, 0).is_some() { return; }
        let n = ceil(2.0 * PI * r / self.step).max(1.0); let c = mad(self.pivot, self.axis, h);
        for k in 0..n as usize { let t = 2.0 * PI * k as f64 / n; out(mad(mad(c, e1, r * cos(t)), e2, r * sin(t))); }
    }
}
/// Every place that the surface of a part passes while the mechanism runs.
fn sweep(p: &Part, step: f64, out: &mut dyn FnMut(V3)) {
    let m = &p.motion;
    if m.moves && m.full_turn() { let mut rings = Rings::new(m.pivot, norm(m.axis), step); return surface_points(p, step, |q| rings.add(q, out)); }
    if !m.moves { return surface_points(p, step, |q| out(q)); }
    let mut points = Vec::new(); surface_points(p, step, |q| points.push(q));
    for k in 0..=MOTION_STEPS { let o = m.at(k as f64 / MOTION_STEPS as f64); for q in &points { out(mat_pt(&o, *q)); } }
}

impl Space {
    /// `fill` gives every point, and does so twice: a list of them took 60 MB for an engine with sliding parts.
    /// `seal` gives points at a distance of its choice that only keep the outside out of closed shapes.
    pub fn new(fill: impl Fn(&mut dyn FnMut(V3)), seal: impl Fn(f64, &mut dyn FnMut(V3)), cell: f64) -> Option<Self> {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        fill(&mut |p| for k in 0..3 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]); });
        if lo[0] > hi[0] { return None; }
        let b = [0, 1, 2].map(|k| hi[k] - lo[k] + 4.0 * cell);
        let h = cell.max(cbrt(b[0] * b[1] * b[2] / 260000.0));
        let dim = [0, 1, 2].map(|k| ((hi[k] - lo[k]) / h) as usize + 5); let size = dim[0] * dim[1] * dim[2];
        let mut s = Space { o: [0, 1, 2].map(|k| lo[k] - 2.0 * h), h, dim, mean: vec![[0.0; 3]; size], from: vec![0; size], inside: vec![true; size] };
        let (mut count, mut dist) = (vec![0u16; size], vec![f32::INFINITY; size]);
        fill(&mut |p| {
            let c = s.cell(p[0], p[1], p[2]);
            if count[c] > 60000 { return; }
            for k in 0..3 { s.mean[c][k] = (s.mean[c][k] as f64 + p[k]) as f32; }
            count[c] += 1; s.from[c] = c as u32; dist[c] = 0.0;
        });
        for c in 0..size { if count[c] > 0 { s.inside[c] = false; for k in 0..3 { s.mean[c][k] = (s.mean[c][k] as f64 / count[c] as f64) as f32; } } }
        // What can be reached from the border without crossing the surface is outside.
        let stride = [1, dim[0], dim[0] * dim[1]];
        let mut wall = vec![false; size];
        seal(h * TIGHT, &mut |p| wall[s.cell(p[0], p[1], p[2])] = true);
        let mut todo = vec![0u32]; s.inside[0] = false;
        while let Some(c) = todo.pop() {
            let c = c as usize;
            if wall[c] { continue; }
            let at = [c % dim[0], c / dim[0] % dim[1], c / stride[2]];
            for k in 0..3 {
                if at[k] > 0 && s.inside[c - stride[k]] { s.inside[c - stride[k]] = false; todo.push((c - stride[k]) as u32); }
                if at[k] + 1 < dim[k] && s.inside[c + stride[k]] { s.inside[c + stride[k]] = false; todo.push((c + stride[k]) as u32); }
            }
        }
        // Exact squared distance transform, one axis after the other (lower envelope of parabolas).
        let most = dim[0].max(dim[1]).max(dim[2]);
        let (mut v, mut edge, mut d2, mut f2) = (vec![0usize; most], vec![0f64; most + 1], vec![0f32; most], vec![0u32; most]);
        for k in 0..3 {
            let (n, st) = (dim[k], stride[k]);
            for block in (0..size).step_by(st * n) { for base in block..block + st {
                let mut top = usize::MAX;
                for q in 0..n {
                    let fq = dist[base + q * st];
                    if fq == f32::INFINITY { continue; }
                    let mut cut = f64::NEG_INFINITY; let g = fq as f64 + (q * q) as f64;
                    while top != usize::MAX {
                        let p = v[top];
                        cut = (g - dist[base + p * st] as f64 - (p * p) as f64) / (2.0 * q as f64 - 2.0 * p as f64);
                        if cut <= edge[top] { top = top.wrapping_sub(1); } else { break; }
                    }
                    top = top.wrapping_add(1); v[top] = q; edge[top] = if top > 0 { cut } else { f64::NEG_INFINITY };
                }
                if top == usize::MAX { continue; }
                let mut j = 0;
                for q in 0..n {
                    while j < top && edge[j + 1] < q as f64 { j += 1; }
                    let e = q as f64 - v[j] as f64;
                    d2[q] = (e * e + dist[base + v[j] * st] as f64) as f32; f2[q] = s.from[base + v[j] * st];
                }
                for q in 0..n { dist[base + q * st] = d2[q]; s.from[base + q * st] = f2[q]; }
            } }
        }
        Some(s)
    }
    #[inline(always)]
    fn cell(&self, x: f64, y: f64, z: f64) -> usize {
        let at = |x: f64, k: usize| ((((x - self.o[k]) / self.h) as i32).max(0) as usize).min(self.dim[k] - 1);
        at(x, 0) + self.dim[0] * (at(y, 1) + self.dim[1] * at(z, 2))
    }
    #[inline(always)]
    pub fn air(&self, p: V3) -> f64 {
        let c = self.cell(p[0], p[1], p[2]); let m = self.mean[self.from[c] as usize];
        let d = len([p[0] - m[0] as f64, p[1] - m[1] as f64, p[2] - m[2] as f64]);
        if self.inside[c] { -d } else { d }
    }
}

// Boxes, because a list that grows moves what lies in it while a plan still points there.
static mut SPACES: Vec<(i32, Option<Box<Space>>)> = Vec::new();
/// The room around everything but part `without` (-1: around everything). Made once.
pub unsafe fn around(without: i32, radius: f64) -> Option<&'static Space> {
    let k = SPACES.iter().position(|s| s.0 == without).unwrap_or_else(|| {
        let cell = (radius / 48.0).max(1.8);
        let made = Space::new(|out| for (i, p) in PARTS.iter().enumerate() { if p.real() && i as i32 != without { sweep(p, cell * 0.8, out); } },
            |step, out| for (i, p) in PARTS.iter().enumerate() { if p.real() && i as i32 != without { surface_points(p, step, |q| out(q)); } }, cell);
        SPACES.push((without, made.map(Box::new)));
        SPACES.len() - 1
    });
    SPACES[k].1.as_deref()
}
#[no_mangle]
pub unsafe extern "C" fn space_open(without: i32, radius: f64) { around(without, radius); }
/// IO in: a place. Returns mm of air there, negative inside a closed shape, infinite without parts.
#[no_mangle]
pub unsafe extern "C" fn space_air(without: i32, radius: f64) -> f64 { around(without, radius).map_or(f64::INFINITY, |s| s.air(io3(0))) }

static mut SKIN: Vec<V3> = Vec::new();
/// Spots of the resting model that the camera sees: right and up, both divided by the distance, and the distance.
pub unsafe fn sight(eye: V3, view: V3, right: V3, top: V3, radius: f64, low: V3) -> Vec<V3> {
    if SKIN.is_empty() {
        let step = radius / 14.0;
        let mut seen = Table::new();
        for p in PARTS.iter().filter(|p| p.real()) {
            surface_points(p, step, |q| {
                let c = |k: usize| round((q[k] - low[k]) / step * 1.5);
                if seen.put(((c(0) * 512.0 + c(1)) * 512.0 + c(2)) as i64, 0).is_none() { SKIN.push(q); }
            });
        }
    }
    let (mut table, mut out) = (Table::new(), Vec::<V3>::new());
    for p in SKIN.iter() {
        let d = sub(*p, eye);
        let far = -dot(d, view);
        if far.partial_cmp(&1.0) != Some(core::cmp::Ordering::Greater) { continue; }
        let q = [dot(d, right) / far, dot(d, top) / far, far];
        match table.put((round(q[0] / 0.045) * 4096.0 + round(q[1] / 0.045)) as i64, out.len() as u32) {
            None => out.push(q),
            Some(i) => if q[2] < out[i as usize][2] { out[i as usize] = q; },
        }
    }
    out
}
pub unsafe fn forget() { SPACES = Vec::new(); SKIN = Vec::new(); }
