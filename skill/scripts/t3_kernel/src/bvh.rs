//! Triangle tree: nearest hit of a ray and nearest place on the surface.
use crate::math::*;
use alloc::{vec, vec::Vec};

const LEAF: usize = 4; // triangles in a leaf; 2 to 8 make little difference
const BINS: usize = 12;
#[derive(Clone, Copy)]
struct Node { lo: [f32; 3], at: u32, hi: [f32; 3], count: u32 } // count 0: children at `at` and `at + 1`
pub struct Bvh { nodes: Vec<Node>, tris: Vec<[f32; 9]>, ids: Vec<u32> }
#[derive(Clone, Copy)]
pub struct Hit { pub t: f64, pub tri: u32 }
pub struct Near { pub at: V3, pub tri: u32, pub dd: f64 }
/// Of two triangles that meet where the ray goes through, the first one counts, however they are looked at.
#[inline(always)]
fn nearer(t: f64, tri: u32, far: f64, hit: &Option<Hit>) -> bool { t < far || (t == far && hit.is_some_and(|h| tri < h.tri)) }
fn triangle(v: &impl Fn(usize) -> [f32; 3], t: &[u32]) -> [f32; 9] { let mut o = [0f32; 9]; for k in 0..3 { o[k*3..k*3+3].copy_from_slice(&v(t[k] as usize)); } o }
/// The answers of the tree without a tree, triangle by triangle.
pub fn ray_all(v: impl Fn(usize) -> [f32; 3], f: &[u32], ro: V3, rd: V3, mut far: f64, skip: impl Fn(f64) -> bool) -> Option<Hit> {
    let mut hit = None;
    for (i, t) in f.chunks_exact(3).enumerate() {
        if let Some(t) = ray_tri(ro, rd, &triangle(&v, t)) { if nearer(t, i as u32, far, &hit) && !skip(t) { far = t; hit = Some(Hit { t, tri: i as u32 }); } }
    }
    hit
}
pub fn nearest_all(v: impl Fn(usize) -> [f32; 3], f: &[u32], p: V3, far: f64) -> Option<Near> {
    let (mut best, mut found) = (far * far, None);
    for (i, t) in f.chunks_exact(3).enumerate() {
        let at = nearest_on_tri(p, &triangle(&v, t));
        let d = sub(at, p);
        if dot(d, d) < best { best = dot(d, d); found = Some(Near { at, tri: i as u32, dd: best }); }
    }
    found
}

#[inline(always)] fn lower(a: &mut [f32; 3], b: &[f32]) { for k in 0..3 { if b[k] < a[k] { a[k] = b[k]; } } }
#[inline(always)] fn upper(a: &mut [f32; 3], b: &[f32]) { for k in 0..3 { if b[k] > a[k] { a[k] = b[k]; } } }
const LO: [f32; 3] = [f32::INFINITY; 3];
const HI: [f32; 3] = [f32::NEG_INFINITY; 3];
fn area(lo: &[f32; 3], hi: &[f32; 3]) -> f32 { let d = [hi[0]-lo[0], hi[1]-lo[1], hi[2]-lo[2]]; if d[0] < 0.0 { 0.0 } else { d[0]*d[1] + d[1]*d[2] + d[2]*d[0] } }

impl Bvh {
    pub fn new(v: impl Fn(usize) -> [f32; 3], f: &[u32]) -> Self {
        let n = f.len() / 3;
        let (mut boxes, mut mid) = (Vec::with_capacity(n), Vec::with_capacity(n));
        let mut raw = Vec::with_capacity(n);
        for t in f.chunks_exact(3) {
            let (mut lo, mut hi, tri) = (LO, HI, triangle(&v, t));
            for p in tri.chunks_exact(3) { lower(&mut lo, p); upper(&mut hi, p); }
            mid.push([0, 1, 2].map(|k| (lo[k] + hi[k]) * 0.5)); boxes.push((lo, hi)); raw.push(tri);
        }
        let mut ids: Vec<u32> = (0..n as u32).collect();
        let mut nodes = Vec::with_capacity(n);
        nodes.push(Node { lo: LO, at: 0, hi: HI, count: n as u32 });
        let mut todo = vec![0usize];
        while let Some(i) = todo.pop() {
            let (from, count) = (nodes[i].at as usize, nodes[i].count as usize);
            let (mut lo, mut hi, mut mlo, mut mhi) = (LO, HI, LO, HI);
            for &t in &ids[from..from + count] { let b = &boxes[t as usize]; lower(&mut lo, &b.0); upper(&mut hi, &b.1); lower(&mut mlo, &mid[t as usize]); upper(&mut mhi, &mid[t as usize]); }
            nodes[i].lo = lo; nodes[i].hi = hi;
            if count <= LEAF { continue; }
            let (mut best, mut axis, mut cut) = (area(&lo, &hi) * count as f32, 3, 0);
            for k in 0..3 {
                let size = mhi[k] - mlo[k];
                if size <= 0.0 { continue; }
                let mut bins = [(LO, HI, 0u32); BINS];
                for &t in &ids[from..from + count] {
                    let b = (((mid[t as usize][k] - mlo[k]) / size * BINS as f32) as usize).min(BINS - 1);
                    lower(&mut bins[b].0, &boxes[t as usize].0); upper(&mut bins[b].1, &boxes[t as usize].1); bins[b].2 += 1;
                }
                let (mut right, mut l, mut h, mut c) = ([0f32; BINS], LO, HI, 0);
                for b in (1..BINS).rev() { lower(&mut l, &bins[b].0); upper(&mut h, &bins[b].1); c += bins[b].2; right[b] = area(&l, &h) * c as f32; }
                (l, h, c) = (LO, HI, 0);
                for b in 0..BINS - 1 {
                    lower(&mut l, &bins[b].0); upper(&mut h, &bins[b].1); c += bins[b].2;
                    let cost = area(&l, &h) * c as f32 + right[b + 1];
                    if cost < best { best = cost; axis = k; cut = b; }
                }
            }
            if axis == 3 { continue; }
            let size = mhi[axis] - mlo[axis];
            let (mut a, mut b) = (from, from + count);
            while a < b {
                let bin = (((mid[ids[a] as usize][axis] - mlo[axis]) / size * BINS as f32) as usize).min(BINS - 1);
                if bin <= cut { a += 1; } else { b -= 1; ids.swap(a, b); }
            }
            if a == from || a == from + count { continue; }
            let kids = nodes.len();
            nodes.push(Node { lo: LO, at: from as u32, hi: HI, count: (a - from) as u32 });
            nodes.push(Node { lo: LO, at: a as u32, hi: HI, count: (from + count - a) as u32 });
            nodes[i].at = kids as u32; nodes[i].count = 0;
            todo.push(kids); todo.push(kids + 1);
        }
        Bvh { tris: ids.iter().map(|&t| raw[t as usize]).collect(), nodes, ids }
    }

    /// `skip` hides hits, for example above the print head. Hits nearer than 0.5 mm do not count, as in the page.
    pub fn ray(&self, ro: V3, rd: V3, mut far: f64, skip: impl Fn(f64) -> bool) -> Option<Hit> {
        let (o, inv) = ([0, 1, 2].map(|k| ro[k] as f32), [0, 1, 2].map(|k| (1.0 / rd[k]) as f32));
        let enter = |n: &Node, far: f32| {
            let (mut a, mut b) = (0f32, far);
            for k in 0..3 { let (x, y) = ((n.lo[k] - o[k]) * inv[k], (n.hi[k] - o[k]) * inv[k]); a = a.max(x.min(y)); b = b.min(x.max(y)); }
            // Rounding must not lose a flat box.
            if a <= b * 1.00001 + 1e-4 { a } else { f32::INFINITY }
        };
        let (mut stack, mut top, mut hit) = ([0u32; 64], 0, None::<Hit>);
        let mut i = 0u32;
        if self.nodes[0].count == 0 && self.ids.is_empty() || enter(&self.nodes[0], far as f32) == f32::INFINITY { return None; }
        loop {
            let n = &self.nodes[i as usize];
            if n.count > 0 {
                for j in n.at as usize..(n.at + n.count) as usize {
                    if let Some(t) = ray_tri(ro, rd, &self.tris[j]) { if nearer(t, self.ids[j], far, &hit) && !skip(t) { far = t; hit = Some(Hit { t, tri: self.ids[j] }); } }
                }
            } else {
                let (a, b) = (enter(&self.nodes[n.at as usize], far as f32), enter(&self.nodes[n.at as usize + 1], far as f32));
                let (near, other, second) = if a <= b { (n.at, n.at + 1, b) } else { (n.at + 1, n.at, a) };
                if a.min(b) < f32::INFINITY {
                    if second < f32::INFINITY && top < 64 { stack[top] = other; top += 1; }
                    i = near; continue;
                }
            }
            loop {
                if top == 0 { return hit; }
                top -= 1;
                if enter(&self.nodes[stack[top] as usize], far as f32) < f32::INFINITY { i = stack[top]; break; }
            }
        }
    }

    /// The nearest place on the surface within `far` mm.
    pub fn nearest(&self, p: V3, far: f64) -> Option<Near> {
        let q = [0, 1, 2].map(|k| p[k] as f32);
        let away = |n: &Node| { let mut d = 0f32; for k in 0..3 { let e = (n.lo[k] - q[k]).max(q[k] - n.hi[k]).max(0.0); d += e * e; } d };
        let (mut best, mut found, mut stack, mut top) = (far * far, None, [0u32; 64], 1);
        while top > 0 {
            top -= 1;
            let n = &self.nodes[stack[top] as usize];
            if away(n) as f64 > best { continue; }
            if n.count > 0 {
                for j in n.at as usize..(n.at + n.count) as usize {
                    let at = nearest_on_tri(p, &self.tris[j]);
                    let d = sub(at, p);
                    if dot(d, d) < best { best = dot(d, d); found = Some(Near { at, tri: self.ids[j], dd: best }); }
                }
            } else if top + 2 <= 64 {
                let first_near = away(&self.nodes[n.at as usize]) <= away(&self.nodes[n.at as usize + 1]);
                stack[top] = n.at + first_near as u32; stack[top + 1] = n.at + !first_near as u32; top += 2;
            }
        }
        found
    }
}
#[inline(always)]
fn corners(t: &[f32; 9]) -> (V3, V3, V3) { let p = |k: usize| [t[k] as f64, t[k+1] as f64, t[k+2] as f64]; (p(0), p(3), p(6)) }
#[inline(always)]
pub fn ray_tri(ro: V3, rd: V3, t: &[f32; 9]) -> Option<f64> {
    let (a, b, c) = corners(t);
    let (e1, e2) = (sub(b, a), sub(c, a)); let p = cross(rd, e2); let det = dot(e1, p);
    if det.abs() < 1e-7 { return None; }
    let id = 1.0 / det; let tv = sub(ro, a); let u = dot(tv, p) * id;
    if !(0.0..=1.0).contains(&u) { return None; }
    let q = cross(tv, e1); let v = dot(rd, q) * id;
    if v < 0.0 || u + v > 1.0 { return None; }
    let t = dot(e2, q) * id;
    if t > 0.5 { Some(t) } else { None }
}
fn nearest_on_tri(p: V3, t: &[f32; 9]) -> V3 {
    let (a, b, c) = corners(t);
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 { return a; }
    let bp = sub(p, b); let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 { return b; }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 { return mad(a, ab, d1 / (d1 - d3)); }
    let cp = sub(p, c); let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 { return c; }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 { return mad(a, ac, d2 / (d2 - d6)); }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 { return mad(b, sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))); }
    let k = 1.0 / (va + vb + vc);
    mad(mad(a, ab, vb * k), ac, vc * k)
}
