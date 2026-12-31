//! What all tests need. The kernel keeps its state in globals, so only one test at a time may use it.
#![allow(dead_code)]
use std::sync::{Mutex, MutexGuard};
use t3_kernel::{hand, math::*, scene, IO};

static ONE: Mutex<()> = Mutex::new(());
pub fn alone() -> MutexGuard<'static, ()> { ONE.lock().unwrap_or_else(|e| e.into_inner()) }
pub fn arg(from: usize, list: &[f64]) { unsafe { IO[from..from + list.len()].copy_from_slice(list) } }
pub fn out<const N: usize>(from: usize) -> [f64; N] { unsafe { core::array::from_fn(|k| IO[from + k]) } }
/// The kernel keeps pointers to its input.
pub fn keep<T>(list: Vec<T>) -> &'static [T] { Box::leak(list.into_boxed_slice()) }

/// The same numbers on every run.
pub struct Dice(u64);
impl Dice {
    pub fn new(seed: u64) -> Self { Dice(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1) }
    pub fn next(&mut self) -> f64 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; (self.0 >> 11) as f64 / (1u64 << 53) as f64 }
    pub fn within(&mut self, lo: f64, hi: f64) -> f64 { lo + (hi - lo) * self.next() }
    pub fn direction(&mut self) -> V3 {
        loop {
            let v = [0; 3].map(|_| self.within(-1.0, 1.0));
            if (0.01..1.0).contains(&dot(v, v)) { return norm(v); }
        }
    }
}

pub type Mesh = (Vec<f32>, Vec<u32>);
pub fn cuboid(size: V3, at: V3) -> Mesh {
    let v = (0..8).flat_map(|i| [0, 1, 2].map(|k| (at[k] + size[k] * if i >> k & 1 == 1 { 0.5 } else { -0.5 }) as f32)).collect();
    (v, vec![0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 1, 4, 1, 5, 4, 2, 6, 3, 3, 6, 7, 0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5])
}
/// Along `axis` (0 x, 1 y, 2 z).
pub fn rod(radius: f64, length: f64, at: V3, axis: usize) -> Mesh {
    const N: u32 = 48;
    let place = |a: f64, r: f64, h: f64| { let mut p = at; p[axis] += h; p[(axis + 1) % 3] += r * a.cos(); p[(axis + 2) % 3] += r * a.sin(); p.map(|x| x as f32) };
    let mut v: Vec<f32> = (0..N * 2).flat_map(|i| place((i / 2) as f64 * 2.0 * PI / N as f64, radius, if i % 2 == 0 { -length / 2.0 } else { length / 2.0 })).collect();
    v.extend(place(0.0, 0.0, -length / 2.0)); v.extend(place(0.0, 0.0, length / 2.0));
    let f = (0..N).flat_map(|i| { let (a, b) = (i * 2, (i + 1) % N * 2); [a, b, a + 1, b, b + 1, a + 1, 2 * N, b, a, 2 * N + 1, a + 1, b + 1] }).collect();
    (v, f)
}
/// A wavy surface without two equal triangles.
pub fn hills(n: usize) -> Mesh {
    let high = |x: f64, y: f64| 6.0 * (x * 0.21).sin() * (y * 0.17).cos() + 0.03 * x * y / n as f64;
    let v = (0..=n).flat_map(|j| (0..=n).flat_map(move |i| [i as f32, j as f32, high(i as f64, j as f64) as f32])).collect();
    let f = (0..n).flat_map(|j| (0..n).flat_map(move |i| { let a = (j * (n + 1) + i) as u32; let b = a + n as u32 + 1; [a, a + 1, b, a + 1, b + 1, b] })).collect();
    (v, f)
}
pub fn still((v, f): Mesh) -> usize { moving((v, f), None) }
/// `turn`: axis, pivot and degrees of a full stroke.
pub fn moving((v, f): Mesh, turn: Option<(V3, V3, f64)>) -> usize {
    let (axis, pivot, degrees) = turn.unwrap_or(([0.0, 0.0, 1.0], [0.0; 3], 0.0));
    arg(0, &[turn.is_some() as u8 as f64, pivot[0], pivot[1], pivot[2], axis[0], axis[1], axis[2], degrees, 0.0, 0.0, 0.0]);
    let (v, f) = (keep(v), keep(f));
    unsafe { scene::part_add(v.as_ptr(), v.len() / 3, f.as_ptr(), f.len() / 3, 0, core::ptr::null(), 0) }
}

/// The hand of the page, from assets/studio/hand_mesh.json.
pub struct Asset(String);
impl Asset {
    pub fn read() -> Self { Asset(std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/studio/hand_mesh.json")).unwrap()) }
    fn after(&self, key: &str) -> &str { let mark = format!("\"{key}\":"); self.0[self.0.find(&mark).unwrap_or_else(|| panic!("{key}")) + mark.len()..].trim_start() }
    /// All numbers of a value, however deep they lie.
    pub fn numbers(&self, key: &str) -> Vec<f64> {
        let (s, mut depth, mut end) = (self.after(key), 0, 0);
        for (i, c) in s.char_indices() {
            match c { '[' => depth += 1, ']' => depth -= 1, _ => {} }
            if depth == 0 && matches!(c, ']' | ',' | '}') { end = i; break; }
        }
        s[..end].split(|c| matches!(c, '[' | ']' | ',')).filter_map(|x| x.trim().parse().ok()).collect()
    }
    pub fn bytes(&self, key: &str) -> Vec<u8> {
        let s = self.after(key).strip_prefix('"').unwrap();
        let (mut out, mut bits, mut n) = (Vec::new(), 0u32, 0);
        for c in s.bytes() {
            let x = match c { b'A'..=b'Z' => c - b'A', b'a'..=b'z' => c - b'a' + 26, b'0'..=b'9' => c - b'0' + 52, b'+' => 62, b'/' => 63, _ => break };
            bits = bits << 6 | x as u32; n += 6;
            if n >= 8 { n -= 8; out.push((bits >> n) as u8); }
        }
        out
    }
    pub fn i16s(&self, key: &str) -> Vec<i16> { self.bytes(key).chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]])).collect() }
}
/// Opens the hand for a model of this size, at 90 % of life size.
pub fn open_hand(radius: f64, low: V3) -> &'static mut hand::Hand {
    let a = Asset::read();
    let n = a.numbers("n")[0] as usize;
    arg(0, &[a.numbers("vs")[0], a.numbers("reach")[0], 0.9, radius, low[0], low[1], low[2]]);
    for (at, key) in [(7, "gaps"), (13, "curls"), (16, "arm"), (19, "across"), (22, "wrist"), (25, "joints"), (76, "rest")] { arg(at, &a.numbers(key)); }
    let probes: Vec<f32> = a.bytes("probes").chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect();
    unsafe {
        hand::hand_open(n, a.i16s("vb").as_ptr(), a.i16s("nb").as_ptr(), a.bytes("wb").as_ptr(), a.i16s("poses").as_ptr(), probes.as_ptr(), probes.len() / 5);
        hand::hand().unwrap()
    }
}
