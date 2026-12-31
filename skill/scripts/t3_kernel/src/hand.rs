//! The hand of `Try it`: its sculpted mesh from hand_mesh.json, and what stands for it in collision checks.
use crate::{io3, math::*, rig::*, view, view_mut, IO};
use alloc::{boxed::Box, vec::Vec};

pub const BONES: usize = 17;
pub const TIP_BALL: f64 = 4.0; // mm; a ball inside the flesh that touches the skin at one point
const FOREARM: usize = 1;
const THUMB_TIP: usize = 4;
pub const INDEX_TIP: usize = 7;
fn is_tip(b: usize) -> bool { b == THUMB_TIP || b == INDEX_TIP }

/// Balls of the hand for one pose, from its contact point. kind: 0 flesh, 1 meant to touch, 2 forearm.
pub struct Shape { pub xyz: Vec<[f32; 3]>, pub r: Vec<f32>, pub kind: Vec<u8> }
/// A point of the skin that follows one bone: its place, and the middle of a ball that touches it from inside.
#[derive(Clone, Copy)]
pub struct Pad { pub bone: usize, pub skin: V3, pub inside: V3 }

pub struct Hand {
    pub scale: f64, pub radius: f64, pub low: V3, pub gaps: [f64; 6], pub curls: [f64; 3], pub arm: V3, pub across: [f64; 2], pub wrist: V3,
    poses: Vec<f32>, balls: Vec<(usize, V3, f64)>, tips: Vec<Pad>, pub pads: Vec<Pad>, pub rig: Rig,
    pub shapes: Vec<(u32, f64, [Shape; 3])>, tips_at: Vec<(f64, Vec<[f32; 3]>)>, forms: [Option<Box<Form>>; 4],
    pos: Vec<V3>, nor: Vec<V3>, bones: Vec<[(u8, f64); 4]>,
}
static mut HAND: Option<Hand> = None;
pub unsafe fn hand() -> Option<&'static mut Hand> { HAND.as_mut() }

/// IO: 0 size per unit, 1 reach, 2 scale, 3 radius of the model, 4 its lowest corner, 7 six gaps, 13 three curls, 16 arm, 19 across,
/// 22 wrist, 25 place of each joint (17 × 3), 76 turn of each bone in the sculpted hand (17 quaternions, w first).
#[no_mangle]
pub unsafe extern "C" fn hand_open(n: usize, vb: *const i16, nb: *const i16, wb: *const u8, poses: *const i16, probes: *const f32, np: usize) {
    let (vs, reach) = (IO[0], IO[1]);
    let (vb, nb, wb) = (view(vb, n * 3), view(nb, n * 3), view(wb, n * 5));
    let pos: Vec<V3> = vb.chunks_exact(3).map(|p| [0, 1, 2].map(|k| p[k] as f64 * vs)).collect();
    let nor: Vec<V3> = nb.chunks_exact(3).map(|p| [0, 1, 2].map(|k| p[k] as f64 / 32767.0)).collect();
    let bones: Vec<_> = wb.chunks_exact(5).map(|w| {
        let (a, b) = (w[3] as f64 / 255.0, w[4] as f64 / 255.0);
        [(w[0], a), (w[1], b), (w[2], (1.0 - a - b).max(0.0)), (0, 0.0)]
    }).collect();
    let poses: Vec<f32> = view(poses, KEYS * BONES * 12).iter().enumerate().map(|(i, &x)| (x as f64 / 32767.0 * if i % 12 < 9 { 1.0 } else { reach }) as f32).collect();
    let rig = Rig::new(&poses, core::array::from_fn(|b| io3(25 + b * 3)), core::array::from_fn(|b| qnorm([0, 1, 2, 3].map(|k| IO[76 + b * 4 + k]))));

    let pad = |i: usize| Pad { bone: bones[i][0].0 as usize, skin: pos[i], inside: mad(pos[i], nor[i], -TIP_BALL) };
    let firm = |i: &usize| bones[*i][0].1 > 0.6; // follows one bone
    let tips = (0..n).step_by(2).filter(firm).map(pad).filter(|p| is_tip(p.bone)).collect();
    // The back of the hand closes on nothing, but a thumb also touches with its sides. One point in two is enough.
    let palmar = |i: &usize| (2..=THUMB_TIP).contains(&(bones[*i][0].0 as usize)) || dot(nor[*i], qrot(rig.rest[bones[*i][0].0 as usize], [0.0, 0.0, 1.0])) < 0.25;
    let pads = (0..n).filter(firm).filter(palmar).step_by(2).map(pad).filter(|p| p.bone != FOREARM).collect();

    let raw: Vec<_> = view(probes, np * 5).chunks_exact(5).filter(|b| !is_tip(b[0] as usize))
        .map(|b| (b[0] as usize, [b[1] as f64, b[2] as f64, b[3] as f64], b[4] as f64)).collect();
    let keys: Vec<f64> = raw.iter().map(|b| -b.2).collect(); // the big ones first
    HAND = Some(Hand {
        scale: IO[2], radius: IO[3], low: io3(4), gaps: core::array::from_fn(|k| IO[7 + k]), curls: io3(13), arm: io3(16), across: [IO[19], IO[20]], wrist: io3(22),
        balls: order_by(&keys).iter().map(|&i| raw[i as usize]).collect(),
        poses, tips, pads, rig, shapes: Vec::new(), tips_at: Vec::new(), forms: [None, None, None, None], pos, nor, bones,
    });
}
pub fn between(stops: &[f64], x: f64) -> [(usize, f64); 2] {
    let mut k = 0;
    while k < stops.len() - 2 && stops[k + 1] < x { k += 1; }
    let u = ((x - stops[k]) / (stops[k + 1] - stops[k])).clip(0.0, 1.0);
    [(k, 1.0 - u), (k + 1, u)]
}
type Bones = [f32; BONES * 12];
fn bone_mul(m: &Bones, b: usize, p: V3) -> V3 {
    let o = b * 12;
    [0, 1, 2].map(|r| m[o + r] as f64 * p[0] + m[o + 3 + r] as f64 * p[1] + m[o + 6 + r] as f64 * p[2] + m[o + 9 + r] as f64)
}
#[inline(always)]
pub fn f3(p: V3) -> [f32; 3] { p.map(|x| x as f32) }
#[inline(always)]
pub fn f6(p: [f32; 3]) -> V3 { p.map(|x| x as f64) }

impl Hand {
    /// The key poses mixed as matrices. A pinch is planned with these, because its two fingers hardly bend between two keys.
    fn mixed(&self, gap: f64, curl: f64) -> Bones {
        let mut out = [0f32; BONES * 12];
        for (c, w) in between(&self.curls, curl) {
            for (g, u) in between(&self.gaps, gap) {
                if w * u <= 0.0 { continue; }
                let from = (c * 6 + g) * BONES * 12;
                for (o, &m) in out.iter_mut().zip(&self.poses[from..]) { *o = (*o as f64 + m as f64 * w * u) as f32; }
            }
        }
        out
    }
    /// Skin of the two fingertips of a pinch.
    pub fn tips_at(&mut self, gap: f64) -> &[[f32; 3]] {
        let i = self.tips_at.iter().position(|t| t.0 == gap).unwrap_or_else(|| {
            let m = self.mixed(gap, 0.0);
            let list = self.tips.iter().map(|t| f3(bone_mul(&m, t.bone, t.skin))).collect();
            self.tips_at.push((gap, list));
            self.tips_at.len() - 1
        });
        &self.tips_at[i].1
    }
    /// The narrowest pinch, in steps of 0.25 mm, that lets a round knob through without cutting into the fingertips.
    pub fn pinch_for(&mut self, wide: f64, a: V3) -> f64 {
        let r = wide / 2.0 / self.scale;
        let need = r * r;
        let (mut lo, mut hi) = (0u32, self.gaps[5] as u32 * 4);
        while lo < hi {
            let mid = (lo + hi) >> 1;
            if self.tips_at(mid as f64 / 4.0).iter().all(|p| { let c = cross(f6(*p), a); dot(c, c) >= need }) { hi = mid; } else { lo = mid + 1; }
        }
        lo as f64 / 4.0
    }
    pub fn form(&mut self, grip: u32) -> &Form {
        let k = grip as usize & 3;
        if self.forms[k].is_none() { self.forms[k] = Some(Box::new(Form::new(self, grip))); }
        self.forms[k].as_ref().unwrap()
    }
    /// The hand as balls in three stages of closing.
    pub fn shapes(&mut self, grip: u32, gap: f64) -> usize {
        if let Some(i) = self.shapes.iter().position(|s| s.0 == grip && s.1 == gap) { return i; }
        let from = self.form(grip).contact;
        let made = [0, 1, 2].map(|stage| {
            let (mixed, posed) = if grip == PINCH { (Some(self.mixed(gap, self.curls[stage])), None) } else { (None, Some(self.rig.pose(self, grip, gap, STAGES[stage]))) };
            let place = |b: usize, p: V3| f3(match (&mixed, &posed) { (Some(m), _) => bone_mul(m, b, p), (_, Some(q)) => sub(put(q, b, p), from), _ => p });
            let tips = || self.tips.iter().step_by(4);
            let kind = |b: usize| if b == FOREARM { 2 } else if touches(grip, b) { 1 } else { 0 };
            Shape {
                xyz: self.balls.iter().map(|b| place(b.0, b.1)).chain(tips().map(|t| place(t.bone, t.inside))).collect(),
                r: self.balls.iter().map(|b| b.2 as f32).chain(tips().map(|_| TIP_BALL as f32)).collect(),
                kind: self.balls.iter().map(|b| kind(b.0)).chain(tips().map(|t| kind(t.bone))).collect(),
            }
        });
        self.shapes.push((grip, gap, made));
        self.shapes.len() - 1
    }
}
/// Which bones lie on the model in a grip.
fn touches(grip: u32, b: usize) -> bool { match grip { PINCH => is_tip(b), PRESS => b == INDEX_TIP, _ => b != FOREARM } }

/// One step of curved subdivision, ready for the GPU: place 3 f32, normal 3 f32, tone 4 f32, nail 3 f32, share 4 f32, bones 4 u8
/// (72 bytes per point). It makes the outline round without a larger file. `nails`: 5 × (place 3, frame 9, span 3).
/// Room for 4 × the points of the file. Returns the number of points.
#[no_mangle]
pub unsafe extern "C" fn hand_mesh(faces: *const u16, nf: usize, tone: *const u8, nails: *const f64, out: *mut f32, index: *mut u16) -> usize {
    let Some(h) = hand() else { return 0 };
    let n = h.pos.len();
    let (mut pos, mut nor, mut bones) = (h.pos.clone(), h.nor.clone(), h.bones.clone());
    let mut tones: Vec<[f64; 4]> = view(tone, n * 4).chunks_exact(4).map(|t| [0, 1, 2, 3].map(|k| t[k] as f64 / 255.0)).collect();
    let mut halves = Table::new();
    let mut half = |i: usize, j: usize| {
        let place = pos.len();
        if let Some(old) = halves.put((i.min(j) * n + i.max(j)) as i64, place as u32) { return old as u16; }
        let (a, b, na, nb) = (pos[i], pos[j], nor[i], nor[j]);
        let d = sub(b, a);
        pos.push(add(scale(add(a, b), 0.5), scale(sub(scale(nb, dot(d, nb)), scale(na, dot(d, na))), 0.125)));
        nor.push(norm(add(na, nb)));
        tones.push([0, 1, 2, 3].map(|k| (tones[i][k] + tones[j][k]) / 2.0));
        let (mut mix, mut used) = ([(255u8, 0f64); 6], 0);
        for (b, w) in bones[i].iter().take(3).chain(bones[j].iter().take(3)) {
            let k = mix[..used].iter().position(|m| m.0 == *b).unwrap_or(used);
            if k == used { used += 1; }
            mix[k] = (*b, mix[k].1 + w / 2.0);
        }
        for a in 1..used { let mut k = a; while k > 0 && mix[k].1 > mix[k - 1].1 { mix.swap(k, k - 1); k -= 1; } }
        bones.push([0, 1, 2, 3].map(|k| if k < used { mix[k] } else { (0, 0.0) }));
        place as u16
    };
    for (f, o) in view(faces, nf).chunks_exact(3).zip(view_mut(index, nf * 4).chunks_exact_mut(12)) {
        let [a, b, c] = [f[0], f[1], f[2]];
        let (ab, bc, ca) = (half(a as usize, b as usize), half(b as usize, c as usize), half(c as usize, a as usize));
        o.copy_from_slice(&[a, ab, ca, ab, b, bc, ca, bc, c, ab, bc, ca]);
    }
    let nails = view(nails, 75);
    for (i, o) in view_mut(out, pos.len() * 18).chunks_exact_mut(18).enumerate() {
        let b = bones[i];
        // Place on the finger nail: across, from the cuticle (0) to the free edge (1), out of the back of the finger.
        let mut nail = [0.0, -9.0, 0.0];
        if b[0].0 >= 2 {
            let m = &nails[(b[0].0 as usize - 2) / 3 * 15..];
            let d = sub(pos[i], [m[0], m[1], m[2]]);
            let r = |k: usize| dot(d, [m[k], m[k + 1], m[k + 2]]);
            nail = [r(3) / m[14], (r(6) - m[12]) / (m[13] - m[12]), r(9) / m[14]];
        }
        let sum: f64 = b.iter().map(|x| x.1).sum();
        o[..3].copy_from_slice(&f3(pos[i]));
        o[3..6].copy_from_slice(&f3(nor[i]));
        o[6..10].copy_from_slice(&tones[i].map(|x| x as f32));
        o[10..13].copy_from_slice(&f3(nail));
        for k in 0..4 { o[13 + k] = (b[k].1 / sum) as f32; }
        o[17] = f32::from_le_bytes(b.map(|x| x.0));
    }
    pos.len()
}
