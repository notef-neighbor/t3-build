//! Stress for any force: against the plain formula, and against many directions.
mod common;
use common::*;
use t3_kernel::{fea::*, math::*};

/// A block of 6 × 4 × 4 mm cut into tetrahedra, with positive semidefinite Q = AᵀA per element and a shift per node.
struct Study { nodes: &'static [f32], tets: &'static [u32], tris: &'static [u32], owner: &'static [u32], disp: &'static [f32], q: Vec<[f64; 6]> }
fn study(seed: u64) -> Study {
    let mut dice = Dice::new(seed);
    let (dim, mut nodes, mut tets) = ([6usize, 4, 4], Vec::new(), Vec::new());
    for z in 0..=dim[2] { for y in 0..=dim[1] { for x in 0..=dim[0] { nodes.extend([x as f32, y as f32, z as f32]); } } }
    let id = |x: usize, y: usize, z: usize| (x + (dim[0] + 1) * (y + (dim[1] + 1) * z)) as u32;
    // Kuhn: six tetrahedra per cube along its diagonal, so neighbours share their faces.
    for z in 0..dim[2] { for y in 0..dim[1] { for x in 0..dim[0] { for way in [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]] {
        let mut at = [x, y, z];
        tets.push(id(at[0], at[1], at[2]));
        for k in way { at[k] += 1; tets.push(id(at[0], at[1], at[2])); }
    } } } }
    let mut faces = std::collections::BTreeMap::new();
    for (e, t) in tets.chunks_exact(4).enumerate() { for skip in 0..4 {
        let f: Vec<u32> = (0..4).filter(|j| *j != skip).map(|j| t[j]).collect();
        let mut key = f.clone(); key.sort();
        if faces.remove(&key).is_none() { faces.insert(key, (f, e as u32)); }
    } }
    let q = (0..tets.len() / 4).map(|_| {
        let a: [V3; 3] = [0; 3].map(|_| [0; 3].map(|_| dice.within(-1.0, 1.0)));
        let g = |i: usize, j: usize| (0..3).map(|k| a[k][i] * a[k][j]).sum();
        [g(0, 0), g(1, 1), g(2, 2), g(0, 1), g(0, 2), g(1, 2)]
    }).collect();
    let disp = (0..nodes.len() * 3).map(|_| dice.within(-0.01, 0.01) as f32).collect();
    let (tris, owner): (Vec<_>, Vec<_>) = faces.into_values().unzip();
    Study { nodes: keep(nodes), tets: keep(tets), tris: keep(tris.concat()), owner: keep(owner), disp: keep(disp), q }
}
fn open(s: &Study, frame: Option<[V3; 3]>) -> usize {
    let q = keep(s.q.iter().flatten().map(|x| *x as f32).collect::<Vec<_>>());
    let frame = frame.map_or(core::ptr::null(), |f| keep(f.concat()).as_ptr());
    unsafe { fea_open(s.nodes.as_ptr(), s.nodes.len() / 3, s.tets.as_ptr(), q.as_ptr() as *const u8, core::ptr::null(), 0, s.q.len(), s.disp.as_ptr(), s.tris.as_ptr(), s.owner.as_ptr(), s.owner.len(), frame) }
}
fn stress(q: &[f64; 6], f: V3) -> f64 {
    (q[0]*f[0]*f[0] + q[1]*f[1]*f[1] + q[2]*f[2]*f[2] + 2.0 * (q[3]*f[0]*f[1] + q[4]*f[0]*f[2] + q[5]*f[1]*f[2])).max(0.0).sqrt()
}
fn ask(id: usize, f: V3) -> (f64, usize) { let [x, y, z] = f.map(|v| v as f32); let top = unsafe { fea_stress(id, x, y, z) }; (top as f64, out::<1>(0)[0] as usize) }

#[test]
fn every_element_follows_the_formula() {
    let _one = alone();
    let s = study(1);
    let (id, mut dice, mut each) = (open(&s, None), Dice::new(2), vec![0f32; s.q.len()]);
    for _ in 0..200 {
        let f = scale(dice.direction(), dice.within(0.1, 300.0));
        let (top, at) = ask(id, f);
        unsafe { fea_each(id, each.as_mut_ptr()); }
        let exact: Vec<f64> = s.q.iter().map(|q| stress(q, f)).collect();
        let most = exact.iter().fold(0f64, |a, x| a.max(*x));
        for (a, b) in each.iter().zip(&exact) { assert!((*a as f64 - b).abs() < 1e-5 * most, "{a} {b}"); }
        assert!((top - most).abs() < 1e-6 * most && (exact[at] - most).abs() < 1e-6 * most);
    }
    assert_eq!(ask(id, [0.0; 3]).0, 0.0);
}

#[test]
fn sixteen_bits_are_enough() {
    let _one = alone();
    let s = study(3);
    let scales: &[f32] = keep(s.q.iter().map(|q| (q.iter().fold(0f64, |a, x| a.max(x.abs())) / 32767.0) as f32).collect());
    let packed = keep(s.q.iter().zip(scales).flat_map(|(q, k)| q.map(|x| (x / *k as f64).round() as i16)).collect::<Vec<_>>());
    let one = keep(vec![s.q.iter().flatten().fold(0f64, |a, x| a.max(x.abs())) as f32 / 32767.0]);
    let same = keep(s.q.iter().flat_map(|q| q.map(|x| (x / one[0] as f64).round() as i16)).collect::<Vec<_>>());
    let mut dice = Dice::new(4);
    for (q, k) in [(packed, scales), (same, &*one)] {
        let id = unsafe { fea_open(s.nodes.as_ptr(), s.nodes.len() / 3, s.tets.as_ptr(), q.as_ptr() as *const u8, k.as_ptr(), k.len(), s.q.len(), s.disp.as_ptr(), s.tris.as_ptr(), s.owner.as_ptr(), s.owner.len(), core::ptr::null()) };
        for _ in 0..200 {
            let f = scale(dice.direction(), 20.0);
            let most = s.q.iter().fold(0f64, |a, q| a.max(stress(q, f)));
            assert!((ask(id, f).0 / most - 1.0).abs() < 5e-4);
        }
    }
}

#[test]
fn no_direction_is_weaker_than_the_weakest() {
    let _one = alone();
    for seed in 5..9 {
        let s = study(seed);
        let id = open(&s, None);
        let per_newton = unsafe { fea_weakest(id) };
        let [x, y, z, at] = out::<4>(0);
        assert!((len([x, y, z]) - 1.0).abs() < 1e-9);
        assert!((stress(&s.q[at as usize], [x, y, z]) / per_newton - 1.0).abs() < 1e-6);
        let mut dice = Dice::new(seed);
        for _ in 0..2000 { let d = dice.direction(); assert!(s.q.iter().fold(0f64, |a, q| a.max(stress(q, d))) <= per_newton * (1.0 + 1e-7)); }
    }
}

#[test]
fn a_frame_changes_nothing_that_goes_in_or_out() {
    let _one = alone();
    let s = study(10);
    let turn = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|e| qrot(by(norm([1.0, 2.0, -1.0]), 37.0), e));
    let frame: [V3; 3] = core::array::from_fn(|k| scale(turn[k], [40.0, 3.0, 0.5][k])); // g = frame · f
    let back: [V3; 3] = core::array::from_fn(|k| scale(turn[k], 1.0 / [40.0, 3.0, 0.5][k])); // f = backᵀ · g
    let q = s.q.iter().map(|q| {
        let m = [[q[0], q[3], q[4]], [q[3], q[1], q[5]], [q[4], q[5], q[2]]];
        let g = |a: usize, b: usize| dot(back[a], m.map(|r| dot(r, back[b])));
        [g(0, 0), g(1, 1), g(2, 2), g(0, 1), g(0, 2), g(1, 2)]
    }).collect();
    let disp = s.disp.chunks_exact(9).flat_map(|d| (0..9).map(|i| (0..3).map(|k| back[i / 3][k] * d[k * 3 + i % 3] as f64).sum::<f64>() as f32).collect::<Vec<_>>()).collect();
    let framed = Study { q, disp: keep(disp), ..s };
    let (a, b, f) = (open(&s, None), open(&framed, Some(frame)), [3.0, -7.0, 5.0]);
    assert!((ask(a, f).0 / ask(b, f).0 - 1.0).abs() < 1e-5);
    let n = s.owner.len() * 9;
    let paint = |id| { let (mut p, mut m, mut c) = (vec![0f32; n], vec![0f32; n], vec![0f32; n]); unsafe { fea_paint(id, 3.0, -7.0, 5.0, 2.0, 9.0, p.as_mut_ptr(), m.as_mut_ptr(), c.as_mut_ptr()); } (p, c) };
    let (x, y) = (paint(a), paint(b));
    for (p, q) in x.0.iter().zip(&y.0).chain(x.1.iter().zip(&y.1)) { assert!((p - q).abs() < 1e-3, "{p} {q}"); }
    let (wa, da) = unsafe { (fea_weakest(a), out::<4>(0)) };
    let (wb, db) = unsafe { (fea_weakest(b), out::<4>(0)) };
    assert!((wa / wb - 1.0).abs() < 1e-5 && da[3] == db[3] && dot([da[0], da[1], da[2]], [db[0], db[1], db[2]]).abs() > 1.0 - 1e-6);
}

#[test]
fn bending_and_colors() {
    let _one = alone();
    let s = study(11);
    let (id, n) = (open(&s, None), s.owner.len() * 9);
    let (mut p, mut m, mut c) = (vec![0f32; n], vec![0f32; n], vec![0f32; n]);
    let top = ask(id, [0.0, 0.0, -10.0]);
    unsafe { fea_paint(id, 0.0, 0.0, -10.0, 5.0, top.0 as f32, p.as_mut_ptr(), m.as_mut_ptr(), c.as_mut_ptr()); }
    for (i, t) in s.tris.iter().enumerate() { for k in 0..3 {
        let t = *t as usize;
        assert!((p[i * 3 + k] - (s.nodes[t * 3 + k] - 50.0 * s.disp[t * 9 + 6 + k])).abs() < 1e-4);
    } }
    for m in m.chunks_exact(3) { assert!((m[0] * m[0] + m[1] * m[1] + m[2] * m[2] - 1.0).abs() < 1e-5); }
    if let Some(i) = s.owner.iter().position(|o| *o as usize == top.1) { assert_eq!(c[i * 9..i * 9 + 3], [0.93, 0.28, 0.25]); }
}

#[test]
fn a_cut_is_closed_and_leaves_the_right_volume() {
    let _one = alone();
    let mut s = study(12);
    s.disp = keep(vec![0f32; s.nodes.len() * 3]);
    let (id, most) = (open(&s, None), 2 * (s.owner.len() + s.q.len()));
    ask(id, [1.0, 0.0, 0.0]);
    let (mut p, mut m, mut c) = (vec![0f32; most * 9], vec![0f32; most * 9], vec![0f32; most * 9]);
    let volume = |p: &[f32]| p.chunks_exact(9).map(|t| { let q = [0, 3, 6].map(|k| [t[k] as f64, t[k + 1] as f64, t[k + 2] as f64]); dot(q[0], cross(q[1], q[2])) / 6.0 }).sum::<f64>();
    let area = |p: &[f32]| p.chunks_exact(9).map(|t| { let q = [0, 3, 6].map(|k| [t[k] as f64, t[k + 1] as f64, t[k + 2] as f64]); len(cross(sub(q[1], q[0]), sub(q[2], q[0]))) / 2.0 }).sum::<f64>();
    let mut cut = |n: V3, d: f64| unsafe {
        let n = norm(n).map(|x| x as f32);
        let count = fea_cut(id, n[0], n[1], n[2], d as f32, 1.0, p.as_mut_ptr(), m.as_mut_ptr(), c.as_mut_ptr(), most);
        (count, out::<1>(0)[0] as usize, p[..count * 9].to_vec(), m[..count * 9].to_vec())
    };
    // The surface of the study is not oriented, so only the face of the cut has a sign of its own.
    let (count, skin, places, normals) = cut([1.0, 0.0, 0.0], 2.5);
    assert!((area(&places[skin * 9..]) - 16.0).abs() < 1e-4);
    assert!((area(&places[..skin * 9]) - (16.0 + 2.5 * 16.0)).abs() < 1e-4);
    assert!(normals[skin * 9..].chunks_exact(3).all(|n| n == [1.0, 0.0, 0.0]) && places.chunks_exact(3).all(|p| p[0] <= 2.5 + 1e-5));
    assert!(volume(&places[skin * 9..count * 9]) > 0.0, "the face of the cut looks out of what is left");
    // Aslant through the middle: half of the block has the same face from either side.
    let (n, d) = ([0.3, 0.8, -0.5], dot(norm([0.3, 0.8, -0.5]), [3.0, 2.0, 2.0]));
    let (a, sa, pa, _) = cut(n, d);
    let (b, sb, pb, _) = cut(scale(n, -1.0), -d);
    assert!((area(&pa[sa * 9..a * 9]) - area(&pb[sb * 9..b * 9])).abs() < 1e-3);
    assert!((area(&pa[..sa * 9]) + area(&pb[..sb * 9]) - 2.0 * (24.0 + 24.0 + 16.0)).abs() < 1e-3);
    assert_eq!(cut([1.0, 0.0, 0.0], -1.0).0, 0);
    let all = cut([1.0, 0.0, 0.0], 7.0);
    assert_eq!((all.0, all.1), (s.owner.len(), s.owner.len()));
}

#[test]
fn a_closed_study_makes_room_for_the_next() {
    let _one = alone();
    let (a, b) = (open(&study(13), None), open(&study(14), None));
    unsafe { fea_close(a); }
    assert_eq!(open(&study(15), None), a);
    assert_ne!(a, b);
}
