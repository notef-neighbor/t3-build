//! Picking and snapping: the tree gives the answers of a search over all triangles.
mod common;
use common::*;
use t3_kernel::{bvh::*, math::*, scene::*};

fn corner(v: &[f32]) -> impl Fn(usize) -> [f32; 3] + '_ { |i| [v[i * 3], v[i * 3 + 1], v[i * 3 + 2]] }

#[test]
fn a_ray_hits_the_same_triangle_with_and_without_the_tree() {
    for (seed, (v, f)) in [hills(40), rod(9.0, 30.0, [20.0, 20.0, 0.0], 1), cuboid([30.0; 3], [20.0, 20.0, 0.0])].into_iter().enumerate() {
        let (tree, mut dice, mut hits) = (Bvh::new(corner(&v), &f), Dice::new(seed as u64 + 3), 0);
        for _ in 0..3000 {
            let from = mad([20.0, 20.0, 0.0], dice.direction(), 70.0);
            let to = [dice.within(0.0, 40.0), dice.within(0.0, 40.0), dice.within(-6.0, 6.0)];
            let rd = norm(sub(to, from));
            let (a, b) = (tree.ray(from, rd, f64::INFINITY, |_| false), ray_all(corner(&v), &f, from, rd, f64::INFINITY, |_| false));
            assert_eq!(a.map(|h| (h.t, h.tri)), b.map(|h| (h.t, h.tri)));
            hits += a.is_some() as usize;
        }
        assert!(hits > 500, "{hits}");
    }
}

#[test]
fn a_ray_along_an_axis_and_through_a_shared_edge_is_not_lost() {
    let (v, f) = cuboid([10.0; 3], [0.0; 3]);
    let tree = Bvh::new(corner(&v), &f);
    for k in 0..3 { for sign in [1.0, -1.0] {
        let (mut ro, mut rd) = ([0.0; 3], [0.0; 3]);
        ro[k] = -50.0 * sign; rd[k] = sign;
        let hit = tree.ray(ro, rd, f64::INFINITY, |_| false).unwrap();
        assert_eq!(hit.t, 45.0);
        assert_eq!(hit.tri, ray_all(corner(&v), &f, ro, rd, f64::INFINITY, |_| false).unwrap().tri);
    } }
}

#[test]
fn the_nearest_place_is_the_same_with_and_without_the_tree() {
    let (v, f) = hills(30);
    let (tree, mut dice) = (Bvh::new(corner(&v), &f), Dice::new(8));
    for _ in 0..2000 {
        let p = [dice.within(-9.0, 39.0), dice.within(-9.0, 39.0), dice.within(-20.0, 20.0)];
        let (a, b) = (tree.nearest(p, 15.0), nearest_all(corner(&v), &f, p, 15.0));
        assert_eq!(a.as_ref().map(|n| n.dd), b.as_ref().map(|n| n.dd));
        if let Some(n) = a { assert!((len(sub(n.at, p)) - n.dd.sqrt()).abs() < 1e-9 && n.dd <= 225.0); }
    }
}

#[test]
fn trees_come_one_by_one_and_change_no_answer() {
    let _one = alone();
    unsafe {
        scene_clear();
        for i in 0..4 { still(cuboid([8.0; 3], [i as f64 * 12.0, 0.0, 0.0])); }
        let (mats, mut dice) = (vec![IDENT; 4], Dice::new(5));
        let rays: Vec<(V3, V3)> = (0..200).map(|_| { let from = mad([18.0, 0.0, 0.0], dice.direction(), 80.0); (from, norm(sub([dice.within(-6.0, 42.0), dice.within(-5.0, 5.0), 0.0], from))) }).collect();
        let ask = |shown: &[u8; 4]| rays.iter().map(|(o, d)| { arg(0, o); arg(3, d); let p = pick(mats.as_ptr() as *const f32, shown.as_ptr(), 1e9); (p, if p < 0 { [0.0; 8] } else { out::<8>(0) }) }).collect::<Vec<_>>();
        let before = ask(&[1; 4]);
        for left in [3, 2, 1, 0, 0] { assert_eq!(part_tree_next(), left); assert_eq!(ask(&[1; 4]), before); }
        assert!(before.iter().any(|h| h.0 == 1) && ask(&[1, 0, 1, 1]).iter().all(|h| h.0 != 1), "a hidden part is not hit");
    }
}

#[test]
fn picking_follows_a_moved_part_and_the_height_of_the_print() {
    let _one = alone();
    unsafe {
        scene_clear();
        still(cuboid([10.0; 3], [0.0; 3]));
        let m = from_pose([100.0, 0.0, 0.0], by([0.0, 1.0, 0.0], 90.0));
        arg(0, &[100.0, 0.0, 50.0, 0.0, 0.0, -1.0]);
        assert_eq!(pick(m.as_ptr(), [1u8].as_ptr(), 1e9), 0);
        let o = out::<8>(0);
        assert!((o[0] - 45.0).abs() < 1e-5 && (o[4] - 5.0).abs() < 1e-5, "{o:?}");
        assert!((o[5].abs() - 5.0).abs() < 1e-5, "the top is a side of the resting part");
        arg(0, &[100.0, 0.0, 50.0, 0.0, 0.0, -1.0]);
        assert_eq!(pick(m.as_ptr(), [1u8].as_ptr(), 0.0), 0, "below a print that has reached z = 0 the ray goes on to the bottom");
        assert!((out::<1>(0)[0] - 55.0).abs() < 1e-5);
        arg(0, &[0.0, 0.0, 9.0]);
        assert!(snap(0, 100.0) >= 0);
        assert_eq!(out::<7>(0), [0.0, 0.0, 5.0, 0.0, 0.0, 1.0, 4.0]);
        arg(0, &[0.0, 0.0, 9.0]);
        assert_eq!(snap(0, 3.0), -1);
    }
}

#[test]
fn soup_is_flat_or_rounded_by_the_crease() {
    let _one = alone();
    unsafe {
        scene_clear();
        still(rod(10.0, 30.0, [0.0; 3], 2));
        let n = PARTS[0].f.len() * 3;
        let (mut pos, mut nor) = (vec![0f32; n], vec![0f32; n]);
        part_soup(0, 1.0, pos.as_mut_ptr(), nor.as_mut_ptr());
        for (p, m) in pos.chunks_exact(9).zip(nor.chunks_exact(9)) { assert_eq!(&m[..3], &m[3..6]); let _ = p; }
        part_soup(0, 0.8, pos.as_mut_ptr(), nor.as_mut_ptr());
        let mut round = 0;
        for (p, m) in pos.chunks_exact(3).zip(nor.chunks_exact(3)) {
            if m[2].abs() < 0.5 { round += 1; assert!((m[0] * p[0] + m[1] * p[1]) / 10.0 > 0.9999, "{p:?} {m:?}"); } else { assert_eq!(m[2].abs(), 1.0); }
        }
        assert!(round > 200);
    }
}
