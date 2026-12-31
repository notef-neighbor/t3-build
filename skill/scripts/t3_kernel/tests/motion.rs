//! Parts that move, the assembly that falls, and the room that both leave.
mod common;
use common::*;
use t3_kernel::{math::*, scene::*, sim::*, space::*};

const STEP: f64 = 1.0 / 60.0;
/// A cube of 20 mm and 10 g.
fn cube(lift: f64, com: V3) {
    let hull = keep((0..8).flat_map(|i| [0, 1, 2].map(|k| if i >> k & 1 == 1 { 10f32 } else { -10.0 })).collect::<Vec<_>>());
    let give = 6.0 / (10.0 * 400.0);
    arg(0, &[10.0, give, give, give, com[0], com[1], com[2], lift]);
    unsafe { body_open(hull.as_ptr(), 8); }
}
fn step(tilt: f64, grab: Option<(V3, V3)>) -> [f64; 10] {
    let (l, t) = grab.unwrap_or(([0.0; 3], [0.0; 3]));
    arg(0, &[tilt, 0.6, 0.22, grab.is_some() as u8 as f64, l[0], l[1], l[2], t[0], t[1], t[2]]);
    unsafe { body_step(STEP); }
    out(0)
}

#[test]
fn it_falls_like_a_stone_and_comes_to_rest() {
    let _one = alone();
    cube(100.0, [0.0, 0.0, 10.0]);
    let mut o = [0.0; 10];
    for _ in 0..6 { o = step(0.0, None); }
    let t = 6.0 * STEP;
    assert!((100.0 - o[2] - 9810.0 * t * t / 2.0).abs() < 1.5, "{}", o[2]); // with 8 steps per picture and some air
    let mut hit = 0f64;
    for _ in 0..240 { o = step(0.0, None); hit = hit.max(o[8]); }
    assert!(o[2].abs() < 0.3 && hit > 0.0 && o[9] < 0.5, "{o:?} {hit}");
    let last = o;
    for _ in 0..30 { o = step(0.0, None); }
    assert!((o[2] - last[2]).abs() < 0.05 && o[8] < 0.2 && o[9] < 0.5, "it stays down: {o:?} {last:?}");
}

#[test]
fn the_quaternion_stays_a_turn_while_it_tumbles() {
    let _one = alone();
    cube(60.0, [0.0, 0.0, 10.0]);
    for i in 0..400 {
        let o = step(if i > 120 { 30.0 } else { 0.0 }, None);
        assert!((o[3] * o[3] + o[4] * o[4] + o[5] * o[5] + o[6] * o[6] - 1.0).abs() < 1e-9 && o.iter().all(|x| x.is_finite()));
    }
}

#[test]
fn a_held_corner_follows_the_hand() {
    let _one = alone();
    cube(30.0, [0.0, 0.0, 10.0]);
    let (local, to) = ([10.0, 10.0, 10.0], [40.0, 20.0, 80.0]);
    let mut o = [0.0; 10];
    for _ in 0..240 { o = step(0.0, Some((local, to))); }
    // The place of the origin tells the center, 10 mm above it in the body.
    let q = [o[3], o[4], o[5], o[6]];
    let corner = add([o[0], o[1], o[2]], qrot(q, add(local, [0.0, 0.0, 10.0])));
    // The spring gives way by g / 220, less what the damping of one of the 480 steps per second takes.
    let hangs = sub(to, [0.0, 0.0, 9810.0 / 220.0 * (1.0 - 24.0 / 480.0)]);
    assert!(len(sub(corner, hangs)) < 0.01 && (o[7] - 0.0981).abs() < 1e-6, "{corner:?} {}", o[7]);
}

#[test]
fn poses_between_two_frames() {
    let _one = alone();
    let (qa, qb) = (by([0.0, 0.0, 1.0], 0.0), by([0.0, 0.0, 1.0], 90.0));
    let row = |p: [f32; 3], q: Quat| [p[0], p[1], p[2], q[0] as f32, q[1] as f32, q[2] as f32, q[3] as f32];
    let (a, b, mut m) = (row([0.0; 3], qa), row([10.0, 20.0, 30.0], qb.map(|x| -x)), [0f32; 16]);
    unsafe { replay(a.as_ptr(), b.as_ptr(), 1, 0.5, 4.0, m.as_mut_ptr()); }
    let p = mat_pt(&m, [1.0, 0.0, 0.0]);
    let half = 0.5f64.sqrt();
    assert!(len(sub(p, [5.0 + half, 10.0 + half, 19.0])) < 1e-5, "the short way round: {p:?}");
}

#[test]
fn a_crank_goes_round_its_axis() {
    let _one = alone();
    unsafe {
        scene_clear();
        still(cuboid([4.0; 3], [0.0; 3]));
        moving(cuboid([4.0; 3], [0.0; 3]), Some(([0.0, 0.0, 1.0], [10.0, 0.0, 0.0], 720.0)));
        let mut m = [IDENT; 2];
        parts_pose(0.125, 3.0, m.as_mut_ptr() as *mut f32);
        assert!(len(sub(mat_pt(&m[0], [0.0; 3]), [0.0, 0.0, 3.0])) < 1e-6);
        assert!(len(sub(mat_pt(&m[1], [0.0; 3]), [10.0, -10.0, 3.0])) < 1e-5);
    }
}

#[test]
fn the_room_knows_the_whole_motion() {
    let _one = alone();
    let air = |p: V3, without: i32| { arg(0, &p); unsafe { space_air(without, 60.0) } };
    unsafe {
        scene_clear();
        still(cuboid([40.0, 40.0, 10.0], [0.0; 3]));
        let arm = moving(cuboid([30.0, 6.0, 6.0], [15.0, 0.0, 20.0]), Some(([0.0, 0.0, 1.0], [0.0; 3], 360.0))) as i32;
        assert!(air([0.0; 3], -1) < -3.0, "inside: {}", air([0.0; 3], -1));
        assert!((air([0.0, 0.0, -25.0], -1) - 20.0).abs() < 0.8);
        assert!(air([-20.0, 0.0, 20.0], -1) < 1.8, "the arm comes by here later");
        assert!((air([-10.0, 0.0, 20.0], arm) - 15.0).abs() < 0.8, "without the arm only the plate is there");
        // To about one cell of 1.8 mm.
        let mut dice = Dice::new(6);
        for _ in 0..2000 {
            let p = [dice.within(-50.0, 50.0), dice.within(-50.0, 50.0), dice.within(-40.0, 40.0)];
            let exact = len(core::array::from_fn(|k| (p[k].abs() - [20.0, 20.0, 5.0][k]).max(0.0)));
            if exact > 0.0 { assert!((air(p, arm) - exact).abs() < 2.0, "{p:?} {} {exact}", air(p, arm)); }
        }
        scene_clear();
        assert_eq!(air([0.0; 3], -1), f64::INFINITY);
    }
}
