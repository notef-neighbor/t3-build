//! The hand: rigid bones, four grips, fingers that stop at the model, and ways that lead into nothing.
mod common;
use common::*;
use t3_kernel::{grip::*, hand::*, math::*, plan::*, rig::*, scene::*, space::*};

const PARENT: [usize; BONES] = [0, 0, 0, 2, 3, 0, 5, 6, 0, 8, 9, 0, 11, 12, 0, 14, 15];
const NAMES: [&str; 4] = ["pinch", "wrap", "press", "palm"];

fn bones(grip: u32, gap: f64, curl: f64) -> Vec<f32> {
    let mut m = vec![0f32; BONES * 12];
    unsafe { hand_pose(grip, gap, curl, 0.0, core::ptr::null(), -1, -1, m.as_mut_ptr()); }
    m
}
fn moved(m: &[f32], b: usize, p: V3) -> V3 { let o = &m[b * 12..]; [0, 1, 2].map(|r| o[r] as f64 * p[0] + o[3 + r] as f64 * p[1] + o[6 + r] as f64 * p[2] + o[9 + r] as f64) }

/// The largest change of a bone length against the sculpted hand, as a share of it.
fn drift(h: &Hand, m: &[f32]) -> f64 {
    let at = h.rig.joint;
    (2..BONES).filter(|b| PARENT[*b] >= 2).map(|b| {
        let long = len(sub(at[b], at[PARENT[b]]));
        // Both bones have to agree on where their joint is, so that nothing gets longer or comes apart.
        let (own, parent) = (moved(m, b, at[b]), moved(m, PARENT[b], at[b]));
        let now = len(sub(own, moved(m, PARENT[b], at[PARENT[b]])));
        ((now / long - 1.0).abs()).max(len(sub(own, parent)) / long)
    }).fold(0.0, f64::max)
}

#[test]
fn bones_keep_their_length() {
    let _one = alone();
    let h = open_hand(60.0, [-60.0; 3]);
    let mut worst = 0f64;
    for grip in 0..4 { for i in 0..=20 { for gap in [0.0, 3.0, 9.5, 17.0, 30.0] { worst = worst.max(drift(h, &bones(grip, gap, i as f64 / 20.0))); } } }
    assert!(worst < 1e-5, "{worst}");
    for grip in 0..4 { for m in bones(grip, 8.0, 0.4).chunks_exact(12) {
        let c = [0, 3, 6].map(|k| [m[k] as f64, m[k + 1] as f64, m[k + 2] as f64]);
        assert!((dot(c[0], cross(c[1], c[2])) - 1.0).abs() < 1e-5 && dot(c[0], c[1]).abs() < 1e-5, "a turn, no shear");
    } }
}

#[test]
fn a_pinch_still_meets_in_the_origin() {
    let _one = alone();
    let h = open_hand(60.0, [-60.0; 3]);
    let across = [h.across[0], h.across[1], 0.0];
    for gap in h.gaps {
        let m = bones(PINCH, gap, 0.0);
        let near = |bone: usize, side: f64| h.pads.iter().filter(|p| p.bone == bone).map(|p| moved(&m, bone, p.skin)).filter(|p| len(sub(*p, scale(across, dot(*p, across)))) < 4.0)
            .map(|p| dot(p, across) * side).fold(f64::INFINITY, f64::min);
        assert!((near(INDEX_TIP, 1.0) - gap / 2.0).abs() < 1.5 && (near(4, -1.0) - gap / 2.0).abs() < 1.5, "{gap}: {} {}", near(INDEX_TIP, 1.0), near(4, -1.0));
    }
}

#[test]
fn closing_bends_every_finger_toward_the_palm() {
    let _one = alone();
    let h = open_hand(60.0, [-60.0; 3]);
    for grip in [WRAP, PALM] {
        let palm = qrot(h.rig.rest[0], [0.0, 0.0, 1.0]); // out of the back of the hand
        for tip in [7, 10, 13, 16] {
            let high = |curl: f64| dot(moved(&bones(grip, 0.0, curl), tip, h.rig.joint[tip]), palm);
            assert!(high(0.25) < high(0.0) && high(0.5) < high(0.25), "{} {tip}", NAMES[grip as usize]);
        }
    }
}

struct Plan { turn: Turn, side: f64, out: V3, offset: V3, curl: f64, gap: f64, end: f64, local: V3 }
/// From a camera on the side of `from`, with the desk 5 mm below the model.
fn plan(part: usize, grip: u32, from: V3, spot: Option<(V3, V3)>, low: f64) -> Option<Plan> {
    let look = norm(from);
    arg(0, &[scale(look, 420.0).as_slice(), &look, &[0.0, 0.0, 1.0, low - 5.0, 1.5, spot.is_some() as u8 as f64]].concat());
    let (at, n) = spot.unwrap_or(([0.0; 3], [0.0; 3]));
    arg(12, &[at, n].concat());
    arg(18, &[0.0; 12]);
    arg(29, &[spot.is_none() as u8 as f64]);
    if unsafe { hand_plan(part, grip, IDENT.as_ptr()) } == 0 { return None; }
    let o = out::<28>(0);
    let v = |k: usize| [o[k], o[k + 1], o[k + 2]];
    Some(Plan { turn: [v(0), v(3), v(6)], side: o[9], out: v(10), offset: v(13), curl: o[16], gap: o[17], end: o[20], local: v(21) })
}
/// Closes the hand of a plan and tells which fingers touch, the bones, and the skin points in the model.
fn close(h: &Hand, grip: u32, p: &Plan, held: i32, low: f64, much: f64) -> (u32, Vec<f32>, Vec<(usize, V3)>) {
    let at = add(p.local, p.offset);
    let place = [p.turn.concat().as_slice(), &[p.side], &at].concat();
    let mut m = vec![0f32; BONES * 12];
    arg(0, &[p.local[0], p.local[1], p.local[2], 0.0, 0.0, 1.0, low - 5.0]);
    let touch = unsafe { hand_pose(grip, p.gap, p.curl, much, place.as_ptr(), held, p.end as i32, m.as_mut_ptr()) };
    let skin = h.pads.iter().map(|q| (q.bone, add(at, scale(turned(&p.turn, p.side, moved(&m, q.bone, q.skin)), h.scale)))).collect();
    (touch, m, skin)
}
/// Millimeters inside a box or a rod, negative outside.
fn in_box(p: V3, size: V3, at: V3) -> f64 { (0..3).map(|k| size[k] / 2.0 - (p[k] - at[k]).abs()).fold(f64::INFINITY, f64::min) }
fn in_rod(p: V3, r: f64, length: f64) -> f64 { (r - p[0].hypot(p[1])).min(length / 2.0 - p[2].abs()) }

#[test]
fn a_whole_hand_goes_around_a_handle() {
    let _one = alone();
    for r in [10.0, 15.0, 20.0, 26.0] {
        unsafe { scene_clear(); }
        let part = still(rod(r, 150.0, [0.0; 3], 2));
        let h = open_hand(80.0, [-r, -r, -75.0]);
        assert_eq!(unsafe { hand_suggest(part, 0) }, WRAP);
        for from in [[1.0, -1.0, 0.5], [-1.0, 0.2, 0.4]] {
            let p = plan(part, WRAP, from, Some(([r * 0.7, -r * 0.7, 5.0], norm([1.0, -1.0, 0.0]))), -75.0).expect("room for a hand");
            let (touch, m, skin) = close(h, WRAP, &p, -1, -75.0, 1.0);
            let deep: Vec<f64> = skin.iter().map(|(_, q)| in_rod(*q, r, 150.0)).collect();
            assert!(touch.count_ones() >= 4, "radius {r}: {touch:05b}");
            assert!(deep.iter().filter(|d| **d > 1.0).count() * 100 < deep.len(), "radius {r}: {:.2} mm", deep.iter().fold(0f64, |a, d| a.max(*d)));
            assert!(drift(h, &m) < 1e-5);
            // Fingers on one side, palm on the other: it is held, not only touched.
            let near = |bones: core::ops::Range<usize>| skin.iter().filter(|(b, q)| bones.contains(b) && in_rod(*q, r, 150.0) > -3.0).fold([0.0; 3], |a, (_, q)| add(a, norm([q[0], q[1], 0.0])));
            assert!(dot(norm(near(5..17)), norm(near(0..1))) < 0.3, "radius {r}");
        }
    }
}

#[test]
fn one_finger_presses_a_button() {
    let _one = alone();
    unsafe { scene_clear(); }
    still(cuboid([90.0, 60.0, 30.0], [0.0, 0.0, 15.0]));
    let button = still(rod(6.0, 4.0, [10.0, 5.0, 32.0], 2));
    let h = open_hand(60.0, [-45.0, -30.0, 0.0]);
    for from in [[1.0, -1.0, 0.8], [-0.4, -1.0, 1.4]] {
        let p = plan(button, PRESS, from, Some(([10.0, 5.0, 34.0], [0.0, 0.0, 1.0])), 0.0).unwrap();
        assert!(p.out[2] > 0.7, "from above");
        let (_, _, skin) = close(h, PRESS, &p, -1, 0.0, 1.0);
        let low = skin.iter().filter(|(b, _)| *b == INDEX_TIP).map(|(_, q)| q[2]).fold(f64::INFINITY, f64::min);
        assert!((33.0..34.3).contains(&low), "the finger lies on the button: {low}");
        assert!(skin.iter().filter(|(b, _)| *b != INDEX_TIP).all(|(_, q)| in_box(*q, [90.0, 60.0, 30.0], [0.0, 0.0, 15.0]) < 0.0), "nothing else touches");
    }
}

#[test]
fn an_open_hand_lies_on_a_flat_side() {
    let _one = alone();
    unsafe { scene_clear(); }
    let size = [190.0, 150.0, 40.0];
    let part = still(cuboid(size, [0.0, 0.0, 20.0]));
    let h = open_hand(120.0, [-95.0, -75.0, 0.0]);
    assert_eq!(unsafe { hand_suggest(part, 0) }, PALM);
    let p = plan(part, PALM, [0.4, -1.0, 0.9], Some(([0.0, 0.0, 40.0], [0.0, 0.0, 1.0])), 0.0).unwrap();
    let (touch, _, skin) = close(h, PALM, &p, -1, 0.0, 1.0);
    let palm = skin.iter().filter(|(b, _)| *b == 0).map(|(_, q)| q[2]).fold(f64::INFINITY, f64::min);
    assert!((39.0..42.0).contains(&palm) && touch.count_ones() >= 2, "{palm} {touch:05b}");
    assert!(skin.iter().filter(|(_, q)| in_box(*q, size, [0.0, 0.0, 20.0]) > 1.0).count() * 100 < skin.len());
    assert!(skin.iter().filter(|(b, q)| *b == 0 && q[2] < 48.0).count() > 10, "the palm is flat on it");
}

/// The crank of tests/test_hand.py: a disc with a knob, beside the head of a pin.
fn crank() -> usize {
    unsafe { scene_clear(); }
    still(cuboid([124.0, 88.0, 7.0], [0.0, 0.0, 3.5]));
    let turn = Some(([0.0, 0.0, 1.0], [36.0, 0.0, 0.0], 720.0));
    moving(rod(18.0, 6.0, [36.0, 0.0, 11.4], 2), turn);
    still(rod(5.5, 3.0, [36.0, 0.0, 15.9], 2));
    moving(rod(3.8, 12.0, [47.2, 0.0, 20.4], 2), turn)
}

#[test]
fn two_fingers_hold_a_knob_and_go_round_with_it() {
    let _one = alone();
    let knob = crank();
    let h = open_hand(78.0, [-62.0, -44.0, 0.0]);
    assert_eq!(unsafe { hand_ends(knob) } & 1, 1);
    assert_eq!(unsafe { hand_suggest(knob, 1) }, PINCH);
    let p = plan(knob, PINCH, [1.0, -1.0, 0.8], None, 0.0).unwrap();
    assert_eq!(p.end, 0.0);
    let gone = |t: f64| { let a = -t * 2.0 * PI; let (x, y) = (p.local[0] - 36.0, p.local[1]); [36.0 + x * a.cos() - y * a.sin(), x * a.sin() + y * a.cos(), p.local[2]] };
    for i in 0..12 {
        let mut here = Plan { local: gone(i as f64 / 12.0), turn: p.turn, ..plan(knob, PINCH, [1.0, -1.0, 0.8], None, 0.0).unwrap() };
        here.curl = p.curl;
        let (_, m, skin) = close(h, PINCH, &here, knob as i32, 0.0, 1.0);
        assert!(drift(h, &m) < 1e-5);
        for (b, q) in skin {
            let free = in_box(q, [124.0, 88.0, 7.0], [0.0, 0.0, 3.5]).max(in_rod(sub(q, [36.0, 0.0, 11.4]), 18.0, 6.0));
            assert!(free < 0.0, "step {i}, bone {b}: {free}");
            let deep = in_rod(sub(q, [here.local[0], here.local[1], 20.4]), 3.8, 12.0);
            assert!(deep < 1.0, "step {i}, bone {b} is {deep} mm in the knob");
        }
    }
}

#[test]
fn fingers_stay_above_the_desk_and_close_little_by_little() {
    let _one = alone();
    unsafe { scene_clear(); }
    let part = still(rod(12.0, 140.0, [0.0, 0.0, 12.0], 1));
    let h = open_hand(75.0, [-12.0, -70.0, 0.0]);
    let p = plan(part, WRAP, [1.0, -0.6, 0.9], Some(([0.0, 0.0, 24.0], [0.0, 0.0, 1.0])), 5.0).unwrap(); // the desk is at 0
    let (_, _, skin) = close(h, WRAP, &p, -1, 5.0, 1.0);
    assert!(skin.iter().all(|(_, q)| q[2] > -0.5), "{:?}", skin.iter().map(|s| s.1[2]).fold(f64::INFINITY, f64::min));
    let mut last = None::<[f64; BONES]>;
    for i in 1..=20 {
        close(h, WRAP, &p, -1, 5.0, i as f64 / 20.0);
        let now = out::<BONES>(0);
        if let Some(l) = last { for b in 2..BONES { assert!((now[b] - l[b]).abs() < 0.08, "bone {b} jumps"); } }
        last = Some(now);
    }
}

#[test]
fn a_shaft_lets_no_hand_in() {
    let _one = alone();
    unsafe { scene_clear(); }
    for (s, x) in [([4.0, 40.0, 106.0], [-18.0, 0.0, 57.0]), ([4.0, 40.0, 106.0], [18.0, 0.0, 57.0]), ([32.0, 4.0, 106.0], [0.0, -18.0, 57.0]), ([32.0, 4.0, 106.0], [0.0, 18.0, 57.0]), ([40.0, 40.0, 4.0], [0.0, 0.0, 2.0])] { still(cuboid(s, x)); }
    let knob = moving(rod(3.8, 12.0, [6.0, 0.0, 15.5], 2), Some(([0.0, 0.0, 1.0], [0.0; 3], 50.0)));
    open_hand(60.0, [-20.0, -20.0, 0.0]);
    assert!(plan(knob, PINCH, [1.0, -1.0, 0.8], None, 0.0).is_none());
    assert!((1.0..150_000.0).contains(&out::<28>(0)[27]));
}

#[test]
fn the_mesh_is_split_once_and_keeps_its_points() {
    let _one = alone();
    let h = open_hand(60.0, [-60.0; 3]);
    let (a, n) = (Asset::read(), h.pads.len());
    assert!(n > 500);
    let points = a.numbers("n")[0] as usize;
    let faces: Vec<u16> = a.bytes("fb").chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]])).collect();
    let nails = vec![1.0; 75];
    let (mut o, mut index) = (vec![0f32; points * 4 * 18], vec![0u16; faces.len() * 4]);
    let count = unsafe { hand_mesh(faces.as_ptr(), faces.len(), a.bytes("cb").as_ptr(), nails.as_ptr(), o.as_mut_ptr(), index.as_mut_ptr()) };
    // A closed surface has 1.5 edges per triangle, and each gets one new point.
    assert_eq!(count, points + faces.len() / 2);
    assert!(index.iter().all(|i| (*i as usize) < count));
    let vs = a.numbers("vs")[0];
    for (p, q) in o.chunks_exact(18).zip(a.i16s("vb").chunks_exact(3)) { for k in 0..3 { assert!((p[k] as f64 - q[k] as f64 * vs).abs() < 1e-4); } }
    for p in o[..count * 18].chunks_exact(18) {
        assert!((p[13] + p[14] + p[15] + p[16] - 1.0).abs() < 1e-5);
        assert!((p[3] * p[3] + p[4] * p[4] + p[5] * p[5] - 1.0).abs() < 1e-2);
    }
}

#[test]
fn small_things_are_pinched() {
    let _one = alone();
    unsafe {
        scene_clear();
        let part = still(cuboid([30.0, 20.0, 12.0], [0.0; 3]));
        open_hand(20.0, [-15.0, -10.0, -6.0]);
        assert_eq!(hand_suggest(part, 0), PINCH);
        assert!(around(-1, 20.0).is_some());
    }
}
