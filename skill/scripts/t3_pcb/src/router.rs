//! Orthogonal two-layer A*. Rasterize true copper outlines for the current
//! width, including entire grid edges (a narrow obstacle can lie between cells).
use crate::board::*;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

const BLOCK: u8 = 1;
const EAST: u8 = 2;
const NORTH: u8 = 4;
const NONE: usize = usize::MAX;
const EPS: f64 = 1e-9;

// A disk, rectangular pad or round-ended orthogonal segment. The core is
// a rectangle (possibly a point or line), expanded by a circular radius.
struct Obstacle<'a> {
    center: XY,
    half: XY,
    rotated: Option<&'a Pad>,
    radius: f64,
    net: usize,
    layers: u8,
    drill_keepout: bool,
    npth: bool,
}
impl<'a> Obstacle<'a> {
    fn pad(p: &'a Pad) -> Self {
        let circle = p.circle();
        Self {
            center: p.at,
            half: if circle { (0., 0.) } else { p.radius() },
            rotated: (!circle && p.angle % 90. != 0.).then_some(p),
            radius: if circle { p.size.0 / 2. } else { 0. },
            net: p.net,
            layers: if p.drill > 0. { 3 } else { 1 },
            drill_keepout: true,
            npth: p.hole(),
        }
    }
    fn segment(a: Point, z: Point, net: usize, width: f64) -> Self {
        Self {
            center: ((a.at.0 + z.at.0) / 2., (a.at.1 + z.at.1) / 2.),
            half: ((a.at.0 - z.at.0).abs() / 2., (a.at.1 - z.at.1).abs() / 2.),
            rotated: None,
            radius: width / 2.,
            net,
            layers: if a.back { 2 } else { 1 },
            drill_keepout: false,
            npth: false,
        }
    }
    fn via(center: XY, net: usize) -> Self {
        Self {
            center,
            half: (0., 0.),
            rotated: None,
            radius: VIA / 2.,
            net,
            layers: 3,
            drill_keepout: true,
            npth: false,
        }
    }
    fn keepout(&self, clearance: f64) -> f64 {
        self.radius
            + if self.npth {
                clearance.max(NPTH_CLEARANCE)
            } else {
                clearance
            }
    }
    // Squared distance from the core to [a, a + delta], axis aligned.
    fn distance2(&self, a: XY, delta: XY) -> f64 {
        let half = (delta.0.abs() / 2., delta.1.abs() / 2.);
        let mid = (a.0 + delta.0 / 2., a.1 + delta.1 / 2.);
        let dx = ((self.center.0 - mid.0).abs() - self.half.0 - half.0).max(0.);
        let dy = ((self.center.1 - mid.1).abs() - self.half.1 - half.1).max(0.);
        if let Some(p) = self.rotated {
            if delta == (0., 0.) {
                return p.point_distance(a).powi(2);
            }
            // Reuse the rectangle separating-axis / corner-distance test for
            // the degenerate rectangle representing the centerline.
            return p
                .clearance(&Pad {
                    at: mid,
                    size: (2. * half.0, 2. * half.1),
                    ..Pad::default()
                })
                .powi(2);
        }
        dx * dx + dy * dy
    }
}

struct Grid {
    cols: usize,
    rows: usize,
    plane: usize,
    step: f64,
    size: XY,
    clearance: f64,
    radius: f64,
    copper: Vec<u8>,
    drill: Vec<bool>,
    cost: Vec<u32>,
    prev: Vec<usize>,
}
struct Terminal {
    index: usize,
    bend: XY,
}
impl Grid {
    fn new(b: &Board) -> Self {
        let step = b.grid_step;
        let cols = (b.w / step) as usize + 1;
        let rows = (b.h / step) as usize + 1;
        let plane = cols * rows;
        Self {
            cols,
            rows,
            plane,
            step,
            size: (b.w, b.h),
            clearance: b.clearance,
            radius: 0.,
            copper: vec![0; 2 * plane],
            drill: vec![false; plane],
            cost: vec![u32::MAX; 2 * plane],
            prev: vec![NONE; 2 * plane],
        }
    }
    fn point(&self, i: usize) -> Point {
        Point {
            at: (
                (i % self.cols) as f64 * self.step,
                (i % self.plane / self.cols) as f64 * self.step,
            ),
            back: i >= self.plane,
        }
    }
    fn inside(&self, (x, y): XY, r: f64) -> bool {
        x.min(y).min(self.size.0 - x).min(self.size.1 - y) >= 0.5 + r - EPS
    }
    fn prepare(&mut self, obs: &[Obstacle], net: usize, width: f64) {
        self.radius = width / 2.;
        self.cost.fill(u32::MAX);
        let s = self.step;
        let bounds = |radius: f64| {
            let margin = 0.5 + radius - EPS;
            let lo = (margin / s).ceil() as usize;
            let right = (((self.size.0 - margin) / s).floor() as usize + 1).min(self.cols);
            let top = (((self.size.1 - margin) / s).floor() as usize + 1).min(self.rows);
            (lo, right, top)
        };
        // Reset the interior in bulk. Do not scan two full planes to test
        // four distances per point for each new connection.
        let (lo, right, top) = bounds(self.radius);
        self.copper.fill(BLOCK);
        if lo < right {
            for row in lo..top {
                let range = row * self.cols + lo..row * self.cols + right;
                self.copper[range.clone()].fill(0);
                self.copper[self.plane + range.start..self.plane + range.end].fill(0);
            }
        }
        let (lo, right, top) = bounds(VIA / 2.);
        self.drill.fill(true);
        if lo < right {
            for row in lo..top {
                self.drill[row * self.cols + lo..row * self.cols + right].fill(false);
            }
        }
        for o in obs {
            let other = o.net != net;
            if !other && !o.drill_keepout {
                continue;
            }
            let r = o.keepout(self.clearance) - EPS;
            let track2 = (r + self.radius).powi(2);
            let via2 = (r + VIA / 2.).powi(2);
            let margin = r + self.radius.max(VIA / 2.) + s;
            let (x, y) = o.center;
            let (w, h) = (o.half.0 + margin, o.half.1 + margin);
            for row in ((y - h) / s) as usize..=(((y + h) / s) as usize).min(self.rows - 1) {
                for col in ((x - w) / s) as usize..=(((x + w) / s) as usize).min(self.cols - 1) {
                    let i = row * self.cols + col;
                    let at = (col as f64 * s, row as f64 * s);
                    let d2 = o.distance2(at, (0., 0.));
                    if d2 < via2 {
                        self.drill[i] = true;
                    }
                    if !other {
                        continue;
                    }
                    let mut bits = 0;
                    if d2 < track2 {
                        bits = BLOCK;
                    } else if d2 <= (r + self.radius + s).powi(2) {
                        if o.distance2(at, (s, 0.)) < track2 {
                            bits |= EAST;
                        }
                        if o.distance2(at, (0., s)) < track2 {
                            bits |= NORTH;
                        }
                    }
                    if o.layers & 1 != 0 {
                        self.copper[i] |= bits;
                    }
                    if o.layers & 2 != 0 {
                        self.copper[i + self.plane] |= bits;
                    }
                }
            }
        }
    }
    fn terminal(&self, p: &Pad, back: bool, obs: &[Obstacle]) -> Option<Terminal> {
        if (back && p.drill == 0.) || !self.inside(p.at, self.radius) {
            return None;
        }
        let s = self.step;
        let (x, y) = p.at;
        let (w, h) = p.radius();
        let layer = if back { 2 } else { 1 };
        let free = |a: XY, b: XY| {
            obs.iter().all(|o| {
                o.net == p.net
                    || o.layers & layer == 0
                    || o.distance2(a, (b.0 - a.0, b.1 - a.1))
                        >= (o.keepout(self.clearance) + self.radius - EPS).powi(2)
            })
        };
        let mut best = None;
        let mut distance = f64::INFINITY;
        let (cx, cy) = ((x / s).round() as usize, (y / s).round() as usize);
        // Try the innermost cells first, then the rest of a large land if needed.
        for reach in [1, (w.max(h) / s).ceil() as usize + 1] {
            for row in cy.saturating_sub(reach)..=(cy + reach).min(self.rows - 1) {
                for col in cx.saturating_sub(reach)..=(cx + reach).min(self.cols - 1) {
                    let i = row * self.cols + col + if back { self.plane } else { 0 };
                    if self.copper[i] & BLOCK != 0 {
                        continue;
                    }
                    let at = self.point(i).at;
                    let d = (at.0 - x).hypot(at.1 - y);
                    if d >= distance
                        || (if p.circle() {
                            d - w
                        } else {
                            p.point_distance(at)
                        }) > s + EPS
                    {
                        continue;
                    }
                    for bend in [(at.0, y), (x, at.1)] {
                        if free(p.at, bend) && free(bend, at) {
                            best = Some(Terminal { index: i, bend });
                            distance = d;
                            break;
                        }
                    }
                }
            }
            if distance < 1.5 * s {
                break;
            }
        }
        best
    }
    fn search(&mut self, a: &Pad, b: &Pad, obs: &[Obstacle]) -> Option<Vec<Point>> {
        let terminals = |p: &Pad| {
            [false, true]
                .into_iter()
                .filter_map(|back| self.terminal(p, back, obs))
                .collect::<Vec<_>>()
        };
        let starts = terminals(a);
        let ends = terminals(b);
        if ends.is_empty() {
            return None;
        }
        let mut heap = BinaryHeap::new();
        let heuristic = |i: usize| {
            ends.iter()
                .map(|end| {
                    let j = end.index;
                    ((i % self.cols).abs_diff(j % self.cols)
                        + (i % self.plane / self.cols).abs_diff(j % self.plane / self.cols))
                        as u32
                        * 10
                })
                .min()
                .unwrap()
        };
        for start in &starts {
            let i = start.index;
            self.cost[i] = 0;
            self.prev[i] = NONE;
            heap.push(Reverse((heuristic(i), Reverse(0u32), i)));
        }
        let via_cost = (80. / self.step) as u32;
        while let Some(Reverse((_, Reverse(d), i))) = heap.pop() {
            if self.cost[i] != d {
                continue;
            }
            if let Some(end) = ends.iter().find(|end| end.index == i) {
                let mut path = vec![i];
                let mut j = i;
                while self.prev[j] != NONE {
                    j = self.prev[j];
                    path.push(j);
                }
                path.reverse();
                let start = starts.iter().find(|t| t.index == j).unwrap();
                let mut points = vec![];
                let mut append = |at, back| {
                    let p = Point { at, back };
                    if points.last() != Some(&p) {
                        points.push(p);
                    }
                };
                append(a.at, j >= self.plane);
                append(start.bend, j >= self.plane);
                for (k, &v) in path.iter().enumerate() {
                    if k == 0
                        || k + 1 == path.len()
                        || path[k - 1].abs_diff(v) != path[k + 1].abs_diff(v)
                    {
                        let p = self.point(v);
                        append(p.at, p.back);
                    }
                }
                append(end.bend, i >= self.plane);
                append(b.at, i >= self.plane);
                return Some(points);
            }
            // The blocked board margin guarantees all four neighbors exist.
            let other = if i < self.plane {
                i + self.plane
            } else {
                i - self.plane
            };
            for (j, bit) in [
                (i - 1, EAST),
                (i + 1, EAST),
                (i - self.cols, NORTH),
                (i + self.cols, NORTH),
                (other, 0),
            ] {
                if self.copper[j] & BLOCK != 0 || self.copper[i.min(j)] & bit != 0 {
                    continue;
                }
                if j == other && self.drill[i % self.plane] {
                    continue;
                }
                let turn = self.prev[i] != NONE && self.prev[i].abs_diff(i) != i.abs_diff(j);
                let next = d + if j == other {
                    via_cost
                } else if turn {
                    14
                } else {
                    10
                };
                if next < self.cost[j] {
                    self.cost[j] = next;
                    self.prev[j] = i;
                    heap.push(Reverse((next + heuristic(j), Reverse(next), j)));
                }
            }
        }
        None
    }
}
pub fn route(b: &mut Board) {
    if b.traces.is_empty() {
        return;
    }
    let mut grid = Grid::new(b);
    let mut obstacles: Vec<_> = b.pads.iter().map(Obstacle::pad).collect();
    let mut order: Vec<_> = (0..b.traces.len()).collect();
    order.sort_by_key(|&i| {
        let t = &b.traces[i];
        let (a, z) = (&b.pads[t.a], &b.pads[t.b]);
        let span = (a.at.0 - z.at.0).abs() + (a.at.1 - z.at.1).abs();
        // Reserve wide buses first. Long intra-package straps (e.g. A4
        // to VSS) can wall off an entire row, so fan out the pins first.
        (
            t.width < 1.,
            a.minor().min(z.minor()) >= 0.45,
            a.owner == z.owner && span > 4.0,
            span.to_bits(),
        )
    });
    for i in order {
        let t = &mut b.traces[i];
        let (a, z) = (&b.pads[t.a], &b.pads[t.b]);
        let net = a.net;
        grid.prepare(&obstacles, net, t.width);
        let mut found = None;
        for _ in 0..8 {
            let Some(path) = grid.search(a, z, &obstacles) else {
                break;
            };
            let mut holes: Vec<XY> = vec![];
            let mut conflict = false;
            for w in path.windows(2).filter(|w| w[0].back != w[1].back) {
                let (x, y) = w[0].at;
                if holes
                    .iter()
                    .any(|&(u, v)| (x - u).hypot(y - v) < VIA + b.clearance - EPS)
                {
                    grid.drill[(y / grid.step).round() as usize * grid.cols
                        + (x / grid.step).round() as usize] = true;
                    grid.cost.fill(u32::MAX);
                    conflict = true;
                    break;
                }
                holes.push((x, y));
            }
            if !conflict {
                found = Some(path);
                break;
            }
        }
        if let Some(path) = found.filter(|v| v.len() >= 2) {
            for w in path.windows(2) {
                if w[0].back != w[1].back {
                    b.vias.push((w[0].at, net));
                    obstacles.push(Obstacle::via(w[0].at, net));
                } else {
                    obstacles.push(Obstacle::segment(w[0], w[1], net, t.width));
                }
            }
            t.route = path;
        } else {
            b.warnings
                .push(format!("unrouted connection: {} -> {}", a.id, z.id));
        }
    }
    b.check_npth_routes();
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::json;

    #[test]
    fn switches_layers_only_where_both_are_clear() {
        let board = Board::read(
            json::parse(
                r#"{
            "widthMm":20,"heightMm":10,
            "components":[
                {"name":"R1","type":"resistor","pcbX":-6,"lcsc":"C22775"},
                {"name":"R2","type":"resistor","pcbX":6,"lcsc":"C22775"}
            ],
            "traces":[{"from":".R1 > .pin2","to":".R2 > .pin1"}]
        }"#,
            )
            .unwrap(),
        )
        .unwrap();
        let mut grid = Grid::new(&board);
        let (a, b) = (&board.pads[1], &board.pads[2]);
        let obs: Vec<_> = board.pads.iter().map(Obstacle::pad).collect();
        grid.prepare(&obs, a.net, board.traces[0].width);
        for row in 0..grid.rows {
            let i = row * grid.cols + 20;
            grid.copper[i] = BLOCK;
            grid.drill[i - 1..=i + 1].fill(true);
        }
        let path = grid.search(a, b, &obs).expect("back layer is free");
        let route = path;
        assert_eq!(
            route.windows(2).filter(|w| w[0].back != w[1].back).count(),
            2
        );
        assert!(route.iter().any(|p| p.back));
        for row in 0..grid.rows {
            grid.copper[grid.plane + row * grid.cols + 20] = BLOCK;
        }
        grid.cost.fill(u32::MAX);
        assert!(grid.search(a, b, &obs).is_none());
    }

    #[test]
    fn npth_blocks_via_and_both_copper_layers_and_final_drc() {
        let mut board = Board::read(
            json::parse(
                r#"{
            "widthMm":20,"heightMm":10,"clearanceMm":0.15,"gridMm":0.1,
            "components":[
                {"name":"A","type":"pinheader","pinCount":1,"pcbX":-6,"lcsc":"C1"},
                {"name":"B","type":"pinheader","pinCount":1,"pcbX":6,"lcsc":"C1"},
                {"name":"H","type":"hole","diameter":2}
            ],
            "traces":[{"from":".A > .pin1","to":".B > .pin1","widthMm":0.2}]
        }"#,
            )
            .unwrap(),
        )
        .unwrap();
        let mut grid = Grid::new(&board);
        grid.prepare(&[Obstacle::pad(&board.pads[2])], 1, 0.2);
        let center = 50 * grid.cols + 100;
        for layer in [0, grid.plane] {
            assert_eq!(grid.copper[layer + center + 13] & BLOCK, BLOCK);
            assert_eq!(grid.copper[layer + center + 14] & BLOCK, 0);
        }
        assert!(grid.drill[center + 15]);
        assert!(!grid.drill[center + 16]);
        // Deliberately bypass the search to exercise the independent post-route check.
        board.vias.push(((11.5, 5.), 1));
        board.traces[0].route = vec![
            Point {
                at: (4., 6.3),
                back: true,
            },
            Point {
                at: (16., 6.3),
                back: true,
            },
        ];
        board.check_npth_routes();
        assert!(board
            .warnings
            .iter()
            .any(|s| s.contains("NPTH via clearance")));
        assert!(board
            .warnings
            .iter()
            .any(|s| s.contains("NPTH track clearance")));
    }

    #[test]
    fn an_unplated_slot_blocks_both_layers() {
        let mut board = Board::read(
            json::parse(
                r#"{
          "widthMm":20,"heightMm":10,
          "components":[
            {"name":"J1","type":"pinheader","pinCount":1,"pcbX":-7,"lcsc":"C1"},
            {"name":"J2","type":"pinheader","pinCount":1,"pcbX":7,"lcsc":"C1"},
            {"name":"H1","type":"hole","diameter":"9mm"}
          ],
          "traces":[{"from":".J1 > .pin1","to":".J2 > .pin1"}]
        }"#,
            )
            .unwrap(),
        )
        .unwrap();
        assert!(board.warnings.is_empty());
        route(&mut board);
        assert!(board.traces[0].route.is_empty());
        assert!(board.warnings[0].contains("unrouted"));
    }

    #[test]
    fn pca9685_and_bmi270_on_one_bus() {
        // Use all sixteen PWM channels, strap A0..A5, OE and EXTCLK low,
        // and share VDD, VSS, SDA and SCL with an I2C-mode LGA-14.
        let mut edges = vec![];
        let mut edge = |a: &str, an: usize, z: &str, zn: usize| {
            edges.push(format!(
                r#"{{"from":".{a} > .pin{an}","to":".{z} > .pin{zn}"}}"#
            ))
        };
        for i in 0..8 {
            edge("PWM", 6 + i, "LEFT", 8 - i);
            edge("PWM", 15 + i, "RIGHT", i + 1);
        }
        for (a, z) in [
            (1, 2),
            (2, 3),
            (3, 4),
            (4, 5),
            (5, 14),
            (23, 24),
            (24, 25),
            (14, 23),
        ] {
            edge("PWM", a, "PWM", z);
        }
        for (a, z) in [(6, 7), (1, 6), (5, 8), (8, 12)] {
            edge("IMU", a, "IMU", z);
        }
        for (a, z) in [(28, 5), (27, 14), (26, 13), (25, 7)] {
            edge("PWM", a, "IMU", z);
        }
        let spec = format!(
            r#"{{"widthMm":42,"heightMm":28,"components":[
          {{"name":"PWM","type":"tssop","pinCount":28,"pitchMm":0.65,"lcsc":"C2678753","pcbX":-3.13}},
          {{"name":"IMU","type":"lga","pinCount":14,"sideCounts":[4,3,4,3],"pitchMm":0.5,"noConnect":[2,3,4,9,10,11],"pcbX":6,"pcbY":5,"lcsc":"C2836813"}},
          {{"name":"LEFT","type":"pinheader","pinCount":8,"pcbX":-17,"pcbRotation":90,"lcsc":"C124381"}},
          {{"name":"RIGHT","type":"pinheader","pinCount":8,"pcbX":17,"pcbRotation":90,"lcsc":"C124381"}}
        ],"traces":[{}]}}"#,
            edges.join(",")
        );
        let mut b = Board::read(json::parse(&spec).unwrap()).unwrap();
        route(&mut b);
        assert!(b.warnings.is_empty(), "{:?}", b.warnings);
        assert_eq!(b.traces.len(), 32);
        for t in &b.traces {
            assert_eq!(t.route.first().unwrap().at, b.pads[t.a].at);
            assert_eq!(t.route.last().unwrap().at, b.pads[t.b].at);
        }
    }
    #[test]
    fn wide_bus_enforces_clearance_and_blocks_vias() {
        let mut b = Board::read(
            json::parse(
                r#"{"widthMm":20,"heightMm":12,"gridMm":0.125,
        "components":[{"name":"P","type":"custom","lcsc":"C991","pads":[
        {"x":-6,"w":1,"h":1,"name":"GND"},{"x":6,"w":1,"h":1},
        {"x":-6,"y":3,"w":0.4,"h":0.4},{"x":6,"y":3,"w":0.4,"h":0.4}]}],
        "powerWidthMm":2,"traces":[{"from":".P > .pin1","to":".P > .pin2"},
        {"from":".P > .pin3","to":".P > .pin4"}]}"#,
            )
            .unwrap(),
        )
        .unwrap();
        route(&mut b);
        assert!(b.warnings.is_empty());
        assert_eq!(b.traces[0].width, 2.);
        assert_eq!(b.traces[1].width, 0.18);
        let mut grid = Grid::new(&b);
        let bus = Obstacle::segment(
            b.traces[0].route[0],
            *b.traces[0].route.last().unwrap(),
            1,
            2.,
        );
        grid.prepare(&[bus], 2, 0.18);
        let mid = 48 * grid.cols + 80;
        assert_eq!(grid.copper[mid + 9 * grid.cols] & BLOCK, BLOCK);
        assert_eq!(grid.copper[mid + 10 * grid.cols] & BLOCK, 0);
        assert_eq!(grid.copper[mid + grid.plane] & BLOCK, 0);
        assert!(grid.drill[mid + 11 * grid.cols]);
        assert!(!grid.drill[mid + 12 * grid.cols]);
    }
}
