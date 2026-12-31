//! Orthogonal wiring on the schematic grid. Nets may cross at right angles and never touch otherwise.
use super::{Label, Rect, Text, GRID, P};
use std::{cmp::Reverse, collections::BinaryHeap};

const FREE: u32 = 0;
/// Covered by a symbol or a text.
const BLOCK: u32 = u32::MAX;
/// A pin without a net. No wire may touch it.
const UNUSED: u32 = u32::MAX - 1;

const STEP: u32 = 2;
const BEND: u32 = 8;
const CROSSING: u32 = 7;
/// Running directly along a symbol or a text is legal but harder to read.
const BESIDE: u32 = 1;
/// The cell in front of an unwired pin belongs to that pin.
const ESCAPE: u32 = 24;

pub const DIRS: [P; 4] = [(1, 0), (0, 1), (-1, 0), (0, -1)];

pub struct Terminal {
    pub net: usize,
    pub at: P,
    pub out: P,
}
pub struct Grid {
    w: i32,
    h: i32,
    /// Net on the edge to the right of, and below, each point.
    edges: [Vec<u32>; 2],
    /// Net anchored at a point by a pin or a label.
    anchors: Vec<u32>,
    escapes: Vec<u32>,
    /// Outward direction of each pin that waits for a route, as an index into `DIRS`.
    facing: Vec<Option<usize>>,
    rects: Vec<Rect>,
}
fn overlaps(a: Rect, b: Rect) -> bool {
    a.0 < b.2 && b.0 < a.2 && a.1 < b.3 && b.1 < a.3
}
impl Grid {
    pub fn new(w: i32, h: i32) -> Self {
        let n = (w * h) as usize;
        Grid {
            w,
            h,
            edges: [vec![FREE; n], vec![FREE; n]],
            anchors: vec![FREE; n],
            escapes: vec![FREE; n],
            facing: vec![None; n],
            rects: vec![],
        }
    }
    fn inside(&self, p: P) -> bool {
        p.0 >= 0 && p.1 >= 0 && p.0 < self.w && p.1 < self.h
    }
    fn index(&self, p: P) -> usize {
        (p.1 * self.w + p.0) as usize
    }
    fn slot(&self, p: P, d: P) -> (usize, usize) {
        let from = if d.0 < 0 || d.1 < 0 {
            (p.0 + d.0, p.1 + d.1)
        } else {
            p
        };
        ((d.0 == 0) as usize, self.index(from))
    }
    fn edge(&self, p: P, d: P) -> u32 {
        let q = (p.0 + d.0, p.1 + d.1);
        if !self.inside(p) || !self.inside(q) {
            return BLOCK;
        }
        let (axis, i) = self.slot(p, d);
        self.edges[axis][i]
    }
    fn set(&mut self, p: P, d: P, net: u32) {
        let (axis, i) = self.slot(p, d);
        self.edges[axis][i] = net;
    }
    /// Edges that cross a millimetre rectangle.
    fn edges_in(&self, r: Rect) -> Vec<(P, P)> {
        let u = (r.0 / GRID, r.1 / GRID, r.2 / GRID, r.3 / GRID);
        let mut found = vec![];
        for y in u.1.floor() as i32..=u.3.ceil() as i32 {
            for x in u.0.floor() as i32..=u.2.ceil() as i32 {
                let (fx, fy) = (x as f64, y as f64);
                if !self.inside((x, y)) {
                    continue;
                }
                if fy > u.1 && fy < u.3 && fx + 1. > u.0 && fx < u.2 && x + 1 < self.w {
                    found.push(((x, y), (1, 0)));
                }
                if fx > u.0 && fx < u.2 && fy + 1. > u.1 && fy < u.3 && y + 1 < self.h {
                    found.push(((x, y), (0, 1)));
                }
            }
        }
        found
    }
    /// Keep wires and later texts out of a millimetre rectangle.
    pub fn cover(&mut self, r: Rect) {
        for (p, d) in self.edges_in(r) {
            if self.edge(p, d) == FREE {
                self.set(p, d, BLOCK);
            }
        }
        self.rects.push(r);
    }
    /// Reserve the drawn line of a pin, from its connection point to the body.
    pub fn stem(&mut self, at: P, inward: P, length: f64) {
        let mut p = at;
        for _ in 0..(length / GRID - 1e-9).ceil() as i32 {
            if self.edge(p, inward) == FREE {
                self.set(p, inward, BLOCK);
            }
            p = (p.0 + inward.0, p.1 + inward.1);
        }
    }
    /// `open` pins still wait for a route and keep the cell in front of them clear.
    pub fn pin(&mut self, at: P, out: P, net: usize, open: bool) {
        let i = self.index(at);
        self.anchors[i] = if net == 0 { UNUSED } else { net as u32 };
        if open {
            self.facing[i] = DIRS.iter().position(|d| *d == out);
        }
        let front = (at.0 + out.0, at.1 + out.1);
        if open && self.inside(front) {
            let i = self.index(front);
            self.escapes[i] = net as u32;
        }
    }
    /// Lay a straight wire regardless of texts. False if another net is in the way.
    pub fn lay(&mut self, net: usize, a: P, b: P) -> bool {
        let d = ((b.0 - a.0).signum(), (b.1 - a.1).signum());
        let mut p = a;
        while p != b {
            if !matches!(self.edge(p, d), FREE | BLOCK) && self.edge(p, d) != net as u32 {
                return false;
            }
            self.set(p, d, net as u32);
            p = (p.0 + d.0, p.1 + d.1);
        }
        true
    }
    /// The other net at a point: `Ok(None)` nothing, `Ok(Some(axis))` a straight wire, `Err` impassable.
    fn foreign(&self, p: P, net: u32) -> Result<Option<usize>, ()> {
        let anchor = self.anchors[self.index(p)];
        if anchor != FREE && anchor != net {
            return Err(());
        }
        let around = DIRS.map(|d| match self.edge(p, d) {
            FREE | BLOCK => 0,
            n if n == net => 0,
            n => n,
        });
        match around {
            [0, 0, 0, 0] => Ok(None),
            [a, 0, b, 0] if a == b => Ok(Some(0)),
            [0, a, 0, b] if a == b => Ok(Some(1)),
            _ => Err(()),
        }
    }
    fn own(&self, p: P, net: u32) -> bool {
        self.anchors[self.index(p)] == net || DIRS.iter().any(|d| self.edge(p, *d) == net)
    }
    /// Points joined to `start` by the wires of its net.
    pub fn island(&self, net: usize, start: P) -> Vec<P> {
        let mut found = vec![start];
        let mut i = 0;
        while i < found.len() {
            for d in DIRS {
                let q = (found[i].0 + d.0, found[i].1 + d.1);
                if self.edge(found[i], d) == net as u32 && !found.contains(&q) {
                    found.push(q);
                }
            }
            i += 1;
        }
        found
    }
    pub fn islands(&self, net: usize, terminals: &[Terminal]) -> Vec<Vec<P>> {
        let mut found: Vec<Vec<P>> = vec![];
        for t in terminals.iter().filter(|t| t.net == net) {
            if !found.iter().any(|i| i.contains(&t.at)) {
                found.push(self.island(net, t.at));
            }
        }
        found
    }
    /// Join all terminals of a net, or leave the grid as it was.
    pub fn route(&mut self, net: usize, terminals: &[Terminal], limit: u32) -> bool {
        let before = self.edges.clone();
        loop {
            let islands = self.islands(net, terminals);
            if islands.len() < 2 {
                return true;
            }
            let best = (0..islands.len())
                .filter_map(|i| self.search(net as u32, &islands[i], limit))
                .min_by_key(|(cost, _)| *cost);
            let Some((_, path)) = best else {
                self.edges = before;
                return false;
            };
            for w in path.windows(2) {
                let d = (w[1].0 - w[0].0, w[1].1 - w[0].1);
                self.set(w[0], d, net as u32);
            }
        }
    }
    fn search(&self, net: u32, from: &[P], limit: u32) -> Option<(u32, Vec<P>)> {
        let states = (self.w * self.h * 4) as usize;
        let mut cost = vec![u32::MAX; states];
        let mut previous = vec![usize::MAX; states];
        let mut heap = BinaryHeap::new();
        let mut home = vec![false; states / 4];
        for p in from {
            home[self.index(*p)] = true;
        }
        for &p in from {
            if self.foreign(p, net) != Ok(None) {
                continue;
            }
            // A wire leaves its pin straight ahead unless something stands there.
            let ahead =
                self.facing[self.index(p)].filter(|_| DIRS.iter().all(|d| self.edge(p, *d) != net));
            for d in 0..4 {
                let s = self.index(p) * 4 + d;
                cost[s] = if ahead.is_some_and(|a| a != d) {
                    2 * BEND
                } else {
                    0
                };
                heap.push(Reverse((cost[s], s)));
            }
        }
        while let Some(Reverse((c, s))) = heap.pop() {
            if c > cost[s] {
                continue;
            }
            if c > limit {
                return None;
            }
            let (i, d) = (s / 4, s % 4);
            let p = (i as i32 % self.w, i as i32 / self.w);
            let crossing = self.foreign(p, net).ok()?.is_some();
            if !home[i] && !crossing && self.own(p, net) {
                let mut path = vec![p];
                let mut at = s;
                while previous[at] != usize::MAX {
                    at = previous[at];
                    let i = (at / 4) as i32;
                    path.push((i % self.w, i / self.w));
                }
                path.dedup();
                return Some((c, path));
            }
            for (n, step) in DIRS.into_iter().enumerate() {
                if (n + 2) % 4 == d || crossing && n != d {
                    continue;
                }
                let q = (p.0 + step.0, p.1 + step.1);
                if self.edge(p, step) != FREE || home[self.index(q)] {
                    continue;
                }
                let mut next = c + STEP;
                match self.foreign(q, net) {
                    Err(()) => continue,
                    Ok(Some(axis)) if axis == n % 2 => continue,
                    Ok(Some(_)) => next += CROSSING,
                    Ok(None) => {}
                }
                if n != d {
                    next += BEND;
                }
                if self.facing[self.index(q)].is_some_and(|f| (f + 2) % 4 != n) {
                    next += BEND;
                }
                let escape = self.escapes[self.index(q)];
                if escape != FREE && escape != net {
                    next += ESCAPE;
                }
                for side in [DIRS[(n + 1) % 4], DIRS[(n + 3) % 4]] {
                    let beside = (p.0 + side.0, p.1 + side.1);
                    if self.edge(beside, step) == BLOCK {
                        next += BESIDE;
                    }
                }
                let t = self.index(q) * 4 + n;
                if next < cost[t] {
                    cost[t] = next;
                    previous[t] = s;
                    heap.push(Reverse((next, t)));
                }
            }
        }
        None
    }
    fn room(&self, r: Rect, ignore: impl Fn(P, P) -> bool) -> bool {
        r.0 > 0.
            && r.1 > 0.
            && r.2 < (self.w - 1) as f64 * GRID
            && r.3 < (self.h - 1) as f64 * GRID
            && !self.rects.iter().any(|o| overlaps(*o, r))
            && !self
                .edges_in(r)
                .into_iter()
                .any(|(p, d)| !ignore(p, d) && self.edge(p, d) != FREE)
    }
    pub fn write(&mut self, net: usize, label: &Label) {
        let i = self.index(label.at);
        self.anchors[i] = net as u32;
        self.cover(label.text().rect());
    }
    /// Name the wires of one island. `must` accepts a crowded place rather than none.
    pub fn name(
        &mut self,
        net: usize,
        name: &str,
        island: &[P],
        terminals: &[Terminal],
        must: bool,
    ) -> Option<Label> {
        let id = net as u32;
        let label = |at: P, angle: i32| Label {
            net,
            name: name.into(),
            at,
            angle,
        };
        let cells = |t: &Text| (t.width() / GRID + 0.35).ceil() as i32;
        let long = cells(&label((0, 0), 0).text());
        let clear = |g: &Self, p: P| g.foreign(p, id) == Ok(None);
        let mut best: Option<(i32, Label)> = None;
        for (along, back, angle) in [((1, 0), (-1, 0), 0), ((0, -1), (0, 1), 90)] {
            if angle == 90 && (best.is_some() || !must) {
                break;
            }
            for &start in island {
                if self.edge(start, along) != id || self.edge(start, back) == id {
                    continue;
                }
                let mut run = vec![start];
                while self.edge(*run.last().unwrap(), along) == id {
                    let p = *run.last().unwrap();
                    run.push((p.0 + along.0, p.1 + along.1));
                }
                let length = run.len() as i32 - 1;
                for (i, &p) in run.iter().enumerate() {
                    let l = label(p, angle);
                    if i as i32 + long > length || !clear(self, p) {
                        continue;
                    }
                    // A branch or its dot below the text would touch it.
                    let across = (along.1, along.0);
                    let branch = |q: &P| {
                        self.edge(*q, across) == id || self.edge(*q, (-across.0, -across.1)) == id
                    };
                    if run[i..i + long as usize].iter().any(branch) {
                        continue;
                    }
                    if self.room(l.text().rect(), |_, _| false) {
                        // Prefer long wires, then a place near their middle.
                        let off = (2 * i as i32 + long - length).abs();
                        let score = length.min(4 * long) * 4 - off;
                        if best.as_ref().map_or(true, |(s, _)| score > *s) {
                            best = Some((score, l));
                        }
                    }
                }
            }
        }
        if best.is_none() && must {
            best = self.stub(net, name, island, terminals).map(|l| (0, l));
        }
        if best.is_none() && must {
            let at = island.iter().copied().find(|p| clear(self, *p))?;
            let free = [0, 180, 90].into_iter().map(|a| label(at, a));
            let chosen = free
                .into_iter()
                .find(|l| self.room(l.text().rect(), |_, _| false));
            // Without any free place, read away from the symbol.
            let away = match self.facing[self.index(at)] {
                Some(2) => 180,
                Some(1 | 3) => 90,
                _ => 0,
            };
            best = Some((0, chosen.unwrap_or_else(|| label(at, away))));
        }
        let found = best?.1;
        self.write(net, &found);
        Some(found)
    }
    /// Extend an unwired pin by just enough wire to carry the name.
    fn stub(&mut self, net: usize, name: &str, island: &[P], ends: &[Terminal]) -> Option<Label> {
        let id = net as u32;
        for t in ends
            .iter()
            .filter(|t| t.net == net && island.contains(&t.at))
        {
            if DIRS.iter().any(|d| self.edge(t.at, *d) == id) {
                continue;
            }
            let angle = if t.out.0 == 0 { 90 } else { 0 };
            let mut label = Label {
                net,
                name: name.into(),
                at: t.at,
                angle,
            };
            let long = (label.text().width() / GRID + 0.35).ceil() as i32;
            let points: Vec<P> = (0..=long)
                .map(|i| (t.at.0 + i * t.out.0, t.at.1 + i * t.out.1))
                .collect();
            let far = points[long as usize];
            if t.out == (-1, 0) || t.out == (0, 1) {
                label.at = far;
            }
            let free = points
                .iter()
                .skip(1)
                .all(|p| self.inside(*p) && self.anchors[self.index(*p)] == FREE)
                && points.windows(2).all(|w| self.edge(w[0], t.out) == FREE)
                && points.iter().all(|p| self.foreign(*p, id) == Ok(None));
            if free && self.room(label.text().rect(), |_, _| false) {
                self.lay(net, t.at, far);
                return Some(label);
            }
        }
        None
    }
    /// Straight wires split at corners and junctions, and the junctions themselves.
    pub fn collect(&self, terminals: &[Terminal]) -> (Vec<(usize, P, P)>, Vec<P>) {
        let mut pins = vec![0u8; self.anchors.len()];
        for t in terminals {
            pins[self.index(t.at)] += 1;
        }
        let wire = |p: P, d: P| match self.edge(p, d) {
            BLOCK | FREE => None,
            n => Some(n),
        };
        let mut junctions = vec![];
        let mut stops = vec![false; self.anchors.len()];
        for y in 0..self.h {
            for x in 0..self.w {
                let p = (x, y);
                let around = DIRS.map(|d| wire(p, d));
                let i = self.index(p);
                let crossing = matches!(around, [Some(a), Some(b), Some(c), Some(d)] if a == c && b == d && a != b);
                let count = around.iter().flatten().count();
                if count == 0 || crossing {
                    continue;
                }
                let joined = count + pins[i] as usize >= 3;
                if joined {
                    junctions.push(p);
                }
                let straight = count == 2
                    && (around[0].is_some() && around[2].is_some()
                        || around[1].is_some() && around[3].is_some());
                stops[i] = joined || !straight || pins[i] > 0;
            }
        }
        let mut wires = vec![];
        for y in 0..self.h {
            for x in 0..self.w {
                for (d, back) in [((1, 0), (-1, 0)), ((0, 1), (0, -1))] {
                    let p = (x, y);
                    let Some(net) = wire(p, d) else { continue };
                    if wire(p, back) == Some(net) && !stops[self.index(p)] {
                        continue;
                    }
                    let mut q = (x + d.0, y + d.1);
                    while !stops[self.index(q)] && wire(q, d) == Some(net) {
                        q = (q.0 + d.0, q.1 + d.1);
                    }
                    wires.push((net as usize, p, q));
                }
            }
        }
        (wires, junctions)
    }
}
