//! Orthogonal A* on a 0.5 mm lattice. An obstacle owns a cell by net, or
//! blocks all nets where keepouts overlap. Vias require free space on both layers.
use crate::board::*;
use std::cmp::Reverse;
use std::collections::BinaryHeap;
const STEP: f64 = 0.5;
const BLOCK: usize = usize::MAX;
struct Grid {
    cols: usize,
    rows: usize,
    plane: usize,
    copper: Vec<usize>,
    drill: Vec<usize>,
}
fn mark(v: &mut usize, net: usize) {
    *v = if *v == 0 || *v == net { net } else { BLOCK };
}
fn open(v: usize, net: usize) -> bool {
    v == 0 || v == net
}
impl Grid {
    fn new(b: &Board) -> Self {
        let cols = (b.w / STEP) as usize + 1;
        let rows = (b.h / STEP) as usize + 1;
        let plane = cols * rows;
        let mut g = Self {
            cols,
            rows,
            plane,
            copper: vec![0; 2 * plane],
            drill: vec![0; plane],
        };
        for i in 0..plane {
            let (x, y) = g.point(i).at;
            let gap = x.min(y).min(b.w - x).min(b.h - y);
            if gap < 0.5 + WIDTH / 2. {
                g.copper[i] = BLOCK;
                g.copper[i + plane] = BLOCK;
            }
            if gap < 0.5 + VIA / 2. {
                g.drill[i] = BLOCK;
            }
        }
        for p in &b.pads {
            let (x, y) = p.at;
            let (rx, ry) = p.radius();
            let net = if p.net == 0 { BLOCK } else { p.net };
            for row in
                ((y - ry - 1.) / STEP) as usize..=(((y + ry + 1.) / STEP) as usize).min(rows - 1)
            {
                for col in ((x - rx - 1.) / STEP) as usize
                    ..=(((x + rx + 1.) / STEP) as usize).min(cols - 1)
                {
                    let i = row * cols + col;
                    let gap = ((col as f64 * STEP - x).abs() - rx)
                        .max((row as f64 * STEP - y).abs() - ry);
                    if gap < CLEAR + WIDTH / 2. {
                        mark(&mut g.copper[i], net);
                        if p.drill > 0. {
                            mark(&mut g.copper[plane + i], net)
                        }
                    }
                    if gap < CLEAR + VIA / 2. {
                        g.drill[i] = BLOCK
                    }
                }
            }
        }
        g
    }
    fn point(&self, i: usize) -> Point {
        Point {
            at: (
                (i % self.cols) as f64 * STEP,
                ((i % self.plane) / self.cols) as f64 * STEP,
            ),
            back: i >= self.plane,
        }
    }
    fn terminal(&self, p: &Pad) -> Option<usize> {
        let col = (p.at.0 / STEP).round() as usize;
        let row = (p.at.1 / STEP).round() as usize;
        if col >= self.cols || row >= self.rows {
            return None;
        }
        let i = row * self.cols + col;
        let (x, y) = self.point(i).at;
        let (dx, dy) = transform((0., 0.), (x - p.at.0, y - p.at.1), -p.angle);
        (dx.abs() <= p.size.0 / 2. && dy.abs() <= p.size.1 / 2.).then_some(i)
    }
    fn search(&self, a: &Pad, b: &Pad) -> Option<Vec<usize>> {
        let start = self.terminal(a)?;
        let end = self.terminal(b)?;
        let net = a.net;
        let mut cost = vec![u32::MAX; self.plane * 2];
        let mut prev = vec![BLOCK; self.plane * 2];
        let mut heap = BinaryHeap::new();
        let heuristic = |i: usize| {
            ((i % self.cols).abs_diff(end % self.cols)
                + (i % self.plane / self.cols).abs_diff(end / self.cols)) as u32
                * 10
        };
        for i in [start, start + self.plane] {
            if (i < self.plane || a.drill > 0.) && open(self.copper[i], net) {
                cost[i] = 0;
                heap.push(Reverse((heuristic(i), 0, i)));
            }
        }
        while let Some(Reverse((_, d, i))) = heap.pop() {
            if cost[i] != d {
                continue;
            }
            if i == end || (b.drill > 0. && i == end + self.plane) {
                let mut path = vec![i];
                let mut j = i;
                while prev[j] != BLOCK {
                    j = prev[j];
                    path.push(j)
                }
                path.reverse();
                return Some(path);
            }
            // The blocked board margin ensures these four neighbours exist.
            let other = if i < self.plane {
                i + self.plane
            } else {
                i - self.plane
            };
            for j in [i - 1, i + 1, i - self.cols, i + self.cols, other] {
                if !open(self.copper[j], net) {
                    continue;
                }
                if j == other && !open(self.drill[i % self.plane], net) {
                    continue;
                }
                let turn = prev[i] != BLOCK && prev[i].abs_diff(i) != i.abs_diff(j);
                let next = d + if j == other {
                    160
                } else if turn {
                    14
                } else {
                    10
                };
                if next < cost[j] {
                    cost[j] = next;
                    prev[j] = i;
                    heap.push(Reverse((next + heuristic(j), next, j)))
                }
            }
        }
        None
    }
    fn occupy(&mut self, path: &[usize], net: usize, vias: &mut Vec<(XY, usize)>) -> Vec<Point> {
        let mut route = vec![];
        for (k, &i) in path.iter().enumerate() {
            let j = i % self.plane;
            let via = k > 0 && path[k - 1].abs_diff(i) == self.plane;
            mark(&mut self.copper[i], net);
            // Adjacent tracks have 0.25 mm clearance. Via/track clearance
            // needs one extra axial cell, via/via also the four diagonals.
            for off in [0, 1, self.cols] {
                for n in [j - off, j + off] {
                    mark(&mut self.drill[n], net);
                    if via {
                        mark(&mut self.copper[n], net);
                        mark(&mut self.copper[n + self.plane], net);
                    }
                }
            }
            if via {
                for n in [j - self.cols, j, j + self.cols] {
                    self.drill[n - 1..=n + 1].fill(BLOCK);
                }
                vias.push((self.point(i).at, net));
            }
            if k == 0 || k + 1 == path.len() || path[k - 1].abs_diff(i) != path[k + 1].abs_diff(i) {
                route.push(self.point(i))
            }
        }
        route
    }
}
pub fn route(b: &mut Board) {
    let mut grid = Grid::new(b);
    let mut order: Vec<_> = (0..b.traces.len()).collect();
    order.sort_by_key(|&i| {
        let t = &b.traces[i];
        let (x, y) = b.pads[t.a].at;
        let (u, v) = b.pads[t.b].at;
        ((x - u).abs() + (y - v).abs()).to_bits()
    });
    for i in order {
        let t = &mut b.traces[i];
        let a = &b.pads[t.a];
        let z = &b.pads[t.b];
        match grid.search(a, z) {
            Some(path) if path.len() >= 2 => t.route = grid.occupy(&path, a.net, &mut b.vias),
            _ => b
                .warnings
                .push(format!("unrouted connection: {} -> {}", a.id, z.id)),
        }
    }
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
        for row in 0..grid.rows {
            let i = row * grid.cols + 20;
            grid.copper[i] = BLOCK;
            grid.drill[i - 1..=i + 1].fill(BLOCK);
        }
        let path = grid.search(a, b).expect("back layer is free");
        let mut vias = vec![];
        let route = grid.occupy(&path, a.net, &mut vias);
        assert_eq!(vias.len(), 2);
        assert!(route.iter().any(|p| p.back));
        for row in 0..grid.rows {
            grid.copper[grid.plane + row * grid.cols + 20] = BLOCK;
        }
        assert!(grid.search(a, b).is_none());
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
}
