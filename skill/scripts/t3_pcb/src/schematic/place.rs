//! Functional groups, columns and sections. Every group is drawn around its own origin and then moved.
use super::symbols::{self, Kind, Pin, PinType, Prim, Symbol};
use super::wire::{Grid, Terminal};
use super::{
    mm, nets, rail_name, text_width, Align, Class, Label, Net, Rect, Schematic, Text, GRID, P,
};
use crate::board::Board;
use std::collections::HashMap;

/// Signals with more ends than this are named instead of wired.
const MAX_WIRED_ENDS: usize = 4;
/// Longer or more crooked routes are named instead. 200 is about 80 grid steps with four bends.
const MAX_ROUTE_COST: u32 = 200;
/// More connectors or stages than this form a grid with named nets.
const MAX_COLUMN: usize = 4;
/// Pull resistors beside one side of a symbol. The rest is drawn on its own.
const MAX_PULLS: usize = 8;
/// Bypass capacitors stand 15.24 mm apart.
const CAP_PITCH: i32 = 6;
const MARGIN_MM: f64 = 12.7;
/// KiCad's own title block is 108 x 32 mm in the lower right corner.
pub const TITLE_MM: (f64, f64) = (110., 34.);
const PAPERS: [(&str, f64, f64); 5] = [
    ("A4", 297., 210.),
    ("A3", 420., 297.),
    ("A2", 594., 420.),
    ("A1", 841., 594.),
    ("A0", 1189., 841.),
];

fn steps(width_mm: f64) -> i32 {
    (width_mm / GRID).ceil() as i32
}
fn overlaps(a: &Rect, b: &Rect) -> bool {
    a.0 < b.2 && b.0 < a.2 && a.1 < b.3 && b.1 < a.3
}

#[derive(Default, Clone)]
struct Block {
    symbols: Vec<Symbol>,
    wires: Vec<(usize, P, P)>,
    labels: Vec<Label>,
    texts: Vec<Text>,
    frames: Vec<(P, P)>,
}
impl Block {
    fn wire(&mut self, net: usize, a: P, b: P) {
        if a != b {
            self.wires.push((net, a, b));
        }
    }
    fn rects(&self) -> Vec<Rect> {
        let mut found: Vec<Rect> = self.texts.iter().map(|t| t.rect()).collect();
        found.extend(self.labels.iter().map(|l| l.text().rect()));
        for s in &self.symbols {
            found.push(s.body_rect());
            found.extend(s.texts().map(|t| t.rect()));
            found.extend(s.pins.iter().map(|p| {
                let (x, y) = mm(s.pin_at(p));
                (x - 0.1, y - 0.1, x + 0.1, y + 0.1)
            }));
        }
        found.extend(
            self.wires
                .iter()
                .chain(
                    &self
                        .frames
                        .iter()
                        .map(|f| (0, f.0, f.1))
                        .collect::<Vec<_>>(),
                )
                .map(|(_, a, b)| {
                    let (a, b) = (mm(*a), mm(*b));
                    (
                        a.0.min(b.0) - 0.1,
                        a.1.min(b.1) - 0.1,
                        a.0.max(b.0) + 0.1,
                        a.1.max(b.1) + 0.1,
                    )
                }),
        );
        found
    }
    /// Smallest grid rectangle around everything drawn.
    fn bounds(&self) -> (i32, i32, i32, i32) {
        let r = self
            .rects()
            .into_iter()
            .fold((f64::MAX, f64::MAX, f64::MIN, f64::MIN), |r: Rect, o| {
                (r.0.min(o.0), r.1.min(o.1), r.2.max(o.2), r.3.max(o.3))
            });
        if r.0 > r.2 {
            return (0, 0, 0, 0);
        }
        let low = |v: f64| (v / GRID).floor() as i32;
        (low(r.0), low(r.1), steps(r.2), steps(r.3))
    }
    fn shift(&mut self, d: P) {
        let to = |p: &mut P| *p = (p.0 + d.0, p.1 + d.1);
        self.symbols.iter_mut().for_each(|s| s.shift(d));
        self.wires.iter_mut().for_each(|w| {
            to(&mut w.1);
            to(&mut w.2)
        });
        self.labels.iter_mut().for_each(|l| to(&mut l.at));
        self.texts.iter_mut().for_each(|t| t.shift(d));
        self.frames.iter_mut().for_each(|f| {
            to(&mut f.0);
            to(&mut f.1)
        });
    }
    fn absorb(&mut self, o: Block) {
        self.symbols.extend(o.symbols);
        self.wires.extend(o.wires);
        self.labels.extend(o.labels);
        self.texts.extend(o.texts);
        self.frames.extend(o.frames);
    }
}

/// Two-pin parts in series. `parts` holds the part, the pad facing the start and the pad facing the end.
#[derive(Clone)]
struct Chain {
    parts: Vec<(usize, usize, usize)>,
    used: bool,
}
impl Chain {
    fn reversed(&self) -> Chain {
        Chain {
            parts: self
                .parts
                .iter()
                .rev()
                .map(|&(p, a, b)| (p, b, a))
                .collect(),
            used: self.used,
        }
    }
}
struct Context<'a> {
    b: &'a Board,
    nets: Vec<Net>,
    kinds: Vec<Kind>,
    pads: Vec<Vec<usize>>,
    chains: Vec<Chain>,
    named: Vec<bool>,
}
impl Context<'_> {
    fn net(&self, pad: usize) -> usize {
        self.b.pads[pad].net
    }
    fn class(&self, net: usize) -> Class {
        self.nets[net].class
    }
    fn is_rail(&self, net: usize) -> bool {
        net != 0 && self.class(net) != Class::Signal
    }
    fn ends(&self, c: &Chain) -> (usize, usize) {
        (
            self.net(c.parts[0].1),
            self.net(c.parts[c.parts.len() - 1].2),
        )
    }
    fn rail(&self, net: usize, at: P, dir: P) -> Symbol {
        symbols::rail(&self.nets, net, at, dir)
    }
    /// Unused chains that touch a net, turned so that they start there.
    fn chains_at(&self, net: usize) -> Vec<(usize, Chain)> {
        let free = self.chains.iter().enumerate().filter(|(_, c)| !c.used);
        free.filter_map(|(i, c)| {
            let (a, z) = self.ends(c);
            if a == net {
                Some((i, c.clone()))
            } else if z == net {
                Some((i, c.reversed()))
            } else {
                None
            }
        })
        .collect()
    }
    fn new(b: &Board, plain: bool) -> Context<'_> {
        let nets = nets(b);
        let kinds: Vec<Kind> = b.parts.iter().map(|p| symbols::classify(b, p)).collect();
        let mut pads = vec![vec![]; b.nets.len()];
        for (i, p) in b.pads.iter().enumerate() {
            pads[p.net].push(i);
        }
        let two: Vec<bool> = b
            .parts
            .iter()
            .zip(&kinds)
            .map(|(p, k)| {
                let (a, z) = (b.pads[p.pads.start].net, b.pads[p.pads.end - 1].net);
                p.pads.len() == 2
                    && !matches!(k, Kind::Ic | Kind::Header)
                    && a != 0
                    && z != 0
                    && a != z
            })
            .collect();
        let link: Vec<bool> = (0..b.nets.len())
            .map(|n| {
                n != 0
                    && nets[n].class == Class::Signal
                    && pads[n].len() == 2
                    && pads[n].iter().all(|&i| two[b.pads[i].owner])
            })
            .collect();
        let mut chains = vec![];
        let mut seen = vec![false; b.parts.len()];
        for part in (0..b.parts.len()).filter(|&p| two[p] && !plain) {
            let range = &b.parts[part].pads;
            let other = |pad: usize| {
                let r = &b.parts[b.pads[pad].owner].pads;
                r.start + r.end - 1 - pad
            };
            let Some(start) = range.clone().find(|&i| !link[b.pads[i].net]) else {
                continue;
            };
            if seen[part] {
                continue;
            }
            let mut parts = vec![];
            let mut pad = start;
            loop {
                let owner = b.pads[pad].owner;
                seen[owner] = true;
                let out = other(pad);
                parts.push((owner, pad, out));
                let net = b.pads[out].net;
                if !link[net] {
                    break;
                }
                pad = *pads[net].iter().find(|&&i| i != out).unwrap();
            }
            chains.push(Chain { parts, used: false });
        }
        Context {
            named: vec![],
            b,
            nets,
            kinds,
            pads,
            chains,
        }
    }
    /// Carry the name of a net on a wire that leaves `from`, unless the net is wired to its other ends.
    fn stub(&self, k: &mut Block, net: usize, from: P, dir: P) {
        if net == 0 || self.is_rail(net) || !self.named[net] {
            return;
        }
        let long = steps(text_width(&self.nets[net].name, 1.27) + 0.9);
        let far = (from.0 + long * dir.0, from.1 + long * dir.1);
        k.wire(net, from, far);
        k.labels.push(Label {
            net,
            name: self.nets[net].name.clone(),
            at: if dir == (-1, 0) || dir == (0, 1) {
                far
            } else {
                from
            },
            angle: if dir.0 == 0 { 90 } else { 0 },
        });
    }
    /// Draw a chain from `start` towards `dir`. Returns where an open chain ends.
    fn lay(&self, k: &mut Block, chain: &Chain, start: P, dir: P) -> P {
        let along = |p: P, n: i32| (p.0 + n * dir.0, p.1 + n * dir.1);
        let mut at = start;
        for (i, &(part, near, far)) in chain.parts.iter().enumerate() {
            if i > 0 {
                let next = along(at, 3);
                k.wire(self.net(near), at, next);
                at = next;
            }
            let mut s = symbols::standard(self.b, part, self.kinds[part]);
            s.attach(near, at, (-dir.0, -dir.1));
            if dir.0 == 0 {
                s.text_beside()
            } else {
                s.text_around()
            }
            at = s.pin_at(s.pin_of(far));
            k.symbols.push(s);
        }
        let net = self.ends(chain).1;
        if self.is_rail(net) {
            let glyph = if self.class(net) == Class::Ground {
                (0, 1)
            } else {
                (0, -1)
            };
            if dir.0 != 0 {
                let next = along(at, 1);
                k.wire(net, at, next);
                at = next;
            }
            k.symbols
                .push(self.rail(net, at, if dir.0 == 0 { dir } else { glyph }));
        } else {
            self.stub(k, net, at, dir);
        }
        at
    }
}

/// Connect everything that belongs to one vertical side of a symbol: rails, pull resistors and series parts.
/// `rows` are the pads and their heights, `x0` the pin ends and `dir` the outward direction.
fn dress(c: &mut Context, k: &mut Block, me: usize, rows: &[(usize, i32)], x0: i32, dir: i32) {
    let Some(top) = rows.iter().map(|r| r.1).min() else {
        return;
    };
    let bottom = rows.iter().map(|r| r.1).max().unwrap();
    let x = |offset: i32| x0 + dir * offset;
    let half = |net: usize, c: &Context| (text_width(&c.nets[net].name, 1.27) / 2. / GRID).max(0.8);
    // Lane: how far out vertical wires reach. Edge: how far out anything reaches.
    let (mut lane, mut edge) = (0i32, 0f64);

    let mut rails: Vec<(usize, Vec<i32>)> = vec![];
    for &(pad, y) in rows {
        let net = c.net(pad);
        if c.is_rail(net) {
            match rails.iter_mut().find(|r| r.0 == net) {
                Some(r) => r.1.push(y),
                None => rails.push((net, vec![y])),
            }
        }
    }
    let (mut ups, mut downs, mut sides) = (vec![], vec![], vec![]);
    for (net, mut ys) in rails {
        ys.sort();
        let power = c.class(net) == Class::Power;
        if !power {
            ys.reverse();
        }
        // A vertical tap may cross two other rows. Rails deeper inside get a symbol on their own row.
        let crossed = |y: i32| {
            let outside = |r: &i32| if power { *r < y } else { *r > y };
            rows.iter()
                .filter(|r| outside(&r.1) && c.net(r.0) != net)
                .count()
        };
        let (near, mut far): (Vec<i32>, Vec<i32>) = ys.into_iter().partition(|y| crossed(*y) <= 2);
        if !near.is_empty() {
            if power { &mut ups } else { &mut downs }.push((net, near));
        }
        far.sort();
        while !far.is_empty() {
            let run = (1..far.len())
                .find(|&i| far[i] != far[i - 1] + 1)
                .unwrap_or(far.len());
            sides.push((net, far.drain(..run).collect::<Vec<i32>>()));
        }
    }
    ups.sort_by_key(|u| u.1.iter().max().copied());
    downs.sort_by_key(|d| -d.1.iter().min().unwrap());
    let clash = ups.iter().flat_map(|u| &u.1).max() > downs.iter().flat_map(|d| &d.1).min()
        && !ups.is_empty()
        && !downs.is_empty();
    let mut spans: Vec<(i32, i32)> = vec![];
    let mut next = 1;
    for (list, end, glyph) in [(&downs, bottom + 1, 1), (&ups, top - 1, -1)] {
        if !clash {
            next = 1;
        }
        let mut last = None;
        for (net, ys) in list {
            let h = half(*net, c);
            if let Some(before) = last {
                next = next
                    .max((edge.max(0.) + 0.4 + h).ceil() as i32)
                    .max(before + 2);
            }
            for y in ys {
                k.wire(*net, (x0, *y), (x(next), *y));
            }
            let first = if glyph > 0 {
                ys.iter().min()
            } else {
                ys.iter().max()
            };
            let mut points: Vec<i32> = ys.clone();
            points.push(end);
            k.wire(*net, (x(next), *first.unwrap()), (x(next), end));
            spans.push((*points.iter().min().unwrap(), *points.iter().max().unwrap()));
            k.symbols.push(c.rail(*net, (x(next), end), (0, glyph)));
            lane = lane.max(next);
            edge = edge.max(next as f64 + h);
            last = Some(next);
            next += 1;
        }
    }
    for (net, ys) in sides {
        let (a, z) = (ys[0], ys[ys.len() - 1]);
        let hit = spans.iter().any(|s| s.0 <= z && a <= s.1);
        let o = if hit { lane + 1 } else { 1 };
        for y in &ys {
            k.wire(net, (x0, *y), (x(o), *y));
        }
        k.wire(net, (x(o), a), (x(o), z));
        k.symbols.push(c.rail(net, (x(o), (a + z) / 2), (dir, 0)));
        let far = o as f64 + 1.4 + 2. * half(net, c);
        edge = edge.max(far);
        lane = lane.max(far.ceil() as i32);
    }

    // Pull resistors and other parts between one signal and a rail.
    let mut seen = vec![];
    let mut above: Option<(f64, f64)> = None;
    let mut pulls = 0;
    let base = edge;
    let mut reach = [base, base];
    let mut order: Vec<_> = rows.to_vec();
    order.sort_by_key(|r| r.1);
    for upwards in [true, false] {
        if !upwards {
            order.reverse();
            seen.clear();
        }
        for &(pad, y) in &order {
            let net = c.net(pad);
            if net == 0 || c.is_rail(net) || seen.contains(&net) {
                continue;
            }
            seen.push(net);
            for (i, chain) in c.chains_at(net) {
                let rail = c.ends(&chain).1;
                let up = c.class(rail) == Class::Power;
                if chain.parts.len() != 1 || !c.is_rail(rail) || up != upwards || pulls == MAX_PULLS
                {
                    continue;
                }
                c.chains[i].used = true;
                pulls += 1;
                let part = &c.b.parts[chain.parts[0].0];
                let words = text_width(&part.name, 1.27)
                    .max(text_width(&symbols::display_value(part), 1.27));
                let text = (words + 2.7) / GRID + 0.2;
                let h = half(rail, c).max(1.);
                let e = &mut reach[upwards as usize];
                // Reference and value stand to the right of the part.
                let (inner, outer) = if dir > 0 {
                    (h, text.max(h))
                } else {
                    (text.max(h), h)
                };
                let mut o = (*e + 0.4 + inner).ceil() as i32;
                // Down and up drops never share a column, so they cannot meet on a corner.
                while !upwards && k.wires.iter().any(|w| w.1 .0 == x(o) && w.2 .0 == x(o)) {
                    o += 1;
                }
                *e = o as f64 + outer;
                let end = if upwards { top - 2 } else { bottom + 2 };
                k.wire(net, (x0, y), (x(o), y));
                k.wire(net, (x(o), y), (x(o), end));
                let away = if upwards { (0, -1) } else { (0, 1) };
                c.lay(k, &chain, (x(o), end), away);
                lane = lane.max(o);
                if upwards && c.kinds[chain.parts[0].0] == Kind::Resistor {
                    let at = x(o) as f64 * GRID;
                    above = Some(above.map_or((at, at), |(a, b)| (at.min(a), at.max(b))));
                }
            }
        }
    }
    if let Some((a, b)) = above {
        let y = (top - 9) as f64 * GRID;
        let mut note = Text::new("Pull-ups", ((a + b) / 2., y), 1.5, Align::Middle);
        note.bold = true;
        k.texts.push(note);
    }

    // Series parts leave horizontally, one below the other, without touching rows that pass through.
    let mut series = vec![];
    let mut through = vec![];
    for &(pad, y) in rows {
        let net = c.net(pad);
        if net == 0 || c.is_rail(net) {
            continue;
        }
        let mine: Vec<_> = c
            .chains_at(net)
            .into_iter()
            .filter(|(_, ch)| c.ends(ch).1 != net)
            .collect();
        let local = |i: usize| {
            let owner = c.b.pads[i].owner;
            owner == me
                || k.symbols.iter().any(|s| s.part == Some(owner))
                || mine
                    .iter()
                    .any(|(_, ch)| ch.parts.iter().any(|p| p.0 == owner))
        };
        if !c.pads[net].iter().all(|&i| local(i)) {
            through.push(y);
        }
        for (i, chain) in mine {
            c.chains[i].used = true;
            series.push((y, chain));
        }
    }
    let start = lane + 2 + series.len() as i32;
    let mut low = i32::MIN;
    for (row, chain) in series {
        let mut y = row.max(low);
        loop {
            let mut trial = Block::default();
            c.lay(&mut trial, &chain, (x(start), y), (dir, 0));
            let r = trial.rects();
            let passes = |y: &i32| {
                let at = *y as f64 * GRID;
                *y != row && r.iter().any(|r| r.1 < at + 0.3 && at - 0.3 < r.3)
            };
            let taken = k.rects();
            if through.iter().any(passes) || r.iter().any(|a| taken.iter().any(|o| overlaps(a, o)))
            {
                y += 1;
                continue;
            }
            k.absorb(trial);
            low = y + 1;
            break;
        }
    }

    for &(pad, y) in rows {
        let net = c.net(pad);
        if net == 0 || c.is_rail(net) || !c.named[net] {
            continue;
        }
        // On the column of a tap the name would belong to both wires.
        let from = if lane > 0 { lane + 1 } else { 0 };
        k.wire(net, (x0, y), (x(from), y));
        c.stub(k, net, (x(from), y), (dir, 0));
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Side {
    Left,
    Right,
    Top,
    Bottom,
}
/// Side of a pin by its name. `None` leaves the choice to the balance of the symbol.
fn pin_side(label: &str) -> Option<Side> {
    let name: String = label
        .to_ascii_uppercase()
        .trim_start_matches(['~', '/', '!'])
        .into();
    match rail_name(&name) {
        Some(true) => return Some(Side::Bottom),
        Some(false) => return Some(Side::Top),
        None => {}
    }
    if matches!(name.as_str(), "EP" | "PAD" | "EPAD" | "THERMAL") {
        return Some(Side::Bottom);
    }
    name.split(['_', '/']).find_map(|t| {
        let stem = t.trim_end_matches(|c: char| c.is_ascii_digit());
        let numbered = stem.len() < t.len();
        let starts = |list: &[&str]| list.iter().any(|p| t.starts_with(p));
        if matches!(
            stem,
            "VOUT" | "SW" | "TX" | "TXD" | "DOUT" | "CH" | "GP" | "GPIO" | "IO" | "Q" | "Y"
        ) || starts(&["INT", "IRQ", "DRDY", "MISO", "OUT", "LED", "ALERT", "GPIO"])
            || stem == "PWM" && numbered
        {
            Some(Side::Right)
        } else if matches!(
            stem,
            "SCL"
                | "SDA"
                | "PS"
                | "MOSI"
                | "SCK"
                | "SCLK"
                | "RX"
                | "RXD"
                | "ADDR"
                | "AD"
                | "A"
                | "EN"
                | "OE"
                | "CE"
                | "RST"
                | "NRST"
                | "RESET"
                | "BOOT"
                | "PWM"
                | "CLK"
                | "EXTCLK"
                | "MODE"
                | "SEL"
                | "FB"
                | "DIN"
                | "XIN"
                | "RUN"
                | "ASDA"
                | "ASCL"
        ) || starts(&[
            "CS", "SDO", "SDI", "IN", "RESET", "BOOT", "SCL", "SDA", "EN",
        ]) {
            Some(Side::Left)
        } else {
            None
        }
    })
}
/// General purpose pins may move to the emptier side.
fn is_flexible(label: &str) -> bool {
    let name = label.to_ascii_uppercase();
    pin_side(&name).is_none() || name.starts_with("GP") || name.starts_with("IO")
}
fn pin_type(c: &Context, pad: usize, name: &str) -> PinType {
    let net = c.net(pad);
    if rail_name(name).is_some() {
        return PinType::PowerIn;
    }
    let upper = name.to_ascii_uppercase();
    let word = upper.trim_end_matches(|c: char| c.is_ascii_digit());
    match pin_side(name) {
        // Strapped and shared outputs would raise false conflicts.
        Some(Side::Right)
            if !is_flexible(name) && net != 0 && !c.is_rail(net) && !matches!(word, "SW") =>
        {
            let drivers = c.pads[net].iter().filter(|&&i| {
                let p = &c.b.pads[i];
                c.kinds[p.owner] == Kind::Ic && pin_side(&p.label) == Some(Side::Right)
            });
            if drivers.count() == 1 {
                PinType::Output
            } else {
                PinType::Passive
            }
        }
        Some(Side::Left) if net != 0 => match word {
            "SDA" if !c.is_rail(net) => PinType::Bidirectional,
            _ if word.starts_with("SD") => PinType::Passive,
            _ => PinType::Input,
        },
        _ => PinType::Passive,
    }
}
/// A part that only turns one supply into another.
fn is_regulator(c: &Context, part: usize) -> bool {
    let pads = &c.b.parts[part].pads;
    let mut supplies: Vec<usize> = pads
        .clone()
        .map(|i| c.net(i))
        .filter(|&n| n != 0 && c.class(n) == Class::Power)
        .collect();
    supplies.sort();
    supplies.dedup();
    c.kinds[part] == Kind::Ic
        && pads.len() <= 8
        && supplies.len() >= 2
        && pads.clone().all(|i| c.net(i) == 0 || c.is_rail(c.net(i)))
}
fn volts(name: &str) -> f64 {
    let number = name.trim_start_matches('+').replacen('V', ".", 1);
    number.trim_end_matches('.').parse().unwrap_or(0.)
}
fn regulator_sides(c: &Context, part: usize) -> Vec<(usize, Side)> {
    let pads = c.b.parts[part].pads.clone();
    let label = |i: usize| c.b.pads[i].label.to_ascii_uppercase();
    let supplies = || {
        pads.clone()
            .filter(|&i| c.net(i) != 0 && c.class(c.net(i)) == Class::Power)
    };
    let input = supplies()
        .find(|&i| label(i).contains("IN"))
        .or_else(|| {
            let v = |i: &usize| volts(&c.nets[c.net(*i)].name);
            supplies().max_by(|a, b| v(a).total_cmp(&v(b)).then(b.cmp(a)))
        })
        .map(|i| c.net(i));
    pads.map(|i| {
        let net = c.net(i);
        let side = match c.class(net) {
            Class::Ground => Side::Bottom,
            Class::Power if Some(net) != input => Side::Right,
            _ => Side::Left,
        };
        (i, side)
    })
    .collect()
}

/// Position of each net on the connectors of one column, so that pins can follow the same order.
type Rank = HashMap<usize, (usize, usize)>;
fn rank(c: &Context, headers: &[usize]) -> Rank {
    let mut found = Rank::new();
    for (i, &h) in headers.iter().enumerate() {
        for (j, pad) in c.b.parts[h].pads.clone().enumerate() {
            let net = c.net(pad);
            if net == 0 || c.is_rail(net) {
                continue;
            }
            found.entry(net).or_insert((i, j));
            for (_, chain) in c.chains_at(net) {
                let far = c.ends(&chain).1;
                if !c.is_rail(far) {
                    found.entry(far).or_insert((i, j));
                }
            }
        }
    }
    found
}
fn ic(c: &mut Context, part: usize, left: &Rank, right: &Rank) -> Block {
    let b = c.b;
    let p = &b.parts[part];
    let mut sides = if is_regulator(c, part) {
        regulator_sides(c, part)
    } else {
        p.pads
            .clone()
            .map(|i| {
                let pad = &b.pads[i];
                let net = pad.net;
                let label = pad.label.as_str();
                let generic = label.is_empty() || label.parse::<u32>().is_ok();
                let known = pin_side(if generic { &c.nets[net].name } else { label });
                let side = match (known, c.class(net)) {
                    (None, Class::Ground) if net != 0 => Some(Side::Bottom),
                    (Some(Side::Top), Class::Ground) if net != 0 => Some(Side::Left),
                    (Some(Side::Bottom), Class::Power) => Some(Side::Left),
                    _ => known,
                };
                (i, side)
            })
            .collect::<Vec<_>>()
            .into_iter()
            .map(|(i, side)| (i, side.unwrap_or(Side::Right)))
            .collect::<Vec<_>>()
    };
    if !is_regulator(c, part) {
        loop {
            let count = |s: Side| sides.iter().filter(|v| v.1 == s).count();
            let (l, r) = (count(Side::Left), count(Side::Right));
            let (from, to, wide, narrow) = if r > l {
                (Side::Right, Side::Left, r, l)
            } else {
                (Side::Left, Side::Right, l, r)
            };
            if wide < narrow + 2 {
                break;
            }
            let pinned = if to == Side::Left { right } else { left };
            let label = |i: usize| b.pads[i].label.as_str();
            // Unnamed pins move before general purpose pins.
            let movable = |v: &&mut (usize, Side)| {
                v.1 == from && is_flexible(label(v.0)) && !pinned.contains_key(&c.net(v.0))
            };
            let mut list: Vec<_> = sides.iter_mut().filter(movable).collect();
            list.sort_by_key(|v| (pin_side(label(v.0)).is_some(), std::cmp::Reverse(v.0)));
            match list.into_iter().next() {
                Some(v) => v.1 = to,
                None => break,
            }
        }
    }
    let row_order = |side: Side, order: &Rank| {
        let mut list: Vec<(u8, (usize, usize), usize)> = sides
            .iter()
            .filter(|v| v.1 == side)
            .map(|&(i, _)| {
                let net = c.net(i);
                let none = (usize::MAX, 0);
                match c.class(net) {
                    _ if net == 0 => (2, none, i),
                    Class::Power => (0, (net, 0), i),
                    Class::Ground => (3, (net, 0), i),
                    Class::Signal => (1, *order.get(&net).unwrap_or(&none), i),
                }
            })
            .collect();
        list.sort();
        let mut y = 0;
        let mut last = None;
        let mut rows = vec![];
        for (group, _, pad) in list {
            if last.is_some_and(|l| l != group && (l == 0 || group == 3)) {
                y += 1;
            }
            rows.push((pad, y));
            y += 1;
            last = Some(group);
        }
        rows
    };
    let columns = |side: Side| {
        let mut list: Vec<(usize, usize)> = sides
            .iter()
            .filter(|v| v.1 == side)
            .map(|v| (c.net(v.0), v.0))
            .collect();
        list.sort();
        let mut x = 0;
        let mut placed: Vec<(usize, i32)> = vec![];
        for (i, &(net, pad)) in list.iter().enumerate() {
            if i > 0 {
                let before = list[i - 1].0;
                let words = |n: usize| text_width(&c.nets[n].name, 1.27) / 2.;
                x += if net == before && net != 0 {
                    1
                } else {
                    steps(words(net) + words(before) + 1.).max(2)
                };
            }
            placed.push((pad, x));
        }
        placed
    };
    let (mut lefts, mut rights) = (row_order(Side::Left, left), row_order(Side::Right, right));
    let (mut tops, mut bottoms) = (columns(Side::Top), columns(Side::Bottom));
    let name = |i: usize| b.pads[i].label.clone();
    let words = |list: &[(usize, i32)]| {
        list.iter()
            .map(|v| text_width(&name(v.0), 1.27))
            .fold(0., f64::max)
    };
    let mut s = symbols::blank(b, part, Kind::Ic);
    s.pin_text = true;
    let value_size = 1.27 * (24. / s.value.chars().count() as f64).min(1.);
    let title = text_width(&s.reference, 1.6).max(text_width(&s.value, value_size));
    let (lw, rw) = (words(&lefts), words(&rights));
    let span = |list: &[(usize, i32)]| list.last().map_or(0, |v| v.1);
    let w = steps(lw + rw + title + 5.)
        .max(span(&tops) + 2)
        .max(span(&bottoms) + 2)
        .max(4);
    let band = |list: &[(usize, i32)]| {
        if list.is_empty() {
            1
        } else {
            steps(words(list) + 1.6).max(1)
        }
    };
    let (head, foot) = (band(&tops), band(&bottoms));
    let rows = (span(&lefts).max(span(&rights)) + 1).max(3);
    let h = head + rows - 1 + foot;
    for list in [&mut lefts, &mut rights] {
        let used = span(list) + 1;
        let first = if list.is_empty() {
            0
        } else {
            head + (rows - used) / 2
        };
        list.iter_mut().for_each(|v| v.1 += first);
    }
    for list in [&mut tops, &mut bottoms] {
        let first = (w - span(list)) / 2;
        list.iter_mut().for_each(|v| v.1 += first);
    }
    let mut add = |list: &[(usize, i32)], out: P, at: &dyn Fn(i32) -> P| {
        for &(i, v) in list {
            s.pins.push(Pin {
                number: b.pads[i].num.to_string(),
                name: name(i),
                at: at(v),
                out,
                length: GRID,
                ty: pin_type(c, i, &name(i)),
                pad: Some(i),
            });
        }
    };
    add(&lefts, (-1, 0), &|y| (-1, y));
    add(&rights, (1, 0), &|y| (w + 1, y));
    add(&tops, (0, -1), &|x| (x, -1));
    add(&bottoms, (0, 1), &|x| (x, h + 1));
    let corner = mm((w, h));
    s.graphics = vec![Prim::Body((0., 0.), corner)];
    s.body = (0., 0., corner.0, corner.1);
    let middle = (
        (lw + corner.0 - rw) / 2.,
        (head as f64 + (rows - 1) as f64 / 2.) * GRID,
    );
    let mut reference = Text::new(&s.reference, (middle.0, middle.1 - 1.4), 1.6, Align::Middle);
    reference.bold = true;
    s.value_text = Some(Text::new(
        &s.value,
        (middle.0, middle.1 + 1.4),
        value_size,
        Align::Middle,
    ));
    s.reference_text = Some(reference);

    let mut k = Block::default();
    k.symbols.push(s);
    dress(c, &mut k, part, &lefts, -1, -1);
    dress(c, &mut k, part, &rights, w + 1, 1);
    for (list, y, out) in [(&tops, -1, -1), (&bottoms, h + 1, 1)] {
        let mut i = 0;
        while i < list.len() {
            let net = c.net(list[i].0);
            let same = list[i..].iter().take_while(|v| c.net(v.0) == net).count();
            let group = &list[i..i + if net == 0 { 1 } else { same }];
            i += group.len();
            if c.is_rail(net) {
                let mut at = (group[0].1, y);
                if group.len() > 1 {
                    let bus = y + out;
                    for v in group {
                        k.wire(net, (v.1, y), (v.1, bus));
                    }
                    k.wire(net, (group[0].1, bus), (group[group.len() - 1].1, bus));
                    at = (group[group.len() / 2].1, bus);
                }
                k.symbols.push(c.rail(net, at, (0, out)));
            } else {
                for v in group {
                    c.stub(&mut k, net, (v.1, y), (0, out));
                }
            }
        }
    }
    k
}
/// `dir` is the side of the pins: 1 for a connector on the left edge of the sheet.
fn header(c: &mut Context, part: usize, dir: i32) -> Block {
    let b = c.b;
    let p = &b.parts[part];
    let n = p.pads.len() as i32;
    let mut s = symbols::blank(b, part, Kind::Header);
    s.pin_text = true;
    let words = p
        .pads
        .clone()
        .map(|i| text_width(&b.pads[i].label, 1.27))
        .fold(0., f64::max);
    let w = steps(words + 3.4).max(2);
    let far = -dir as f64 * w as f64 * GRID;
    let bottom = (n + 1) as f64 * GRID;
    s.body = (far.min(0.), 0., far.max(0.), bottom);
    s.graphics = vec![Prim::Body((s.body.0, 0.), (s.body.2, bottom))];
    let rows: Vec<(usize, i32)> = p.pads.clone().zip(1..).collect();
    for &(i, y) in &rows {
        s.graphics
            .push(Prim::Circle((-dir as f64 * 0.9, y as f64 * GRID), 0.45));
        s.pins.push(Pin {
            number: b.pads[i].num.to_string(),
            name: b.pads[i].label.clone(),
            at: (dir, y),
            out: (dir, 0),
            length: GRID,
            ty: PinType::Passive,
            pad: Some(i),
        });
    }
    let align = if dir > 0 { Align::End } else { Align::Start };
    let x = -dir as f64 * 0.3;
    s.set_text((x, -1.2), (x, bottom + 1.2), align);
    let mut k = Block::default();
    k.symbols.push(s);
    dress(c, &mut k, part, &rows, dir, dir);
    k
}
fn mosfet(c: &mut Context, part: usize) -> Block {
    let mut s = symbols::standard(c.b, part, Kind::Mosfet);
    let [g, d, src] = [0, 1, 2].map(|i| s.pins[i].pad.unwrap());
    s.set_text((5.1, 0.7), (5.1, 2.8), Align::Start);
    let mut k = Block::default();
    k.symbols.push(s);
    let is_signal = |c: &Context, net: usize| net != 0 && !c.is_rail(net);

    let gate = c.net(g);
    if c.is_rail(gate) {
        k.symbols.push(c.rail(gate, (-2, 0), (-1, 0)));
    } else if gate != 0 {
        let mut x = -2;
        let pulls: Vec<_> = c
            .chains_at(gate)
            .into_iter()
            .filter(|(_, ch)| ch.parts.len() == 1 && c.is_rail(c.ends(ch).1))
            .collect();
        for (i, chain) in pulls {
            c.chains[i].used = true;
            let y = if c.class(c.ends(&chain).1) == Class::Power {
                -1
            } else {
                1
            };
            k.wire(gate, (x, 0), (x - 5, 0));
            x -= 5;
            k.wire(gate, (x, 0), (x, y));
            c.lay(&mut k, &chain, (x, y), (0, y));
        }
        let feed = c.chains_at(gate).into_iter().find(|(_, ch)| {
            let far = c.ends(ch).1;
            is_signal(c, far) && far != c.net(d)
        });
        if let Some((i, chain)) = feed {
            c.chains[i].used = true;
            k.wire(gate, (x, 0), (x - 3, 0));
            c.lay(&mut k, &chain, (x - 3, 0), (-1, 0));
        } else {
            if x < -2 {
                k.wire(gate, (x, 0), (x - 1, 0));
                x -= 1;
            }
            c.stub(&mut k, gate, (x, 0), (-1, 0));
        }
    }
    for (pad, y, up) in [(d, -2, -1), (src, 2, 1)] {
        let net = c.net(pad);
        if c.is_rail(net) {
            let glyph = if c.class(net) == Class::Ground { 1 } else { -1 };
            if glyph == up {
                k.symbols.push(c.rail(net, (1, y), (0, up)));
            } else {
                k.symbols.push(c.rail(net, (1, y), (1, 0)));
            }
            continue;
        }
        if net == 0 {
            continue;
        }
        // Flyback diode, load or sense resistor in line with the transistor.
        let node = y + 2 * up;
        let mut x = 1;
        for (i, chain) in c.chains_at(net) {
            let far = c.ends(&chain).1;
            let fits = c.is_rail(far) && (c.class(far) == Class::Power) == (up < 0);
            if !fits {
                continue;
            }
            c.chains[i].used = true;
            if x > 1 {
                k.wire(net, (x - 6, node), (x, node));
            } else {
                k.wire(net, (1, y), (1, node));
            }
            k.wire(net, (x, node), (x, node + up));
            c.lay(&mut k, &chain, (x, node + up), (0, up));
            x += 6;
        }
        if c.named[net] {
            let from = (if x > 1 { x - 5 } else { 2 }, node);
            k.wire(net, (1, y), (1, node));
            k.wire(net, (1, node), from);
            c.stub(&mut k, net, from, (1, 0));
        }
    }
    k
}
/// A switch with two pads per contact.
fn double_switch(c: &mut Context, part: usize) -> Block {
    let mut s = symbols::standard(c.b, part, Kind::Switch);
    s.text_around();
    let rows = |x: i32| -> Vec<(usize, i32)> {
        let side = s.pins.iter().filter(|p| p.out.0 == x);
        side.map(|p| (p.pad.unwrap(), p.at.1)).collect()
    };
    let (left, right) = (rows(-1), rows(1));
    let mut k = Block::default();
    k.symbols.push(s);
    dress(c, &mut k, part, &left, -2, -1);
    dress(c, &mut k, part, &right, 2, 1);
    k
}
/// A part or chain that belongs to no other group.
fn loose(c: &Context, chain: &Chain) -> Block {
    let mut k = Block::default();
    let (a, z) = c.ends(chain);
    let rail = |n: usize| c.is_rail(n);
    if rail(a) && rail(z) && c.class(a) != c.class(z) {
        let down = if c.class(a) == Class::Power {
            chain.clone()
        } else {
            chain.reversed()
        };
        k.symbols.push(c.rail(c.ends(&down).0, (0, 0), (0, -1)));
        c.lay(&mut k, &down, (0, 0), (0, 1));
        return k;
    }
    let chain = if rail(a) && !rail(z) {
        chain.reversed()
    } else {
        chain.clone()
    };
    c.lay(&mut k, &chain, (0, 0), (1, 0));
    let a = c.ends(&chain).0;
    if rail(a) {
        let glyph = if c.class(a) == Class::Ground {
            (0, 1)
        } else {
            (0, -1)
        };
        k.wire(a, (-1, 0), (0, 0));
        k.symbols.push(c.rail(a, (-1, 0), glyph));
    } else {
        c.stub(&mut k, a, (0, 0), (-1, 0));
    }
    k
}
/// Bypass capacitors between a supply wire and a ground wire.
fn bank(c: &Context, caps: &[Chain], power: usize, ground: usize) -> Block {
    let mut k = Block::default();
    let wide = caps
        .iter()
        .map(|ch| {
            let p = &c.b.parts[ch.parts[0].0];
            steps(text_width(&p.name, 1.27).max(text_width(&p.value, 1.27)) + 6.)
        })
        .max()
        .unwrap()
        .max(CAP_PITCH);
    let last = (caps.len() as i32 - 1) * wide;
    k.wire(power, (0, 0), (last, 0));
    k.wire(ground, (0, 6), (last, 6));
    for (i, chain) in caps.iter().enumerate() {
        let x = i as i32 * wide;
        let mut s = symbols::standard(c.b, chain.parts[0].0, Kind::Capacitor);
        s.attach(chain.parts[0].1, (x, 1), (0, -1));
        s.text_beside();
        k.symbols.push(s);
        k.wire(power, (x, 0), (x, 1));
        k.wire(ground, (x, 5), (x, 6));
    }
    k.symbols.push(c.rail(power, (0, 0), (0, -1)));
    k.symbols.push(c.rail(ground, (0, 6), (0, 1)));
    k
}
fn flags(c: &Context) -> Vec<Block> {
    let of = |class: Class| (1..c.nets.len()).filter(move |&n| c.class(n) == class);
    of(Class::Power)
        .chain(of(Class::Ground))
        .map(|n| {
            let mut k = Block::default();
            k.wire(n, (0, 0), (0, 1));
            if c.class(n) == Class::Ground {
                k.symbols.push(symbols::flag(n, (0, 0), (0, -1)));
                k.symbols.push(c.rail(n, (0, 1), (0, 1)));
            } else {
                k.symbols.push(c.rail(n, (0, 0), (0, -1)));
                k.symbols.push(symbols::flag(n, (0, 1), (0, 1)));
            }
            k
        })
        .collect()
}

/// Left to right, top aligned, wrapped at `limit`.
fn flow(blocks: Vec<Block>, limit: i32, gap: i32) -> Block {
    let mut all = Block::default();
    let (mut x, mut y, mut tall) = (0, 0, 0);
    for mut k in blocks {
        let r = k.bounds();
        let (w, h) = (r.2 - r.0, r.3 - r.1);
        if x > 0 && x + w > limit {
            x = 0;
            y += tall + gap;
            tall = 0;
        }
        k.shift((x - r.0, y - r.1));
        x += w + gap;
        tall = tall.max(h);
        all.absorb(k);
    }
    all
}
fn section(title: &str, blocks: Vec<Block>, limit: i32) -> Option<Block> {
    if blocks.is_empty() {
        return None;
    }
    let mut all = flow(blocks, limit - 4, 3);
    let r = all.bounds();
    let mut heading = Text::new(title, mm((r.0 - 1, r.1 - 2)), 2., Align::Start);
    heading.bold = true;
    all.frames.push((
        (r.0 - 2, r.1 - 3),
        ((r.2 + 2).max(r.0 + steps(heading.width())), r.3 + 1),
    ));
    all.texts.push(heading);
    Some(all)
}
/// Equal cells filled column by column.
fn matrix(title: &str, blocks: Vec<Block>, height: i32) -> Block {
    let size = |k: &Block| {
        let r = k.bounds();
        (r.2 - r.0, r.3 - r.1)
    };
    let cell = blocks
        .iter()
        .map(size)
        .fold((0, 0), |a, s| (a.0.max(s.0 + 3), a.1.max(s.1 + 1)));
    let high = (height / cell.1).max(3) as usize;
    let mut all = Block::default();
    for (i, mut k) in blocks.into_iter().enumerate() {
        let r = k.bounds();
        let (x, y) = ((i / high) as i32 * cell.0, (i % high) as i32 * cell.1);
        k.shift((x - r.0, y - r.1));
        all.absorb(k);
    }
    let mut heading = Text::new(title, mm((0, -2)), 2., Align::Start);
    heading.bold = true;
    all.texts.push(heading);
    all
}

struct Plan {
    columns: Vec<Vec<Block>>,
    bypass: Vec<Block>,
    power: Vec<Block>,
}
fn plan(c: &mut Context) -> Plan {
    let b = c.b;
    let of = |k: Kind, c: &Context| -> Vec<usize> {
        (0..b.parts.len())
            .filter(|&i| c.kinds[i] == k && !b.parts[i].hole())
            .collect()
    };
    let signals = |c: &Context, part: usize| -> Vec<usize> {
        let nets = b.parts[part].pads.clone().map(|i| c.net(i));
        nets.filter(|&n| n != 0 && !c.is_rail(n)).collect()
    };
    let (feeds, headers): (Vec<_>, Vec<_>) = of(Kind::Header, c)
        .into_iter()
        .partition(|&h| signals(c, h).is_empty());
    let (regulators, chips): (Vec<_>, Vec<_>) = of(Kind::Ic, c)
        .into_iter()
        .partition(|&i| is_regulator(c, i));

    // Connectors that feed inputs stand on the left, driven ones on the right.
    let flow_of = |c: &Context, h: usize| -> i32 {
        let mut score = 0;
        for net in signals(c, h) {
            let mut reached = vec![net];
            for (_, chain) in c.chains_at(net) {
                reached.push(c.ends(&chain).1);
            }
            for &pad in reached
                .iter()
                .filter(|&&n| !c.is_rail(n))
                .flat_map(|&n| &c.pads[n])
            {
                let p = &b.pads[pad];
                let label = if p.label.is_empty() {
                    &c.nets[net].name
                } else {
                    &p.label
                };
                score += match c.kinds[p.owner] {
                    Kind::Ic if pin_side(label) == Some(Side::Left) => -1,
                    Kind::Ic if pin_side(label) == Some(Side::Right) => 1,
                    Kind::Mosfet if p.alias == "gate" => -1,
                    Kind::Mosfet => 1,
                    _ => 0,
                };
            }
        }
        score
    };
    let score: HashMap<usize, i32> = headers.iter().map(|&h| (h, flow_of(c, h))).collect();
    let mut left: Vec<usize> = headers.iter().copied().filter(|h| score[h] < 0).collect();
    let mut right: Vec<usize> = headers.iter().copied().filter(|h| score[h] >= 0).collect();
    if left.is_empty() {
        let neutral = right.iter().copied().filter(|h| score[h] == 0);
        let best = neutral.max_by_key(|&h| (b.parts[h].pads.len(), std::cmp::Reverse(h)));
        if let Some(h) = best {
            right.retain(|&o| o != h);
            left.push(h);
        }
    }

    let natural = |&h: &usize| {
        let name = &b.parts[h].name;
        let stem = name.trim_end_matches(|c: char| c.is_ascii_digit());
        (
            stem.to_string(),
            name[stem.len()..].parse::<u64>().unwrap_or(0),
        )
    };
    left.sort_by_key(natural);
    right.sort_by_key(natural);

    let stages = of(Kind::Mosfet, c);
    let ends = |c: &Context, n: usize| {
        let active = |&&i: &&usize| {
            matches!(
                c.kinds[b.pads[i].owner],
                Kind::Header | Kind::Ic | Kind::Mosfet
            )
        };
        c.pads[n].iter().filter(active).count()
    };
    for n in 1..c.nets.len() {
        let crowded = [&left, &right, &stages, &chips].iter().any(|list| {
            list.len() > MAX_COLUMN && c.pads[n].iter().any(|&i| list.contains(&b.pads[i].owner))
        });
        c.named[n] |= c.class(n) == Class::Signal && (ends(c, n) > MAX_WIRED_ENDS || crowded);
    }

    let (from, to) = (rank(c, &left), rank(c, &right));
    let stages: Vec<Block> = stages.into_iter().map(|p| mosfet(c, p)).collect();
    let chips: Vec<Block> = chips.into_iter().map(|p| ic(c, p, &from, &to)).collect();
    let left: Vec<Block> = left.into_iter().map(|h| header(c, h, 1)).collect();
    let right: Vec<Block> = right.into_iter().map(|h| header(c, h, -1)).collect();
    let doubles = of(Kind::Switch, c)
        .into_iter()
        .filter(|&i| b.parts[i].pads.len() == 4);
    let mut rest: Vec<Block> = doubles.map(|i| double_switch(c, i)).collect();
    let mut power: Vec<Block> = feeds.into_iter().map(|h| header(c, h, 1)).collect();
    let none = Rank::new();
    power.extend(regulators.into_iter().map(|p| ic(c, p, &none, &none)));

    let mut groups: Vec<((usize, usize), Vec<Chain>)> = vec![];
    let mut others = vec![];
    for chain in c.chains.iter().filter(|ch| !ch.used) {
        let (a, z) = c.ends(chain);
        let chain = if c.class(a) == Class::Ground {
            chain.reversed()
        } else {
            chain.clone()
        };
        let bypass = chain.parts.len() == 1
            && c.kinds[chain.parts[0].0] == Kind::Capacitor
            && c.is_rail(a)
            && c.is_rail(z)
            && c.class(a) != c.class(z);
        if bypass {
            let key = c.ends(&chain);
            match groups.iter_mut().find(|g| g.0 == key) {
                Some(g) => g.1.push(chain),
                None => groups.push((key, vec![chain])),
            }
        } else {
            others.push(chain);
        }
    }
    let bypass = groups
        .iter()
        .flat_map(|((p, g), caps)| {
            caps.chunks(8)
                .map(|caps| bank(c, caps, *p, *g))
                .collect::<Vec<_>>()
        })
        .collect();
    rest.extend(others.iter().map(|ch| loose(c, ch)));
    // Parts with open or shorted pins never join a chain.
    let drawn = |i: usize| c.chains.iter().any(|ch| ch.parts.iter().any(|p| p.0 == i));
    for i in 0..b.parts.len() {
        let pads = &b.parts[i].pads;
        let two = pads.len() == 2 && !matches!(c.kinds[i], Kind::Ic | Kind::Header);
        if two && !drawn(i) {
            let parts = vec![(i, pads.start, pads.start + 1)];
            rest.push(loose(c, &Chain { parts, used: false }));
        }
    }
    power.extend(flags(c));

    let height = |list: &[Block]| {
        list.iter()
            .map(|k| k.bounds().3 - k.bounds().1 + 2)
            .sum::<i32>()
    };
    let middle = if chips.len() > MAX_COLUMN {
        60
    } else {
        height(&chips).max(40)
    };
    let pack = |title: &str, list: Vec<Block>| {
        if list.len() > MAX_COLUMN {
            vec![matrix(title, list, middle)]
        } else {
            list
        }
    };
    let rest = if height(&rest) > middle {
        vec![flow(rest, 60, 3)]
    } else {
        rest
    };
    Plan {
        columns: vec![
            pack("Inputs", left),
            pack("Devices", chips),
            pack("Output stages", stages),
            pack("Outputs", right),
            rest,
        ],
        bypass,
        power,
    }
}
/// Columns side by side. A column moves up or down until its first shared net runs straight.
fn arrange(c: &Context, columns: &[Vec<Block>], spread: i32) -> Vec<Block> {
    let mut done: Vec<Option<Vec<Block>>> = vec![None; columns.len()];
    let wired = |k: &Block| -> Vec<(usize, i32)> {
        let mut found = vec![];
        for s in &k.symbols {
            for p in &s.pins {
                let net = p.pad.map_or(0, |i| c.net(i));
                if net != 0 && !c.is_rail(net) && !c.named[net] {
                    found.push((net, s.pin_at(p).1));
                }
            }
        }
        found
    };
    for i in [1, 2, 0, 3, 4] {
        let fixed: Vec<(usize, i32)> = done.iter().flatten().flatten().flat_map(&wired).collect();
        let mut wanted: Vec<(i32, Block)> = vec![];
        let mut next = 0;
        for k in &columns[i] {
            let r = k.bounds();
            let shift = wired(k)
                .into_iter()
                .find_map(|(net, y)| fixed.iter().find(|f| f.0 == net).map(|f| f.1 - y));
            wanted.push((shift.unwrap_or(next - r.1), k.clone()));
            next = next.max(shift.unwrap_or(next - r.1) + r.3) + 2;
        }
        wanted.sort_by_key(|(y, k)| y + k.bounds().1);
        let mut low = i32::MIN;
        let mut column = vec![];
        for (y, mut k) in wanted {
            let r = k.bounds();
            let y = if low == i32::MIN {
                y
            } else {
                y.max(low + 2 - r.1)
            };
            k.shift((0, y));
            low = y + r.3;
            column.push(k);
        }
        done[i] = Some(column);
    }
    let mut x = 0;
    let mut placed = vec![];
    for column in done.into_iter().flatten().filter(|c| !c.is_empty()) {
        let left = column.iter().map(|k| k.bounds().0).min().unwrap();
        let right = column.iter().map(|k| k.bounds().2).max().unwrap();
        let mut lanes: Vec<usize> = column.iter().flat_map(&wired).map(|v| v.0).collect();
        lanes.sort();
        lanes.dedup();
        if !placed.is_empty() {
            x += 2 + (lanes.len() as i32).min(8) + spread;
        }
        for mut k in column {
            k.shift((x - left, 0));
            placed.push(k);
        }
        x += right - left;
    }
    placed
}
fn extent(blocks: &[Block]) -> (i32, i32, i32, i32) {
    blocks
        .iter()
        .map(|k| k.bounds())
        .reduce(|a, b| (a.0.min(b.0), a.1.min(b.1), a.2.max(b.2), a.3.max(b.3)))
        .unwrap_or_default()
}

pub fn build(b: &Board, plain: bool) -> Schematic {
    let mut named = vec![plain; b.nets.len()];
    loop {
        let (drawn, failed) = attempt(b, plain, &named);
        // A net without a route gets a name from the start, so that its groups make room for it.
        let known = failed.iter().all(|&n| named[n]);
        if known {
            return drawn;
        }
        failed.into_iter().for_each(|n| named[n] = true);
    }
}
fn attempt(b: &Board, plain: bool, named: &[bool]) -> (Schematic, Vec<usize>) {
    let mut c = Context::new(b, plain);
    c.named = named.to_vec();
    let plan = plan(&mut c);
    let used = plan.columns.iter().filter(|k| !k.is_empty()).count() as i32;
    let title = (steps(TITLE_MM.0), steps(TITLE_MM.1));
    let edge = steps(MARGIN_MM);
    let mut paper = ("User", 0., 0.);
    let mut blocks = vec![];
    for trial in PAPERS.iter().chain(&[("User", 0., 0.)]) {
        let main = arrange(&c, &plan.columns, 0);
        let m = extent(&main);
        let (mw, mh) = (m.2 - m.0, m.3 - m.1);
        let mut size = (trial.1, trial.2);
        let user = trial.1 == 0.;
        let inner = if user {
            (mw.max(360), 0)
        } else {
            (
                (size.0 / GRID) as i32 - 2 * edge,
                (size.1 / GRID) as i32 - 2 * edge,
            )
        };
        let limit = inner.0 - title.0 - 1;
        let sections: Vec<Block> = [("Decoupling", &plan.bypass), ("Power", &plan.power)]
            .into_iter()
            .filter_map(|(name, list)| section(name, list.clone(), limit))
            .collect();
        let foot = flow(sections, limit, 2);
        let f = foot.bounds();
        let (fw, fh) = (f.2 - f.0, f.3 - f.1);
        let low = if fh > 0 { fh + 2 } else { 0 };
        // Sections stand beside the title block, the drawing stays above both.
        let below = low.max(title.1 + 1);
        if user {
            let need = |v: i32| (v + 2 * edge + 1) as f64 * GRID;
            size = (need(mw.max(fw + title.0 + 1)), need(mh + below));
        } else if mw > inner.0 || mh + below > inner.1 || fw > limit {
            continue;
        }
        paper = (trial.0, size.0, size.1);
        let inner = (
            (size.0 / GRID) as i32 - 2 * edge,
            (size.1 / GRID) as i32 - 2 * edge,
        );
        // Use spare width for wider wiring channels instead of a blank margin.
        let spare = (inner.0 - mw) * 2 / 3 / (used - 1).max(1);
        let main = arrange(&c, &plan.columns, spare.clamp(0, 8));
        let m = extent(&main);
        let at = (
            edge + (inner.0 - (m.2 - m.0)) / 2 - m.0,
            edge + ((inner.1 - below - (m.3 - m.1)) / 2).max(0) - m.1,
        );
        blocks = main;
        blocks.iter_mut().for_each(|k| k.shift(at));
        let mut foot = foot;
        foot.shift((edge - f.0, edge + inner.1 - f.3));
        blocks.push(foot);
        break;
    }
    draw(b, c, paper, blocks)
}
/// Wire the placed groups and collect the result.
fn draw(
    b: &Board,
    c: Context,
    paper: (&'static str, f64, f64),
    blocks: Vec<Block>,
) -> (Schematic, Vec<usize>) {
    let mut all = Block::default();
    blocks.into_iter().for_each(|k| all.absorb(k));
    let mut grid = Grid::new((paper.1 / GRID) as i32 + 1, (paper.2 / GRID) as i32 + 1);
    let (mut ends, mut no_connects) = (vec![], vec![]);
    for s in &all.symbols {
        grid.cover(s.body_rect());
        s.texts().for_each(|t| grid.cover(t.rect()));
        for p in &s.pins {
            let (at, out) = (s.pin_at(p), s.pin_out(p));
            let net = p.pad.map_or(s.net, |i| c.net(i));
            grid.stem(at, (-out.0, -out.1), p.length);
            grid.pin(at, out, net, net != 0 && c.class(net) == Class::Signal);
            if net != 0 {
                ends.push(Terminal { net, at, out });
            }
            if p.pad.is_some_and(|i| b.pads[i].no_connect) {
                no_connects.push(at);
            }
        }
    }
    all.texts.iter().for_each(|t| grid.cover(t.rect()));
    for &(net, p, q) in &all.wires {
        grid.lay(net, p, q);
    }
    for l in &all.labels {
        grid.write(l.net, l);
    }
    for (p, q) in &all.frames {
        let (p, q) = (mm(*p), mm(*q));
        grid.cover((p.0, p.1, q.0, q.1));
    }
    let corner = (paper.1 - 10. - TITLE_MM.0, paper.2 - 10. - TITLE_MM.1);
    grid.cover((corner.0, corner.1, paper.1, paper.2));
    let edge = 10.5;
    for r in [
        (0., 0., paper.1, edge),
        (0., 0., edge, paper.2),
        (paper.1 - edge, 0., paper.1, paper.2),
        (0., paper.2 - edge, paper.1, paper.2),
    ] {
        grid.cover(r);
    }

    let signals: Vec<usize> = (1..c.nets.len())
        .filter(|&n| c.class(n) == Class::Signal && !c.pads[n].is_empty())
        .collect();
    let mut labels = std::mem::take(&mut all.labels);
    let mut name = |grid: &mut Grid, net: usize, must: bool| {
        for island in grid.islands(net, &ends) {
            if !labels
                .iter()
                .any(|l| l.net == net && island.contains(&l.at))
            {
                labels.extend(grid.name(net, &c.nets[net].name, &island, &ends, must));
            }
        }
    };
    let (named, wired): (Vec<_>, Vec<_>) = signals.into_iter().partition(|&n| c.named[n]);
    named.into_iter().for_each(|n| name(&mut grid, n, true));
    let length = |n: usize| {
        let at = || ends.iter().filter(|t| t.net == n).map(|t| t.at);
        let span = |v: &dyn Fn(P) -> i32| at().map(v).max().unwrap() - at().map(v).min().unwrap();
        span(&|p| p.0) + span(&|p| p.1)
    };
    let mut wired: Vec<_> = wired.into_iter().map(|n| (length(n), n)).collect();
    wired.sort();
    let mut failed = vec![];
    for &(_, n) in &wired {
        if !grid.route(n, &ends, MAX_ROUTE_COST) {
            failed.push(n);
        }
    }
    for &n in &failed {
        name(&mut grid, n, true);
    }
    for &(_, n) in wired.iter().filter(|v| !failed.contains(&v.1)) {
        name(&mut grid, n, false);
    }
    drop(name);
    let (wires, junctions) = grid.collect(&ends);
    let drawn = Schematic {
        title: b.name.clone(),
        comment: format!(
            "{} x {} mm, {} components, {} nets",
            b.w,
            b.h,
            b.parts.iter().filter(|p| !p.hole()).count(),
            b.nets.len() - 1
        ),
        paper,
        nets: c.nets,
        symbols: all.symbols,
        wires,
        junctions,
        no_connects,
        labels,
        texts: all.texts,
        frames: all.frames,
    };
    (drawn, failed)
}
