//! Symbol geometry shared by the KiCad and SVG writers: local millimetres, Y down.
use super::{rotate, Align, Class, Net, Rect, Text, F, GRID, P};
use crate::board::{Board, Part};

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Kind {
    Resistor,
    Capacitor,
    Inductor,
    Diode,
    Led,
    Mosfet,
    Switch,
    Header,
    Ic,
    Power,
    Ground,
    Flag,
}
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum PinType {
    Passive,
    Input,
    Output,
    Bidirectional,
    PowerIn,
    PowerOut,
}
#[derive(Clone, Debug, PartialEq)]
pub struct Pin {
    pub number: String,
    pub name: String,
    /// Connection point in grid units, before rotation.
    pub at: P,
    /// Unit vector pointing away from the body, before rotation.
    pub out: P,
    pub length: f64,
    pub ty: PinType,
    pub pad: Option<usize>,
}
#[derive(Clone, Debug, PartialEq)]
pub enum Prim {
    Line(Vec<F>),
    /// Closed outline, filled with the outline colour.
    Solid(Vec<F>),
    Body(F, F),
    Circle(F, f64),
    /// Half circle through start, middle and end.
    Arc(F, F, F),
}
#[derive(Clone, Debug)]
pub struct Symbol {
    pub lib: String,
    pub kind: Kind,
    pub reference: String,
    pub value: String,
    pub footprint: String,
    pub part: Option<usize>,
    /// Rail of a power, ground or flag symbol.
    pub net: usize,
    pub dnp: bool,
    pub at: P,
    /// Counter-clockwise degrees, a multiple of 90, as in KiCad.
    pub rot: i32,
    pub pins: Vec<Pin>,
    pub graphics: Vec<Prim>,
    pub body: Rect,
    pub reference_text: Option<Text>,
    pub value_text: Option<Text>,
    pub pin_text: bool,
}
impl Symbol {
    pub fn pin_at(&self, p: &Pin) -> P {
        let r = rotate(p.at, self.rot);
        (self.at.0 + r.0, self.at.1 + r.1)
    }
    pub fn pin_out(&self, p: &Pin) -> P {
        rotate(p.out, self.rot)
    }
    pub fn point(&self, v: F) -> F {
        let (x, y) = match self.rot {
            90 => (v.1, -v.0),
            180 => (-v.0, -v.1),
            270 => (-v.1, v.0),
            _ => v,
        };
        (self.at.0 as f64 * GRID + x, self.at.1 as f64 * GRID + y)
    }
    pub fn body_rect(&self) -> Rect {
        let (a, b) = (
            self.point((self.body.0, self.body.1)),
            self.point((self.body.2, self.body.3)),
        );
        (a.0.min(b.0), a.1.min(b.1), a.0.max(b.0), a.1.max(b.1))
    }
    pub fn texts(&self) -> impl Iterator<Item = &Text> {
        self.reference_text.iter().chain(self.value_text.iter())
    }
    pub fn shift(&mut self, d: P) {
        self.at = (self.at.0 + d.0, self.at.1 + d.1);
        for t in self.reference_text.iter_mut().chain(&mut self.value_text) {
            t.shift(d);
        }
    }
    pub fn pin_of(&self, pad: usize) -> &Pin {
        self.pins.iter().find(|p| p.pad == Some(pad)).unwrap()
    }
    /// Turn and move the symbol so that `pad` faces `out` and connects at `target`.
    pub fn attach(&mut self, pad: usize, target: P, out: P) {
        let pin = self.pin_of(pad).clone();
        self.rot = [0, 90, 180, 270]
            .into_iter()
            .find(|r| rotate(pin.out, *r) == out)
            .unwrap();
        let r = rotate(pin.at, self.rot);
        self.at = (target.0 - r.0, target.1 - r.1);
    }
    /// Reference and value beside a vertical part.
    pub fn text_beside(&mut self) {
        let r = self.body_rect();
        let y = (r.1 + r.3) / 2.;
        self.set_text((r.2 + 0.7, y - 1.05), (r.2 + 0.7, y + 1.05), Align::Start);
    }
    /// Reference above and value below a horizontal part.
    pub fn text_around(&mut self) {
        let r = self.body_rect();
        let x = (r.0 + r.2) / 2.;
        self.set_text((x, r.1 - 1.15), (x, r.3 + 1.15), Align::Middle);
    }
    pub fn set_text(&mut self, reference: F, value: F, align: Align) {
        self.reference_text = Some(Text::new(&self.reference, reference, 1.27, align));
        self.value_text = Some(Text::new(&self.value, value, 1.27, align));
    }
}

fn upper(s: &str) -> String {
    s.trim().to_ascii_uppercase()
}
fn designator(name: &str, prefix: &str) -> bool {
    name.to_ascii_uppercase()
        .strip_prefix(prefix)
        .is_some_and(|r| r.starts_with(|c: char| c.is_ascii_digit() || c == '_'))
}
pub fn classify(b: &Board, part: &Part) -> Kind {
    let n = part.pads.len();
    let kind = part.kind.to_ascii_lowercase();
    let is = |words: &[&str]| words.iter().any(|w| kind.contains(w));
    if is(&["header", "connector", "terminal", "jack", "testpoint"]) || kind == "socket" {
        return Kind::Header;
    }
    if is(&["mosfet"]) && n == 3 && mosfet_pads(b, part).is_some() {
        return Kind::Mosfet;
    }
    if is(&["switch", "button", "tact"]) && matches!(n, 2 | 4) {
        return Kind::Switch;
    }
    if n != 2 {
        return Kind::Ic;
    }
    if is(&["resistor"]) || designator(&part.name, "R") {
        Kind::Resistor
    } else if is(&["capacitor"]) || designator(&part.name, "C") {
        Kind::Capacitor
    } else if is(&["inductor", "ferrite", "coil"]) || designator(&part.name, "L") {
        Kind::Inductor
    } else if kind == "led" {
        Kind::Led
    } else if is(&["diode", "schottky", "zener", "tvs"]) {
        Kind::Diode
    } else {
        Kind::Ic
    }
}
/// Pad indices of gate, drain and source.
fn mosfet_pads(b: &Board, part: &Part) -> Option<[usize; 3]> {
    let find = |by_label: bool, names: [&str; 2]| {
        part.pads.clone().find(|&i| {
            let p = &b.pads[i];
            names.contains(&upper(if by_label { &p.label } else { &p.alias }).as_str())
        })
    };
    // Labels come from the author of the board; aliases only describe the default footprint.
    [true, false].into_iter().find_map(|by| {
        Some([
            find(by, ["G", "GATE"])?,
            find(by, ["D", "DRAIN"])?,
            find(by, ["S", "SOURCE"])?,
        ])
    })
}
/// Pad indices of cathode and anode. Pad 1 is the cathode unless the labels say otherwise.
fn diode_pads(b: &Board, part: &Part) -> (usize, usize) {
    let (one, two) = (part.pads.start, part.pads.start + 1);
    for alias in [false, true] {
        let side = |i: usize| {
            let p = &b.pads[i];
            match upper(if alias { &p.alias } else { &p.label }).as_str() {
                "K" | "C" | "CATHODE" | "-" => Some(false),
                "A" | "ANODE" | "+" => Some(true),
                _ => None,
            }
        };
        match (side(one), side(two)) {
            (Some(true), Some(false)) | (Some(true), None) | (None, Some(false)) => {
                return (two, one)
            }
            (Some(false), _) | (None, Some(true)) => return (one, two),
            _ => {}
        }
    }
    (one, two)
}
pub fn display_value(part: &Part) -> String {
    if part.value != part.kind {
        return part.value.clone();
    }
    match part.kind.as_str() {
        "pinheader" => format!("Conn_01x{:02}", part.pads.len()),
        "led" => "LED".into(),
        "diode" => "D".into(),
        "switch" | "button" => "SW_Push".into(),
        "mosfet" if part.p_channel => "PMOS".into(),
        "mosfet" => "NMOS".into(),
        _ => part.value.clone(),
    }
}

fn flip(points: &[F]) -> Vec<F> {
    points.iter().map(|p| (p.0, -p.1)).collect()
}
fn bounds(graphics: &[Prim]) -> Rect {
    let mut r = (0f64, 0f64, 0f64, 0f64);
    let mut add = |p: F, m: f64| {
        r = (
            r.0.min(p.0 - m),
            r.1.min(p.1 - m),
            r.2.max(p.0 + m),
            r.3.max(p.1 + m),
        )
    };
    for g in graphics {
        match g {
            Prim::Line(v) | Prim::Solid(v) => v.iter().for_each(|p| add(*p, 0.)),
            Prim::Body(a, b) => {
                add(*a, 0.);
                add(*b, 0.)
            }
            Prim::Circle(c, radius) => add(*c, *radius),
            Prim::Arc(a, m, b) => [a, m, b].into_iter().for_each(|p| add(*p, 0.)),
        }
    }
    r
}
fn pin(b: &Board, pad: usize, name: &str, at: P, out: P, length: f64) -> Pin {
    Pin {
        number: b.pads[pad].num.to_string(),
        name: name.into(),
        at,
        out,
        length,
        ty: PinType::Passive,
        pad: Some(pad),
    }
}
pub fn blank(b: &Board, index: usize, kind: Kind) -> Symbol {
    let part = &b.parts[index];
    Symbol {
        lib: format!("T3:{}", part.name),
        kind,
        reference: part.name.clone(),
        value: display_value(part),
        footprint: format!("T3:{}", part.footprint),
        part: Some(index),
        net: 0,
        dnp: part.dnp,
        at: (0, 0),
        rot: 0,
        pins: vec![],
        graphics: vec![],
        body: (0., 0., 0., 0.),
        reference_text: None,
        value_text: None,
        pin_text: false,
    }
}
/// Everything except headers and ICs, whose size depends on their pins.
pub fn standard(b: &Board, index: usize, kind: Kind) -> Symbol {
    use Prim::*;
    let part = &b.parts[index];
    let mut s = blank(b, index, kind);
    let (one, two) = (part.pads.start, part.pads.end - 1);
    let number = |i: usize| b.pads[i].num;
    let vertical = |s: &mut Symbol, length: f64| {
        s.pins = vec![
            pin(b, one, "", (0, -2), (0, -1), length),
            pin(b, two, "", (0, 2), (0, 1), length),
        ]
    };
    let default = number(one) == 1 && number(two) == 2;
    let name = |library: &str, symbol: &str, default: bool, variant: String| {
        if default {
            format!("{library}:{symbol}")
        } else {
            format!("T3:{symbol}_{variant}")
        }
    };
    let numbers = format!("{}_{}", number(one), number(two));
    match kind {
        Kind::Resistor => {
            s.lib = name("Device", "R", default, numbers);
            vertical(&mut s, 2.54);
            s.graphics = vec![Body((-1.016, -2.54), (1.016, 2.54))];
        }
        Kind::Capacitor => {
            s.lib = name("Device", "C", default, numbers);
            vertical(&mut s, 4.445);
            s.graphics = vec![
                Line(vec![(-2.032, -0.635), (2.032, -0.635)]),
                Line(vec![(-2.032, 0.635), (2.032, 0.635)]),
            ];
        }
        Kind::Inductor => {
            s.lib = name("Device", "L", default, numbers);
            vertical(&mut s, 2.54);
            s.graphics = (0..4)
                .map(|i| {
                    let y = -2.54 + 1.27 * i as f64;
                    Arc((0., y), (0.635, y + 0.635), (0., y + 1.27))
                })
                .collect();
        }
        Kind::Diode | Kind::Led => {
            let (k, a) = diode_pads(b, part);
            let symbol = if kind == Kind::Led { "LED" } else { "D" };
            s.lib = name(
                "Device",
                symbol,
                number(k) == 1 && number(a) == 2,
                format!("K{}_A{}", number(k), number(a)),
            );
            s.pins = vec![
                pin(b, k, "K", (-2, 0), (-1, 0), 3.81),
                pin(b, a, "A", (2, 0), (1, 0), 3.81),
            ];
            s.graphics = vec![
                Line(vec![(-1.27, -1.27), (-1.27, 1.27)]),
                Line(vec![(1.27, 0.), (-1.27, 0.)]),
                Line(vec![
                    (1.27, -1.27),
                    (1.27, 1.27),
                    (-1.27, 0.),
                    (1.27, -1.27),
                ]),
            ];
            if kind == Kind::Led {
                for x in [0., 1.27] {
                    let tip = (x - 1.5, -3.3);
                    s.graphics.push(Line(vec![(x, -1.8), tip]));
                    s.graphics
                        .push(Line(vec![(tip.0 + 0.8, tip.1), tip, (tip.0, tip.1 + 0.8)]));
                }
            }
        }
        Kind::Mosfet => {
            let [g, d, src] = mosfet_pads(b, part).unwrap();
            let mut order = [(number(g), 'G'), (number(d), 'D'), (number(src), 'S')];
            order.sort();
            let suffix: String = order.iter().map(|v| v.1).collect();
            let channel = if part.p_channel { "PMOS" } else { "NMOS" };
            s.lib = if order.map(|v| v.0) == [1, 2, 3] {
                format!("Device:Q_{channel}_{suffix}")
            } else {
                format!(
                    "T3:Q_{channel}_G{}_D{}_S{}",
                    number(g),
                    number(d),
                    number(src)
                )
            };
            s.pins = vec![
                pin(b, g, "G", (-2, 0), (-1, 0), 2.54),
                pin(b, d, "D", (1, -2), (0, -1), 2.54),
                pin(b, src, "S", (1, 2), (0, 1), 2.54),
            ];
            s.graphics = vec![
                Line(vec![(-2.54, 0.), (0.254, 0.)]),
                Line(vec![(0.254, -1.905), (0.254, 1.905)]),
                Line(vec![(0.762, -2.286), (0.762, -1.27)]),
                Line(vec![(0.762, -0.508), (0.762, 0.508)]),
                Line(vec![(0.762, 1.27), (0.762, 2.286)]),
                Line(vec![(2.54, -2.54), (2.54, -1.778)]),
                Line(vec![(2.54, 2.54), (2.54, 0.), (0.762, 0.)]),
                Line(vec![
                    (0.762, 1.778),
                    (3.302, 1.778),
                    (3.302, -1.778),
                    (0.762, -1.778),
                ]),
                Circle((1.651, 0.), 2.794),
            ];
            let arrow = [(1.016, 0.), (2.032, 0.381), (2.032, -0.381)];
            let bar = [
                (2.794, 0.508),
                (2.921, 0.381),
                (3.683, 0.381),
                (3.81, 0.254),
            ];
            let diode = [
                (3.302, 0.381),
                (2.921, -0.254),
                (3.683, -0.254),
                (3.302, 0.381),
            ];
            if part.p_channel {
                s.graphics
                    .push(Solid(vec![(2.286, 0.), (1.27, 0.381), (1.27, -0.381)]));
                s.graphics.push(Line(bar.to_vec()));
                s.graphics.push(Line(diode.to_vec()));
            } else {
                s.graphics.push(Solid(arrow.to_vec()));
                s.graphics.push(Line(flip(&bar)));
                s.graphics.push(Line(flip(&diode)));
            }
        }
        Kind::Switch => {
            s.graphics = vec![
                Circle((-2.032, 0.), 0.508),
                Circle((2.032, 0.), 0.508),
                Line(vec![(-2.54, -1.27), (2.54, -1.27)]),
                Line(vec![(0., -1.27), (0., -3.048)]),
            ];
            if part.pads.len() == 2 {
                s.lib = name("Switch", "SW_Push", default, numbers);
                s.pins = vec![
                    pin(b, one, "1", (-2, 0), (-1, 0), 2.54),
                    pin(b, two, "2", (2, 0), (1, 0), 2.54),
                ];
            } else {
                // Pads that share a net are the same contact. Otherwise assume 1-2 and 3-4.
                let pads: Vec<_> = part.pads.clone().collect();
                let net = b.pads[pads[0]].net;
                let mut left: Vec<_> = pads
                    .iter()
                    .copied()
                    .filter(|&i| net != 0 && b.pads[i].net == net)
                    .collect();
                if left.len() != 2 {
                    left = pads[..2].to_vec();
                }
                let right = pads.iter().copied().filter(|i| !left.contains(i));
                for (x, side) in [(-1, left.clone()), (1, right.collect())] {
                    for (y, i) in side.into_iter().enumerate() {
                        s.pins.push(pin(b, i, "", (2 * x, y as i32), (x, 0), 3.048));
                    }
                    let x = x as f64 * 2.032;
                    s.graphics.push(Line(vec![(x, 0.508), (x, 2.54)]));
                }
            }
        }
        _ => unreachable!(),
    }
    s.body = bounds(&s.graphics);
    s
}

const POWER_LIBRARY: [&str; 16] = [
    "+1V8", "+2V5", "+3V3", "+5V", "+9V", "+12V", "+15V", "+24V", "VBUS", "VCC", "VDD", "VAA",
    "GND", "GNDA", "GNDD", "GNDPWR",
];
/// Power or ground symbol whose glyph points towards `dir`.
pub fn rail(nets: &[Net], net: usize, at: P, dir: P) -> Symbol {
    let index = net;
    let net = &nets[index];
    let ground = net.class == Class::Ground;
    let lib = if POWER_LIBRARY.contains(&net.name.as_str()) {
        format!("power:{}", net.name)
    } else {
        format!("T3:PWR_{}", net.name)
    };
    let graphics = if ground {
        let bar = |y: f64, w: f64| Prim::Line(vec![(-w, y), (w, y)]);
        vec![
            Prim::Line(vec![(0., 0.), (0., 1.27)]),
            bar(1.27, 1.016),
            bar(1.778, 0.61),
            bar(2.286, 0.203),
        ]
    } else {
        vec![
            Prim::Line(vec![(0., 0.), (0., -2.54)]),
            Prim::Line(vec![(-0.762, -1.27), (0., -2.54), (0.762, -1.27)]),
        ]
    };
    let kind = if ground { Kind::Ground } else { Kind::Power };
    marker(
        lib,
        kind,
        &net.name,
        PinType::PowerIn,
        graphics,
        (index, at, dir),
    )
}
/// Tells the electrical rules check that a connector drives this rail.
pub fn flag(net: usize, at: P, dir: P) -> Symbol {
    let graphics = vec![Prim::Line(vec![
        (0., 0.),
        (0., -1.27),
        (-1.016, -1.905),
        (0., -2.54),
        (1.016, -1.905),
        (0., -1.27),
    ])];
    let lib = "power:PWR_FLAG".into();
    marker(
        lib,
        Kind::Flag,
        "PWR_FLAG",
        PinType::PowerOut,
        graphics,
        (net, at, dir),
    )
}
fn marker(
    lib: String,
    kind: Kind,
    name: &str,
    ty: PinType,
    graphics: Vec<Prim>,
    (net, at, dir): (usize, P, P),
) -> Symbol {
    let base = if kind == Kind::Ground {
        (0, 1)
    } else {
        (0, -1)
    };
    let rot = [0, 90, 180, 270]
        .into_iter()
        .find(|r| rotate(base, *r) == dir)
        .unwrap();
    let size = if kind == Kind::Flag { 1.0 } else { 1.27 };
    let mut value = Text::new(name, (0., 0.), size, Align::Middle);
    let far = if dir.0 == 0 {
        3.75
    } else {
        3.1 + value.width() / 2.
    };
    value.at = (
        at.0 as f64 * GRID + dir.0 as f64 * far,
        at.1 as f64 * GRID + dir.1 as f64 * far,
    );
    Symbol {
        lib,
        kind,
        reference: String::new(),
        value: name.into(),
        footprint: String::new(),
        part: None,
        net,
        dnp: false,
        at,
        rot,
        pins: vec![Pin {
            number: "1".into(),
            name: name.into(),
            at: (0, 0),
            out: (0, -base.1),
            length: 0.,
            ty,
            pad: None,
        }],
        body: bounds(&graphics),
        graphics,
        reference_text: None,
        value_text: Some(value),
        pin_text: false,
    }
}
