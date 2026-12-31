//! The one canonical schematic of a board. `kicad.rs` and `svg.rs` only draw it.
//! Connection points are whole steps of the 2.54 mm grid, so a wire cannot miss a pin. Y points down.
use crate::board::{rail_is_ground, Board};
use std::collections::HashSet;

mod place;
mod symbols;
#[cfg(test)]
mod tests;
mod wire;

pub use place::TITLE_MM;
pub use symbols::{display_value, Kind, PinType, Prim, Symbol};

pub const GRID: f64 = 2.54;
/// Grid steps.
pub type P = (i32, i32);
/// Millimetres.
pub type F = (f64, f64);
pub type Rect = (f64, f64, f64, f64);

pub fn mm(p: P) -> F {
    (p.0 as f64 * GRID, p.1 as f64 * GRID)
}
/// Counter-clockwise on the sheet, as KiCad turns symbols.
fn rotate(p: P, degrees: i32) -> P {
    match degrees {
        90 => (p.1, -p.0),
        180 => (-p.0, -p.1),
        270 => (-p.1, p.0),
        _ => p,
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Align {
    Start,
    Middle,
    End,
}
#[derive(Clone, Debug)]
pub struct Text {
    pub s: String,
    /// Vertically centred.
    pub at: F,
    pub size: f64,
    pub align: Align,
    pub bold: bool,
    /// Reads upwards.
    pub up: bool,
}
impl Text {
    pub fn new(s: &str, at: F, size: f64, align: Align) -> Self {
        Text {
            s: s.into(),
            at,
            size,
            align,
            bold: false,
            up: false,
        }
    }
    pub fn width(&self) -> f64 {
        text_width(&self.s, self.size)
    }
    pub fn rect(&self) -> Rect {
        let (w, h) = (self.width(), self.size * 0.55);
        let before = match self.align {
            Align::Start => 0.,
            Align::Middle => w / 2.,
            Align::End => w,
        };
        let (x, y) = self.at;
        if self.up {
            (x - h, y - w + before, x + h, y + before)
        } else {
            (x - before, y - h, x - before + w, y + h)
        }
    }
    fn shift(&mut self, d: P) {
        let d = mm(d);
        self.at = (self.at.0 + d.0, self.at.1 + d.1);
    }
}
/// Width of the KiCad stroke font, rounded up. A monospaced SVG font fits in it.
pub fn text_width(s: &str, size: f64) -> f64 {
    s.chars().count() as f64 * size * 0.9
}

#[derive(Clone, Debug)]
pub struct Label {
    pub net: usize,
    pub name: String,
    pub at: P,
    pub angle: i32,
}
impl Label {
    pub fn text(&self) -> Text {
        let (x, y) = mm(self.at);
        let (at, align) = match self.angle {
            90 => ((x - 1.0, y), Align::Start),
            180 => ((x, y - 1.0), Align::End),
            _ => ((x, y - 1.0), Align::Start),
        };
        let mut text = Text::new(&self.name, at, 1.27, align);
        text.up = self.angle == 90;
        text
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Class {
    Signal,
    Power,
    Ground,
}
#[derive(Clone, Debug)]
pub struct Net {
    pub name: String,
    pub class: Class,
}
impl Net {
    /// The name KiCad derives from the drawing: power symbols are global, labels belong to the root sheet.
    pub fn kicad_name(&self) -> String {
        if self.class == Class::Signal {
            format!("/{}", self.name)
        } else {
            self.name.clone()
        }
    }
}
pub struct Schematic {
    pub title: String,
    pub comment: String,
    /// KiCad paper name and size in millimetres.
    pub paper: (&'static str, f64, f64),
    pub nets: Vec<Net>,
    pub symbols: Vec<Symbol>,
    pub wires: Vec<(usize, P, P)>,
    pub junctions: Vec<P>,
    pub no_connects: Vec<P>,
    pub labels: Vec<Label>,
    /// Section headings and notes.
    pub texts: Vec<Text>,
    /// Dashed section outlines.
    pub frames: Vec<(P, P)>,
}

/// `Some(true)` for ground, `Some(false)` for a supply.
pub fn rail_name(label: &str) -> Option<bool> {
    let name: String = label
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect::<String>()
        .to_ascii_uppercase();
    if let Some(found) = rail_is_ground(&name) {
        return Some(found);
    }
    let body = name.strip_prefix('+').unwrap_or(&name);
    if name.starts_with("GND") && !name.contains("DET") && !name.contains("SENSE") {
        return Some(true);
    }
    let power = name.len() > body.len() && body.starts_with(|c: char| c.is_ascii_digit())
        || matches!(
            body,
            "VSERVO" | "V_MOTOR" | "V_SERVO" | "VDDA" | "VCCA" | "VLOGIC" | "VS"
        )
        || body.strip_prefix("PWR").is_some_and(|r| {
            r.is_empty() || matches!(r, "_IN" | "_OUT") || r.parse::<u8>().is_ok()
        });
    power.then_some(false)
}
/// "3.3V", "3V3" and "+3V3" are the same rail to a reader.
fn power_name(raw: &str) -> String {
    let name = clean(raw).to_ascii_uppercase();
    let body = name.strip_prefix('+').unwrap_or(&name);
    if let Some((whole, rest)) = body.split_once('V') {
        let (whole, fraction) = whole.split_once('.').unwrap_or((whole, rest));
        let digits = |s: &str| s.bytes().all(|b| b.is_ascii_digit());
        if !whole.is_empty() && digits(whole) && digits(fraction) && digits(rest) {
            return format!("+{whole}V{}", fraction.trim_end_matches('0'));
        }
    }
    name
}
fn clean(s: &str) -> String {
    s.trim()
        .trim_start_matches(['~', '/', '!'])
        .chars()
        .map(|c| {
            if c.is_whitespace() || "/{}~\"\\:".contains(c) {
                '_'
            } else {
                c
            }
        })
        .collect()
}
/// Names and classes shown on the drawing and written to the KiCad board. Index 0 is "no net".
pub fn nets(b: &Board) -> Vec<Net> {
    let mut found: Vec<Net> = (0..b.nets.len())
        .map(|_| Net {
            name: String::new(),
            class: Class::Signal,
        })
        .collect();
    let mut pads = vec![vec![]; b.nets.len()];
    for (i, p) in b.pads.iter().enumerate() {
        pads[p.net].push(i);
    }
    let auto: Vec<bool> = (0..b.nets.len())
        .map(|n| {
            pads[n]
                .iter()
                .any(|&i| b.nets[n] == format!("Net-{}", b.pads[i].id))
        })
        .collect();
    let mosfets = b.parts.iter().filter(|p| p.kind == "mosfet").count();
    let mut used = HashSet::new();
    // Names the board gave go first, so that only derived names get a suffix.
    let order = (1..b.nets.len())
        .filter(|&n| !auto[n])
        .chain((1..b.nets.len()).filter(|&n| auto[n]));
    for n in order {
        let label = |through: bool| {
            pads[n]
                .iter()
                .map(|&i| &b.pads[i])
                .filter(move |p| (p.drill > 0.) == through)
                .map(|p| p.label.as_str())
        };
        // A pad label of a chip does not turn a net that was named as a signal into a rail.
        let rails: Vec<&str> = (!auto[n])
            .then_some(b.nets[n].as_str())
            .into_iter()
            .chain(label(true))
            .chain(label(false).filter(|_| auto[n]))
            .collect();
        let rail = rails.iter().find_map(|s| rail_name(s).map(|g| (*s, g)));
        let (name, class) = match rail {
            Some((s, true)) => (clean(s).to_ascii_uppercase(), Class::Ground),
            Some((s, false)) => (power_name(s), Class::Power),
            None if !auto[n] => (clean(&b.nets[n]), Class::Signal),
            None => {
                let given = pads[n].iter().map(|&i| &b.pads[i]).find(|p| {
                    p.label != p.alias && p.label.len() > 1 && p.label.parse::<u32>().is_err()
                });
                let role = |alias: &str| {
                    pads[n]
                        .iter()
                        .map(|&i| &b.pads[i])
                        .find(|p| p.alias == alias)
                };
                let part = |p: &crate::board::Pad| b.parts[p.owner].name.clone();
                let own = |p: &crate::board::Pad, s: &str| {
                    if mosfets == 1 {
                        s.to_string()
                    } else {
                        format!("{}_{s}", part(p))
                    }
                };
                let name = if let Some(p) = given {
                    clean(&p.label)
                } else if let Some(p) = role("gate") {
                    own(p, "GATE")
                } else if let Some(p) = role("drain") {
                    own(p, "DRAIN")
                } else if let Some(p) = role("anode") {
                    format!("{}_A", part(p))
                } else if let Some(p) = role("cathode") {
                    format!("{}_K", part(p))
                } else {
                    let p = &b.pads[pads[n][0]];
                    format!("{}_{}", part(p), p.num)
                };
                (name, Class::Signal)
            }
        };
        let mut unique = name.clone();
        let mut i = 2;
        while !used.insert(unique.to_ascii_uppercase()) {
            unique = format!("{name}_{i}");
            i += 1;
        }
        found[n] = Net {
            name: unique,
            class,
        };
    }
    found
}

/// Union of pins, wires, junctions and names by the rules KiCad uses: the pads on each named net.
/// Wires that cross without a junction are not joined.
fn connectivity(s: &Schematic) -> Vec<(String, Vec<usize>)> {
    let mut parent: Vec<usize> = (0..s.wires.len()).collect();
    fn root(parent: &mut Vec<usize>, i: usize) -> usize {
        if parent[i] != i {
            parent[i] = root(parent, parent[i]);
        }
        parent[i]
    }
    let on = |w: &(usize, P, P), p: P| {
        let (_, a, b) = *w;
        p.0 >= a.0.min(b.0) && p.0 <= a.0.max(b.0) && p.1 >= a.1.min(b.1) && p.1 <= a.1.max(b.1)
    };
    // Points that join every wire they touch, and what they carry.
    let mut points: Vec<(P, Option<usize>, Option<String>)> = vec![];
    points.extend(s.junctions.iter().map(|p| (*p, None, None)));
    points.extend(s.labels.iter().map(|l| (l.at, None, Some(l.name.clone()))));
    for symbol in &s.symbols {
        for pin in &symbol.pins {
            let rail =
                matches!(symbol.kind, Kind::Power | Kind::Ground).then(|| symbol.value.clone());
            points.push((symbol.pin_at(pin), pin.pad, rail));
        }
    }
    for (_, a, b) in &s.wires {
        points.push((*a, None, None));
        points.push((*b, None, None));
    }
    parent.extend(s.wires.len()..s.wires.len() + points.len());
    let mut names: std::collections::HashMap<String, usize> = Default::default();
    let mut places: std::collections::HashMap<P, usize> = Default::default();
    for (i, (p, _, name)) in points.iter().enumerate() {
        let me = s.wires.len() + i;
        let mut join = |other: usize| {
            let (a, b) = (root(&mut parent, me), root(&mut parent, other));
            parent[a] = b;
        };
        join(*places.entry(*p).or_insert(me));
        if let Some(name) = name {
            join(*names.entry(name.clone()).or_insert(me));
        }
        for (w, wire) in s.wires.iter().enumerate() {
            if on(wire, *p) {
                join(w);
            }
        }
    }
    let mut groups: std::collections::BTreeMap<usize, (String, Vec<usize>)> = Default::default();
    for (i, (_, pad, name)) in points.iter().enumerate() {
        let g = groups
            .entry(root(&mut parent, s.wires.len() + i))
            .or_default();
        if let Some(name) = name {
            if !g.0.split(' ').any(|n| n == name) {
                g.0 = format!("{} {name}", g.0).trim().into();
            }
        }
        g.1.extend(pad);
    }
    groups.into_values().filter(|g| !g.1.is_empty()).collect()
}
/// The drawing joins exactly the pads that the board joins, and names no net twice.
fn matches_board(b: &Board, s: &Schematic) -> bool {
    let mut seen = 0;
    let ok = connectivity(s).into_iter().all(|(name, pads)| {
        let net = b.pads[pads[0]].net;
        seen += pads.len();
        let expected = if net == 0 {
            1
        } else {
            b.pads.iter().filter(|p| p.net == net).count()
        };
        pads.len() == expected
            && pads.iter().all(|&i| b.pads[i].net == net)
            && (name.is_empty() || name == s.nets[net].name)
    });
    ok && seen == b.pads.iter().filter(|p| !p.hole()).count()
}
pub fn build(b: &Board) -> Schematic {
    let drawn = place::build(b, false);
    if matches_board(b, &drawn) {
        return drawn;
    }
    // A plain drawing with a name on every pin beats a pretty one that shows the wrong circuit.
    place::build(b, true)
}
