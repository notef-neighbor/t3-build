//! Coordinates are millimetres from the lower left. KiCad and SVG invert Y at export.
use crate::json::{Json, Result};
use std::collections::{HashMap, HashSet};
pub type XY = (f64, f64);
pub const WIDTH: f64 = 0.25;
pub const CLEAR: f64 = 0.2;
pub const VIA: f64 = 0.65;
pub const DRILL: f64 = 0.3;
pub fn transform(origin: XY, local: XY, angle: f64) -> XY {
    let (s, c) = angle.to_radians().sin_cos();
    (
        origin.0 + local.0 * c - local.1 * s,
        origin.1 + local.0 * s + local.1 * c,
    )
}
pub struct Pad {
    pub id: String,
    pub num: usize,
    pub label: String,
    pub at: XY,
    pub local: XY,
    pub size: XY,
    pub angle: f64,
    pub drill: f64,
    pub net: usize,
}
impl Pad {
    pub fn hole(&self) -> bool {
        self.num == 0
    }
    // Transform into the rectangle's local frame and clamp to its edges.
    fn point_distance(&self, point: XY) -> f64 {
        let (x, y) = transform(
            (0., 0.),
            (point.0 - self.at.0, point.1 - self.at.1),
            -self.angle,
        );
        (x.abs() - self.size.0 / 2.)
            .max(0.)
            .hypot((y.abs() - self.size.1 / 2.).max(0.))
    }
    fn corners(&self) -> [XY; 4] {
        let (x, y) = (self.size.0 / 2., self.size.1 / 2.);
        [(-x, -y), (x, -y), (x, y), (-x, y)].map(|v| transform(self.at, v, self.angle))
    }
    fn separates(&self, other: &Self) -> bool {
        let (x, y) = transform(
            (0., 0.),
            (other.at.0 - self.at.0, other.at.1 - self.at.1),
            -self.angle,
        );
        let (s, c) = (other.angle - self.angle).to_radians().sin_cos();
        2. * x.abs() > self.size.0 + c.abs() * other.size.0 + s.abs() * other.size.1
            || 2. * y.abs() > self.size.1 + s.abs() * other.size.0 + c.abs() * other.size.1
    }
    fn clearance(&self, other: &Self) -> f64 {
        match (self.drill > 0., other.drill > 0.) {
            (true, true) => {
                (self.at.0 - other.at.0).hypot(self.at.1 - other.at.1)
                    - (self.size.0 + other.size.0) / 2.
            }
            (true, false) => other.point_distance(self.at) - self.size.0 / 2.,
            (false, true) => self.point_distance(other.at) - other.size.0 / 2.,
            // Crossing edges can intersect without either rectangle containing a corner.
            _ if !self.separates(other) && !other.separates(self) => 0.,
            _ => self
                .corners()
                .into_iter()
                .map(|v| other.point_distance(v))
                .chain(other.corners().into_iter().map(|v| self.point_distance(v)))
                .fold(f64::INFINITY, f64::min),
        }
    }
    pub fn radius(&self) -> XY {
        let (s, c) = self.angle.to_radians().sin_cos();
        let (w, h) = self.size;
        if self.drill > 0. {
            (w / 2., h / 2.)
        } else {
            (
                (w * c.abs() + h * s.abs()) / 2.,
                (w * s.abs() + h * c.abs()) / 2.,
            )
        }
    }
}
enum Rail {
    Ground,
    Supply(Option<f64>),
}
fn rail(label: &str) -> Option<Rail> {
    let upper = label.trim().to_ascii_uppercase();
    match upper.strip_prefix('+').unwrap_or(&upper) {
        "GND" | "AGND" | "DGND" | "PGND" | "VSS" | "0V" => Some(Rail::Ground),
        "VCC" | "VDD" | "VIN" | "VBUS" | "VBAT" => Some(Rail::Supply(None)),
        name => {
            let (whole, fraction) = name.split_once('V')?;
            if whole.is_empty()
                || !whole
                    .bytes()
                    .chain(fraction.bytes())
                    .all(|b| b.is_ascii_digit() || b == b'.')
                || (!fraction.is_empty() && (whole.contains('.') || fraction.contains('.')))
            {
                return None;
            }
            let value = name
                .strip_suffix('V')
                .unwrap_or(name)
                .replace('V', ".")
                .parse::<f64>()
                .ok()?;
            (value > 0. && value.is_finite()).then_some(Rail::Supply(Some(value)))
        }
    }
}

pub struct Part {
    pub name: String,
    pub kind: String,
    pub value: String,
    pub lcsc: String,
    pub footprint: String,
    pub at: XY,
    pub rot: f64,
    pub pads: std::ops::Range<usize>,
}
impl Part {
    pub fn hole(&self) -> bool {
        self.kind == "hole"
    }
}
#[derive(Clone, Copy, PartialEq)]
pub struct Point {
    pub at: XY,
    pub back: bool,
}
pub struct Trace {
    pub a: usize,
    pub b: usize,
    pub route: Vec<Point>,
}
pub struct Board {
    pub name: String,
    pub w: f64,
    pub h: f64,
    pub parts: Vec<Part>,
    pub pads: Vec<Pad>,
    pub nets: Vec<String>,
    pub traces: Vec<Trace>,
    pub vias: Vec<(XY, usize)>,
    pub warnings: Vec<String>,
    pub silk: Vec<(String, XY)>,
}
fn valid_id(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= 96
        && name
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"_-".contains(&b))
}
fn header_pins(code: &str) -> Option<usize> {
    match code {
        "C124375" | "C492401" => Some(2),
        "C124378" => Some(4),
        "C124381" => Some(8),
        "C2337" => Some(40),
        _ => None,
    }
}
impl Board {
    pub fn read(spec: Json) -> Result<Self> {
        let name = spec.string("name", "board")?;
        let (w, h) = (spec.number("widthMm", 48.)?, spec.number("heightMm", 32.)?);
        if !valid_id(&name) || !(2.0..=500.).contains(&w) || !(2.0..=500.).contains(&h) {
            return Err("invalid board name or size (2..500 mm)".into());
        }
        let mut board = Board {
            name,
            w,
            h,
            parts: vec![],
            pads: vec![],
            nets: vec![String::new()],
            traces: vec![],
            vias: vec![],
            warnings: vec![],
            silk: vec![],
        };
        let mut names = HashSet::new();
        let mut headers = HashMap::new();
        for c in spec.array("components")? {
            board.add(c)?;
            let p = board.parts.last().unwrap();
            if !names.insert(p.name.clone()) {
                return Err(format!("duplicate designator {}", p.name));
            }
            if p.kind == "pinheader" {
                let count = p.pads.len();
                let expected = *headers
                    .entry(p.lcsc.clone())
                    .or_insert(header_pins(&p.lcsc).unwrap_or(count));
                if count != expected {
                    board.warnings.push(format!(
                        "{}: pinCount {count} conflicts with {} ({expected} pins)",
                        p.name, p.lcsc
                    ))
                }
            }
            if board.pads.len() > 4096 {
                return Err("too many pads".into());
            }
        }
        if board.parts.is_empty() {
            return Err("empty board".into());
        }
        board.connect(spec.array("traces")?)?;
        board.check_pads();
        Ok(board)
    }
    fn add(&mut self, c: &Json) -> Result<()> {
        let name = c.string("name", "")?;
        if !valid_id(&name) {
            return Err("invalid designator".into());
        }
        let kind = c.string("type", "")?;
        let at = (
            self.w / 2. + c.number("pcbX", 0.)?,
            self.h / 2. + c.number("pcbY", 0.)?,
        );
        if at.0.abs() > 1000. || at.1.abs() > 1000. {
            return Err(format!("{name}: invalid position"));
        }
        let rot = c.number("pcbRotation", 0.)?.rem_euclid(360.);
        let lcsc = c.string("lcsc", "")?;
        if kind != "hole"
            && !(lcsc.starts_with('C')
                && lcsc.len() > 1
                && lcsc[1..].bytes().all(|b| b.is_ascii_digit()))
        {
            self.warnings
                .push(format!("{name}: missing or invalid LCSC number"));
        }
        let value = match c.get("value") {
            Some(Json::Number(n)) => n.to_string(),
            _ => c.string(
                "value",
                match kind.as_str() {
                    "resistor" => "1k",
                    "capacitor" => "100nF",
                    _ => &kind,
                },
            )?,
        };
        let labels = c.array("pinLabels")?;
        let start = self.pads.len();
        let mut pad = |local: XY, size: XY, drill: f64, alias: &str| -> Result<()> {
            let i = self.pads.len() - start;
            let num = if kind == "hole" { 0 } else { i + 1 };
            let label = match labels.get(i) {
                Some(j) => j.text()?.to_string(),
                None => alias.to_string(),
            };
            if label.chars().chain(value.chars()).any(char::is_control) {
                return Err(format!("{name}: invalid control character"));
            }
            self.pads.push(Pad {
                id: format!("{name}.{num}"),
                num,
                label,
                at: transform(at, local, rot),
                local,
                size,
                angle: rot,
                drill,
                net: 0,
            });
            Ok(())
        };
        let mut footprint = c
            .string(
                "footprint",
                match kind.as_str() {
                    "mosfet" => "sot23",
                    "diode" => "sod123",
                    _ => "0603",
                },
            )?
            .to_ascii_lowercase()
            .replace('-', "");
        match kind.as_str() {
            "hole" => {
                let d = c.number("diameter", 3.2)?;
                if !(0.1..=100.).contains(&d) {
                    return Err(format!("{name}: invalid diameter"));
                }
                pad((0., 0.), (d, d), d, "")?;
                footprint = format!("MountingHole_{d}mm");
            }
            "pinheader" => {
                let count = c.number("pinCount", 4.)?;
                if !(1.0..=128.).contains(&count)
                    || count.fract() != 0.
                    || c.number("pitch", 2.54)? != 2.54
                {
                    return Err(format!("{name}: expected 1..128 pins at 2.54 mm pitch"));
                }
                for i in 0..count as usize {
                    pad(
                        ((i as f64 - (count - 1.) / 2.) * 2.54, 0.),
                        (1.7, 1.7),
                        1.,
                        "",
                    )?;
                }
                footprint = format!("PinHeader_1x{count:02}_P2.54mm_Vertical");
            }
            "mosfet" if footprint == "sot23" => {
                for (x, y, pin) in [
                    (-1., 0.95, "gate"),
                    (-1., -0.95, "source"),
                    (1., 0., "drain"),
                ] {
                    pad((x, y), (1.475, 0.6), 0., pin)?;
                }
            }
            "resistor" | "capacitor" | "diode" | "led" => {
                let (dx, size) = match footprint.as_str() {
                    "0603" => (0.825, (0.8, 0.95)),
                    "0805" => (1., (1., 1.45)),
                    "sod123" => (1.65, (0.9, 1.2)),
                    _ => return Err(format!("{name}: unsupported footprint {footprint}")),
                };
                let polarized = matches!(kind.as_str(), "led" | "diode");
                pad((-dx, 0.), size, 0., if polarized { "cathode" } else { "" })?;
                pad((dx, 0.), size, 0., if polarized { "anode" } else { "" })?;
            }
            _ => {
                return Err(format!(
                    "{name}: unsupported component or footprint: {kind}/{footprint}"
                ))
            }
        }
        let pads = start..self.pads.len();
        if !labels.is_empty() && labels.len() != pads.len() {
            self.warnings
                .push(format!("{name}: pinLabels / pinCount mismatch"))
        }
        self.parts.push(Part {
            name,
            kind,
            value,
            footprint,
            lcsc,
            at,
            rot,
            pads,
        });
        Ok(())
    }
    fn endpoint(&self, selector: &str) -> Option<usize> {
        let (name, pin) = selector.split_once('>')?;
        let part = self
            .parts
            .iter()
            .find(|c| c.name == name.trim().trim_start_matches('.') && !c.hole())?;
        let pin = pin.trim().trim_start_matches('.');
        let number = match (part.kind.as_str(), pin) {
            ("diode" | "led", "cathode") | ("mosfet", "gate") => Some(1),
            ("diode" | "led", "anode") | ("mosfet", "source") => Some(2),
            ("mosfet", "drain") => Some(3),
            _ => pin.strip_prefix("pin").and_then(|v| v.parse().ok()),
        };
        part.pads.clone().find(|&i| {
            number.map_or(!pin.is_empty() && self.pads[i].label == pin, |n| {
                self.pads[i].num == n
            })
        })
    }
    fn connect(&mut self, edges: &[Json]) -> Result<()> {
        // Compute electrical equivalence before routing, including branched and cyclic nets.
        let mut groups: Vec<_> = (0..self.pads.len()).collect();
        for edge in edges {
            let (from, to) = (edge.string("from", "")?, edge.string("to", "")?);
            match (self.endpoint(&from), self.endpoint(&to)) {
                (Some(a), Some(b)) if a != b => {
                    let (src, dst) = (groups[a], groups[b]);
                    if src != dst {
                        for g in &mut groups {
                            if *g == dst {
                                *g = src
                            }
                        }
                    }
                    self.traces.push(Trace {
                        a,
                        b,
                        route: vec![],
                    });
                }
                _ => self
                    .warnings
                    .push(format!("invalid or unconnected pins: {from} -> {to}")),
            }
        }
        let mut ids = HashMap::new();
        let mut used = HashSet::new();
        let nets = &mut self.nets;
        let pads = &mut self.pads;
        for t in &self.traces {
            let key = groups[t.a];
            let net = *ids.entry(key).or_insert_with(|| {
                let id = nets.len();
                let label = pads
                    .iter()
                    .enumerate()
                    .find(|(i, p)| groups[*i] == key && p.drill > 0. && valid_id(&p.label))
                    .map(|(_, p)| p.label.clone());
                nets.push(
                    label
                        .filter(|s| used.insert(s.clone()))
                        .unwrap_or_else(|| format!("Net-{}", pads[t.a].id)),
                );
                id
            });
            pads[t.a].net = net;
            pads[t.b].net = net;
        }
        // Check the entire equivalence class, including indirect connections
        // through unlabelled pads. The chosen display name can hide other rails.
        for net in 1..nets.len() {
            let (mut ground, mut supply, mut voltage, mut mixed) = (false, false, None, false);
            let mut names = Vec::new();
            for p in pads.iter().filter(|p| p.net == net) {
                match rail(&p.label) {
                    None => continue,
                    Some(Rail::Ground) => ground = true,
                    Some(Rail::Supply(v)) => {
                        supply = true;
                        if let Some(v) = v {
                            mixed |= *voltage.get_or_insert(v) != v;
                        }
                    }
                }
                names.push(format!("{} ({})", p.id, p.label));
            }
            if (ground && supply) || mixed {
                self.warnings
                    .push(format!("Power rail short: {}", names.join(", ")));
            }
        }
        Ok(())
    }
    fn check_pads(&mut self) {
        for (i, p) in self.pads.iter().enumerate() {
            let (x, y) = p.at;
            let (w, h) = p.radius();
            if !p.hole() && p.net == 0 {
                self.warnings.push(format!("unconnected pin {}", p.id))
            }
            if x - w < 0.5 || y - h < 0.5 || x + w > self.w - 0.5 || y + h > self.h - 0.5 {
                self.warnings
                    .push(format!("out-of-bounds pad or margin violation: {}", p.id))
            }
            for q in &self.pads[..i] {
                let (u, v) = q.radius();
                let dx = (x - q.at.0).abs() - w - u;
                let dy = (y - q.at.1).abs() - h - v;
                if dx < CLEAR && dy < CLEAR {
                    let gap = p.clearance(q);
                    if gap >= CLEAR - 1e-9 {
                        continue;
                    }
                    let issue = if gap <= 1e-9 && !p.hole() && !q.hole() {
                        "short circuit or overlapping pads"
                    } else {
                        "pad clearance"
                    };
                    self.warnings
                        .push(format!("{issue}: {} and {}", p.id, q.id));
                }
            }
        }
    }
    pub fn segments(&self) -> impl Iterator<Item = (Point, Point, usize)> + '_ {
        self.traces.iter().flat_map(move |t| {
            t.route
                .windows(2)
                .filter(|w| w[0].back == w[1].back)
                .map(move |w| (w[0], w[1], self.pads[t.a].net))
        })
    }
}
