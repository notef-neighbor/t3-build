//! Coordinates are millimetres from the lower left. KiCad and SVG invert Y at export.
use crate::json::{Json, Result};
use std::collections::{HashMap, HashSet};
pub type XY = (f64, f64);
const DEFAULT_WIDTH: f64 = 0.25;
const DEFAULT_CLEAR: f64 = 0.2;
pub const NPTH_CLEARANCE: f64 = 0.25;
const MIN_DRILL: f64 = 0.30;
const MIN_RING: f64 = 0.15;
pub const VIA: f64 = 0.65;
pub const DRILL: f64 = 0.3;
const _: () = assert!(DRILL >= MIN_DRILL && VIA >= DRILL + 2. * MIN_RING);
pub fn transform(origin: XY, local: XY, angle: f64) -> XY {
    let (s, c) = angle.to_radians().sin_cos();
    (
        origin.0 + local.0 * c - local.1 * s,
        origin.1 + local.0 * s + local.1 * c,
    )
}
#[derive(Default)]
pub struct Pad {
    pub id: String,
    pub num: usize,
    pub label: String,
    pub alias: String,
    pub owner: usize,
    pub no_connect: bool,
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
    pub fn circle(&self) -> bool {
        self.drill > 0. && self.size.0 == self.size.1
    }
    pub fn minor(&self) -> f64 {
        self.size.0.min(self.size.1)
    }
    pub fn point_distance(&self, point: XY) -> f64 {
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
    fn separates(&self, other: &Self, tolerance: f64) -> bool {
        let (x, y) = transform(
            (0., 0.),
            (other.at.0 - self.at.0, other.at.1 - self.at.1),
            -self.angle,
        );
        let (s, c) = (other.angle - self.angle).to_radians().sin_cos();
        2. * x.abs() + tolerance > self.size.0 + c.abs() * other.size.0 + s.abs() * other.size.1
            || 2. * y.abs() + tolerance
                > self.size.1 + s.abs() * other.size.0 + c.abs() * other.size.1
    }
    pub fn clearance(&self, other: &Self) -> f64 {
        match (self.circle(), other.circle()) {
            (true, true) => {
                (self.at.0 - other.at.0).hypot(self.at.1 - other.at.1)
                    - (self.size.0 + other.size.0) / 2.
            }
            (true, false) => other.point_distance(self.at) - self.size.0 / 2.,
            (false, true) => self.point_distance(other.at) - other.size.0 / 2.,
            // Crossing edges can intersect without either rectangle containing a corner.
            _ if !self.separates(other, 0.) && !other.separates(self, 0.) => 0.,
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
        if self.circle() {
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
// The naming rules mirror `_rail` in pcb_gen.py, which re-checks the exported files.
fn digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit())
}
// "5V", "5.0V" or "3V3".
fn voltage(token: &str) -> Option<f64> {
    let (whole, fraction) = token.split_once('V')?;
    let valid = match whole.split_once('.') {
        Some((a, b)) => digits(a) && digits(b) && fraction.is_empty(),
        None => digits(whole) && (fraction.is_empty() || digits(fraction)),
    };
    if !valid {
        return None;
    }
    let number = if fraction.is_empty() {
        whole.to_string()
    } else {
        format!("{whole}.{fraction}")
    };
    number
        .parse::<f64>()
        .ok()
        .filter(|v| *v > 0. && v.is_finite())
}
// A voltage that may be glued to a rail prefix or an IN/OUT suffix, e.g. "VCC3V3".
fn named_voltage(token: &str) -> Option<f64> {
    [
        "AVCC", "DVCC", "AVDD", "DVDD", "VCC", "VDD", "VIN", "VBUS", "VBAT", "VSYS", "V", "",
    ]
    .iter()
    .find_map(|prefix| {
        let rest = token.strip_prefix(prefix)?;
        let rest = rest.strip_prefix('+').unwrap_or(rest);
        let rest = rest
            .strip_suffix("IN")
            .or_else(|| rest.strip_suffix("OUT"))
            .unwrap_or(rest);
        voltage(rest)
    })
}
fn ground_name(token: &str) -> bool {
    matches!(
        token.trim_end_matches(|c: char| c.is_ascii_digit()),
        "GND" | "AGND" | "DGND" | "PGND" | "SGND" | "GROUND" | "VSS" | "VSSA" | "VSSD"
    ) || matches!(token, "0V" | "V-" | "VNEG" | "BAT-" | "VBAT-")
}
fn supply_name(token: &str) -> bool {
    let core = token
        .strip_prefix('A')
        .or_else(|| token.strip_prefix('D'))
        .unwrap_or(token);
    matches!(
        token,
        "VCCIO"
            | "VDDIO"
            | "VIN"
            | "VBUS"
            | "VBAT"
            | "VSYS"
            | "VMOT"
            | "VMOTOR"
            | "VM"
            | "VPWR"
            | "VSUPPLY"
            | "V+"
            | "BAT+"
    ) || ["VCC", "VDD"].iter().any(|p| {
        core.strip_prefix(p)
            .is_some_and(|n| n.is_empty() || (n.len() == 1 && digits(n)))
    })
}
fn rail(label: &str) -> Option<Rail> {
    let upper: String = label
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect::<String>()
        .to_ascii_uppercase();
    if ground_name(&upper) {
        return Some(Rail::Ground);
    }
    let negative = upper.starts_with('-');
    let mut name = upper.strip_prefix('-').unwrap_or(&upper);
    name = name.strip_prefix('+').unwrap_or(name);
    if name.len() > 2 && name != "BAT+" {
        name = name.strip_suffix('+').unwrap_or(name);
    }
    let tokens: Vec<&str> = name
        .split(['_', '/', '-'])
        .filter(|t| !t.is_empty())
        .map(|t| t.strip_prefix('+').unwrap_or(t))
        .collect();
    if !negative && supply_name(&tokens.concat()) {
        return Some(Rail::Supply(None));
    }
    let (mut ground, mut supply, mut volts) = (false, false, None);
    for token in tokens {
        if ground_name(token) {
            ground = true;
        } else if supply_name(token) {
            supply = true;
        } else if let Some(v) = named_voltage(token) {
            if *volts.get_or_insert(v) != v {
                return None;
            }
        } else if !matches!(
            token,
            "IN" | "OUT"
                | "USB"
                | "PWR"
                | "POWER"
                | "SYS"
                | "RAIL"
                | "MOTOR"
                | "MOT"
                | "BUS"
                | "SUPPLY"
                | "BAT"
                | "A"
                | "D"
                | "IO"
                | "CORE"
                | "MCU"
                | "SENSOR"
                | "LOGIC"
                | "MAIN"
                | "EXT"
        ) {
            return None;
        }
    }
    if ground {
        return (!supply && volts.is_none()).then_some(Rail::Ground);
    }
    match volts {
        Some(v) => Some(Rail::Supply(Some(if negative { -v } else { v }))),
        None => (supply && !negative).then_some(Rail::Supply(None)),
    }
}

/// `Some(true)` for a ground name, `Some(false)` for a supply name.
pub fn rail_is_ground(label: &str) -> Option<bool> {
    rail(label).map(|r| matches!(r, Rail::Ground))
}

fn check_keys(obj: &Json, rules: &[&str]) -> Result<()> {
    if let Json::Object(fields) = obj {
        for name in fields.keys() {
            for &key in rules {
                if name != key
                    && (name.eq_ignore_ascii_case(key)
                        || name.eq_ignore_ascii_case(key.trim_end_matches("Mm")))
                {
                    return Err(format!("unknown key {name}, use {key}"));
                }
            }
        }
    }
    Ok(())
}

fn bounded(obj: &Json, key: &str, default: f64, lo: f64, hi: f64) -> Result<f64> {
    let n = obj.number(key, default)?;
    if !(lo..=hi).contains(&n) {
        return Err(format!("invalid {key}: expected {lo}..{hi} mm"));
    }
    Ok(n)
}

fn through_hole(c: &Json) -> Result<(f64, f64, f64)> {
    if c.get("drillMm").is_none() {
        check_keys(c, &["drillMm"])?;
    }
    check_keys(c, &["padDiameterMm"])?;
    let diameter = bounded(c, "padDiameterMm", 1.7, 0.01, 500.)?;
    let drill = bounded(c, "drillMm", 1., MIN_DRILL, 500.)?;
    Ok((diameter, diameter, drill))
}

fn integer(value: f64, min: usize, max: usize, key: &str) -> Result<usize> {
    if value.fract() != 0. || value < min as f64 || value > max as f64 {
        return Err(format!("invalid {key}: expected integer {min}..{max}"));
    }
    Ok(value as usize)
}

fn numeric(j: &Json) -> Result<f64> {
    if let Json::Number(n) = j {
        Ok(*n)
    } else {
        Err("expected a number".into())
    }
}

struct Land {
    num: usize,
    alias: String,
    local: XY,
    size: XY,
    drill: f64,
}

struct Package {
    lands: Vec<Land>,
    pitch: f64,
    body: XY,
    footprint: String,
}

impl Package {
    fn read(c: &Json, kind: &str) -> Result<Self> {
        let mut pkg = Self {
            lands: vec![],
            pitch: 2.54,
            body: (0., 0.),
            footprint: String::new(),
        };
        if c.get("pads").is_some() {
            pkg.custom(c)?;
        } else if matches!(kind, "sot223" | "to252") {
            let large = kind == "to252";
            if !matches!(c.number("pinCount", 4.)?, 3. | 4.) {
                return Err(format!("{kind}: expected 3 pins and a tab"));
            }
            pkg.pitch = bounded(c, "pitchMm", 2.3, 0.1, 100.)?;
            pkg.body = if large { (6.6, 6.1) } else { (6.5, 3.5) };
            let row = bounded(c, "rowSpacingMm", if large { 6. } else { 6.3 }, 0.1, 500.)?;
            let size = (
                bounded(c, "padWidthMm", 1.2, 0.01, 500.)?,
                bounded(c, "padHeightMm", if large { 2.2 } else { 1.8 }, 0.01, 500.)?,
            );
            for x in [-pkg.pitch, 0., pkg.pitch] {
                pkg.push((x, -row / 2.), size, 0., "");
            }
            pkg.push(
                (0., row / 2.),
                if large { (6.4, 5.8) } else { (3.8, 1.8) },
                0.,
                "TAB",
            );
        } else {
            pkg.perimeter(c, kind)?;
        }
        pkg.body = (
            bounded(c, "bodyWidthMm", pkg.body.0, 0.01, 500.)?,
            bounded(c, "bodyHeightMm", pkg.body.1, 0.01, 500.)?,
        );
        let default = if matches!(kind, "sot223" | "to252") {
            kind.to_uppercase()
        } else {
            format!("{}-{}", kind.to_uppercase(), pkg.lands.len())
        };
        pkg.footprint = c.string("footprint", &default)?;
        if pkg.footprint.is_empty()
            || pkg.footprint.len() > 150
            || !pkg
                .footprint
                .chars()
                .all(|x| x.is_ascii_alphanumeric() || "_-.+() ".contains(x))
        {
            return Err("invalid footprint name".into());
        }
        if let Some(ep) = c.get("exposedPadMm").or_else(|| c.get("epSizeMm")) {
            let size = match ep {
                Json::Array(a) if a.len() == 2 => (numeric(&a[0])?, numeric(&a[1])?),
                Json::Number(n) => (*n, *n),
                _ => return Err("expected exposedPadMm number or [width,height]".into()),
            };
            if !(0.01..=500.).contains(&size.0) || !(0.01..=500.).contains(&size.1) {
                return Err("invalid exposedPadMm".into());
            }
            pkg.push((0., 0.), size, 0., "EP");
        }
        Ok(pkg)
    }
    fn push(&mut self, local: XY, size: XY, drill: f64, alias: &str) {
        self.lands.push(Land {
            num: self.lands.len() + 1,
            alias: alias.to_string(),
            local,
            size,
            drill,
        });
    }
    fn custom(&mut self, c: &Json) -> Result<()> {
        let pads = c.array("pads")?;
        if !(1..=4096).contains(&pads.len())
            || c.number("pinCount", pads.len() as f64)? != pads.len() as f64
        {
            return Err("expected 1..4096 custom pads matching pinCount".into());
        }
        let mut numbers = HashSet::new();
        let mut pitch: f64 = 2.54;
        for (i, p) in pads.iter().enumerate() {
            let num = integer(p.number("num", (i + 1) as f64)?, 1, 65535, "pad number")?;
            if !numbers.insert(num) {
                return Err(format!("duplicate pad number {num}"));
            }
            let local = (
                bounded(p, "x", 0., -500., 500.)?,
                bounded(p, "y", 0., -500., 500.)?,
            );
            let size = (
                bounded(p, "w", 0., 0.01, 500.)?,
                bounded(p, "h", 0., 0.01, 500.)?,
            );
            let drill = bounded(p, "drill", 0., 0., 500.)?;
            for other in &self.lands {
                pitch = pitch.min((other.local.0 - local.0).hypot(other.local.1 - local.1));
            }
            self.body.0 = self.body.0.max(local.0.abs() * 2. + size.0);
            self.body.1 = self.body.1.max(local.1.abs() * 2. + size.1);
            self.lands.push(Land {
                num,
                alias: p.string("name", "")?,
                local,
                size,
                drill,
            });
        }
        self.pitch = bounded(c, "pitchMm", pitch.max(0.01), 0.01, 500.)?;
        Ok(())
    }
    fn perimeter(&mut self, c: &Json, kind: &str) -> Result<()> {
        let (default_pins, default_pitch) = match kind {
            "soic" | "sop" => (8, 1.27),
            "tssop" | "ssop" | "msop" => (8, 0.65),
            "qfn" | "qfp" | "tqfp" | "lqfp" => (32, 0.5),
            "dfn" => (8, 0.5),
            "lga" => (14, 0.5),
            "dip" => (8, 2.54),
            "custom" => return Err("custom requires pads".into()),
            _ => return Err(format!("unsupported component or footprint: {kind}")),
        };
        let pitch = bounded(c, "pitchMm", default_pitch, 0.1, 100.)?;
        self.pitch = pitch;
        let mut counts = [0; 4];
        let asymmetric = c.get("sideCounts").is_some();
        if asymmetric {
            let values = c.array("sideCounts")?;
            if values.len() != 4 {
                return Err("expected sideCounts [left,bottom,right,top]".into());
            }
            for (n, j) in counts.iter_mut().zip(values) {
                *n = integer(numeric(j)?, 0, 4096, "sideCounts")?;
            }
        }
        let n = integer(
            c.number(
                "pinCount",
                if asymmetric {
                    counts.iter().sum::<usize>()
                } else {
                    default_pins
                } as f64,
            )?,
            2,
            4096,
            "pinCount",
        )?;
        let qfp = matches!(kind, "qfp" | "lqfp" | "tqfp");
        let leadless = matches!(kind, "qfn" | "dfn" | "lga");
        let four = if asymmetric {
            counts[1] + counts[3] > 0
        } else {
            qfp || (matches!(kind, "qfn" | "lga") && n >= 12)
        };
        let sides = c.number("sides", if four { 4. } else { 2. })?;
        if !matches!(sides, 2. | 4.)
            || qfp && (sides != 4. || n % 4 != 0)
            || !qfp && !leadless && sides != 2.
        {
            return Err(format!("{kind}: invalid sides or pinCount"));
        }
        if !asymmetric {
            if n % 2 != 0 {
                return Err(format!("{kind}: odd pinCount needs sideCounts"));
            }
            let bottom = if sides == 4. { n / 4 } else { 0 };
            let left = n / 2 - bottom;
            counts = [left, bottom, left, bottom];
        }
        if counts.iter().sum::<usize>() != n
            || counts[0] == 0
            || counts[2] == 0
            || (sides == 2. && (counts[1] + counts[3] > 0 || counts[0] != counts[2]))
            || (sides == 4. && (counts[1] == 0 || counts[3] == 0))
            || (qfp && counts != [n / 4; 4])
        {
            return Err(format!(
                "{kind}: sideCounts must agree with sides and pinCount"
            ));
        }
        // Width/height are the local X/Y dimensions of a left-hand land.
        // Swap them for horizontal rows, before applying the part rotation.
        let (length, breadth, drill) = match kind {
            "soic" | "sop" => (1.55, 0.6, 0.),
            "tssop" | "ssop" | "msop" => (1.45, (pitch * 0.6).min(0.38), 0.),
            "dip" => through_hole(c)?,
            _ if qfp => (1.5, (pitch * 0.56).min(0.28), 0.),
            _ => (0.8, (pitch * 0.56).min(0.28), 0.),
        };
        let w = bounded(c, "padWidthMm", length, 0.01, 500.)?;
        let h = bounded(c, "padHeightMm", breadth, 0.01, 500.)?;
        if kind == "dip" && c.get("padDiameterMm").is_some() && (w != length || h != breadth) {
            return Err("conflicting padDiameterMm and padWidthMm/padHeightMm".into());
        }
        let span = |k: usize| counts[k].max(counts[k + 2]) as f64 * pitch;
        let (bw, bh, row) = match kind {
            "soic" | "sop" => {
                if n <= 16 {
                    (3.9, span(0), 5.4)
                } else {
                    (6., span(0), 7.6)
                }
            }
            "tssop" | "ssop" | "msop" => (4.4, span(0) + 0.6, 5.8),
            "dip" => {
                if n >= 24 {
                    (13.8, span(0), 15.24)
                } else {
                    (6.4, span(0), 7.62)
                }
            }
            _ if qfp => (span(1) + 3., span(0) + 3., 0.),
            _ => ((span(1) + w + 0.5).max(2.), span(0) + w + 0.5, 0.),
        };
        self.body = (c.number("bodyWidthMm", bw)?, c.number("bodyHeightMm", bh)?);
        let row = bounded(
            c,
            "rowSpacingMm",
            if row > 0. {
                row
            } else {
                self.body.0 + if qfp { 1.4 } else { 0. }
            },
            0.01,
            500.,
        )?;
        let column = if sides == 4. {
            row + self.body.1 - self.body.0
        } else {
            0.
        };
        if sides == 4. && !(0.01..=500.).contains(&column) {
            return Err("invalid top/bottom spacing".into());
        }
        for (side, count) in counts.into_iter().enumerate() {
            for i in 0..count {
                let d = (i as f64 - (count - 1) as f64 / 2.) * pitch;
                let at = match side {
                    0 => (-row / 2., -d),
                    1 => (d, -column / 2.),
                    2 => (row / 2., d),
                    _ => (-d, column / 2.),
                };
                self.push(at, if side % 2 == 0 { (w, h) } else { (h, w) }, drill, "");
            }
        }
        Ok(())
    }
}

pub struct Part {
    pub name: String,
    pub kind: String,
    pub value: String,
    pub lcsc: String,
    pub dnp: bool,
    pub p_channel: bool,
    allow_overlap: bool,
    pub footprint: String,
    pub at: XY,
    pub rot: f64,
    pub pads: std::ops::Range<usize>,
    pub body: Option<XY>,
    physical_size: XY,
    pub pitch: f64,
}
impl Part {
    pub fn hole(&self) -> bool {
        self.kind == "hole"
    }
    pub fn courtyard(&self, b: &Board) -> XY {
        let (w, h) = self.body.unwrap_or_default();
        let mut half = (w / 2., h / 2.);
        for p in &b.pads[self.pads.clone()] {
            half.0 = half.0.max(p.local.0.abs() + p.size.0 / 2.);
            half.1 = half.1.max(p.local.1.abs() + p.size.1 / 2.);
        }
        (half.0 + 0.28, half.1 + 0.28)
    }
    pub fn pin_one(&self, b: &Board) -> XY {
        let pads = &b.pads[self.pads.clone()];
        let p = pads.iter().find(|p| p.num == 1).unwrap_or(&pads[0]);
        let (w, h) = self.body.unwrap_or_default();
        (
            p.local.0.signum() * (w / 2. - 0.35).max(0.),
            p.local.1.signum() * (h / 2. - 0.35).max(0.),
        )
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
    pub width: f64,
}
pub struct Board {
    pub name: String,
    pub w: f64,
    pub h: f64,
    pub trace_width: f64,
    pub power_width: f64,
    pub clearance: f64,
    pub grid_step: f64,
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
        "C5116482" => Some(3),
        "C124381" => Some(8),
        "C2337" => Some(40),
        _ => None,
    }
}
impl Board {
    pub fn read(spec: Json) -> Result<Self> {
        let name = spec.string("name", "board")?;
        check_keys(
            &spec,
            &[
                "widthMm",
                "heightMm",
                "gridMm",
                "clearanceMm",
                "traceWidthMm",
                "powerWidthMm",
            ],
        )?;
        let (w, h) = (spec.number("widthMm", 48.)?, spec.number("heightMm", 32.)?);
        if !valid_id(&name) {
            return Err(format!(
                "invalid board name \"{name}\": use 1-96 ASCII letters, digits, '_' or '-'"
            ));
        }
        if !(2.0..=500.).contains(&w) || !(2.0..=500.).contains(&h) {
            return Err(format!(
                "invalid board size {w} x {h} mm: each side must be 2..500 mm"
            ));
        }
        let mut board = Board {
            name,
            w,
            h,
            trace_width: bounded(&spec, "traceWidthMm", DEFAULT_WIDTH, 0.127, 5.)?,
            power_width: bounded(&spec, "powerWidthMm", 0.60, 0.15, 5.)?,
            clearance: DEFAULT_CLEAR,
            grid_step: 0.5,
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
            if p.kind == "pinheader" && !p.dnp {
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
        let fine = board.pads.iter().any(|p| p.minor() < 0.5)
            || board.traces.iter().any(|t| t.width < 0.20);
        board.clearance = bounded(
            &spec,
            "clearanceMm",
            if fine { 0.15 } else { DEFAULT_CLEAR },
            0.127,
            2.,
        )?;
        let pitch = board
            .parts
            .iter()
            .map(|c| c.pitch)
            .fold(f64::INFINITY, f64::min);
        let auto = if pitch <= 0.55 + 1e-9 {
            0.125
        } else if pitch <= 1.0 + 1e-9 || board.pads.iter().any(|p| p.minor() < 0.5) {
            0.25
        } else {
            0.5
        };
        let mut step = bounded(&spec, "gridMm", auto, 0.1, 0.5)?;
        // Budget the two-layer search, including predecessor/cost and heap storage.
        while ((w / step) as usize + 1) * ((h / step) as usize + 1) > 1_100_000 {
            step = (2. * step).min(0.5);
        }
        board.grid_step = step;
        board.check_pads();
        board.check_bodies();
        Ok(board)
    }
    fn add(&mut self, c: &Json) -> Result<()> {
        let name = c.string("name", "")?;
        if !valid_id(&name) {
            return Err(format!(
                "invalid designator \"{name}\": use 1-96 ASCII letters, digits, '_' or '-'"
            ));
        }
        let kind = c.string("type", "")?;
        if c.get("holeMm").is_some() {
            let key = if kind == "hole" {
                "diameter"
            } else {
                "drillMm"
            };
            return Err(format!("{name}: unknown key holeMm, use {key}"));
        }
        let at = (
            self.w / 2. + c.number("pcbX", 0.)?,
            self.h / 2. + c.number("pcbY", 0.)?,
        );
        if at.0.abs() > 1000. || at.1.abs() > 1000. {
            return Err(format!("{name}: invalid position"));
        }
        let rot = c.number("pcbRotation", 0.)?.rem_euclid(360.);
        let lcsc = c.string("lcsc", "")?;
        let dnp = c.number("dnp", 0.)? == 1.;
        let allow_overlap = c.number("allowOverlap", 0.)? == 1.;
        if kind != "hole"
            && !dnp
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
        let owner = self.parts.len();
        let mut body = None;
        let mut pitch = 2.54;
        let mut nc = HashSet::new();
        for j in c.array("noConnect")? {
            nc.insert(integer(numeric(j)?, 1, 65535, "noConnect")?);
        }
        let mut pad =
            |number: Option<usize>, local: XY, size: XY, drill: f64, alias: &str| -> Result<()> {
                let i = self.pads.len() - start;
                let num = number.unwrap_or(if kind == "hole" { 0 } else { i + 1 });
                if drill > 0. {
                    if drill < MIN_DRILL {
                        return Err(format!(
                            "{name}.{num}: minimum drill diameter is {MIN_DRILL:.2} mm"
                        ));
                    }
                    if num != 0 && (size.0.min(size.1) - drill) / 2. < MIN_RING - 1e-9 {
                        return Err(format!(
                            "{name}.{num}: minimum plated drill annular ring is {MIN_RING:.2} mm"
                        ));
                    }
                }
                let label = match labels.get(i) {
                    Some(j) => j.text()?.to_string(),
                    None => alias.to_string(),
                };
                if label
                    .chars()
                    .chain(value.chars())
                    .chain(alias.chars())
                    .any(char::is_control)
                {
                    return Err(format!("{name}: invalid control character"));
                }
                self.pads.push(Pad {
                    id: format!("{name}.{num}"),
                    num,
                    label,
                    alias: alias.into(),
                    no_connect: nc.remove(&num),
                    owner,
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
        let explicit = c.get("pads").is_some();
        if explicit && kind == "hole" {
            return Err("use diameter for mounting holes".into());
        }
        if explicit
            || !matches!(
                kind.as_str(),
                "hole" | "pinheader" | "mosfet" | "resistor" | "capacitor" | "diode" | "led"
            )
        {
            let pkg = Package::read(c, &kind).map_err(|e| format!("{name}: {e}"))?;
            footprint = pkg.footprint;
            body = Some(pkg.body);
            pitch = pkg.pitch;
            for land in pkg.lands {
                pad(
                    Some(land.num),
                    land.local,
                    land.size,
                    land.drill,
                    &land.alias,
                )?;
            }
        } else {
            match kind.as_str() {
                "hole" => {
                    let d = c.number("diameter", 3.2)?;
                    if !(0.1..=100.).contains(&d) {
                        return Err(format!("{name}: invalid diameter"));
                    }
                    pad(None, (0., 0.), (d, d), d, "")?;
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
                    let (w, h, drill) = through_hole(c).map_err(|e| format!("{name}: {e}"))?;
                    for i in 0..count as usize {
                        pad(
                            None,
                            ((i as f64 - (count - 1.) / 2.) * 2.54, 0.),
                            (w, h),
                            drill,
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
                        pad(None, (x, y), (1.475, 0.6), 0., pin)?;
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
                    pad(
                        None,
                        (-dx, 0.),
                        size,
                        0.,
                        if polarized { "cathode" } else { "" },
                    )?;
                    pad(
                        None,
                        (dx, 0.),
                        size,
                        0.,
                        if polarized { "anode" } else { "" },
                    )?;
                }
                _ => {
                    return Err(format!(
                        "{name}: unsupported component or footprint: {kind}/{footprint}"
                    ))
                }
            }
        }
        let pads = start..self.pads.len();
        if !nc.is_empty() {
            return Err(format!("{name}: unknown noConnect pin"));
        }
        let lands = &self.pads[pads.clone()];
        let optional = lands
            .last()
            .is_some_and(|p| matches!(p.alias.as_str(), "EP" | "TAB"));
        if !labels.is_empty()
            && labels.len() != pads.len()
            && !(optional && labels.len() + 1 == pads.len())
        {
            self.warnings
                .push(format!("{name}: pinLabels / pinCount mismatch"))
        }
        // Two parametric variants can share a marketing name. Never overwrite
        // a different land pattern in the generated KiCad library.
        let mut nums = HashSet::new();
        if lands.iter().any(|p| !nums.insert(p.num)) {
            return Err(format!("{name}: duplicate pad number"));
        }
        // Use the package's F.Fab rectangle, or the nominal body (without
        // solder lands or courtyard margin) for the primitive footprints.
        let physical_size = match body {
            Some(size) => size,
            None if kind == "hole" => (0., 0.),
            None => {
                let (w, h) = match footprint.as_str() {
                    "0603" => (1.6, 0.8),
                    "0805" => (2., 1.25),
                    "sod123" => (2.7, 1.6),
                    "sot23" => (1.3, 2.9),
                    _ => (lands.len() as f64 * 2.54, 2.54),
                };
                (
                    bounded(c, "bodyWidthMm", w, 0.01, 500.)?,
                    bounded(c, "bodyHeightMm", h, 0.01, 500.)?,
                )
            }
        };
        let base = footprint.clone();
        let mut variant = 1;
        while self.parts.iter().any(|prev| {
            prev.footprint.eq_ignore_ascii_case(&footprint)
                && (prev.body != body
                    || self.pads[prev.pads.clone()]
                        .iter()
                        .map(|p| (p.num, p.local, p.size, p.drill))
                        .ne(lands.iter().map(|p| (p.num, p.local, p.size, p.drill))))
        }) {
            variant += 1;
            footprint = format!("{base}_{variant}");
        }
        self.parts.push(Part {
            body,
            physical_size,
            dnp,
            p_channel: c
                .string("channelType", "n")
                .unwrap_or_default()
                .to_ascii_lowercase()
                .starts_with('p'),
            allow_overlap,
            pitch,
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
            number.map_or(
                !pin.is_empty() && (self.pads[i].label == pin || self.pads[i].alias == pin),
                |n| self.pads[i].num == n,
            )
        })
    }
    fn connect(&mut self, edges: &[Json]) -> Result<()> {
        // Compute electrical equivalence before routing, including branched and cyclic nets.
        let mut groups: Vec<_> = (0..self.pads.len()).collect();
        for edge in edges {
            check_keys(edge, &["widthMm"])?;
            let width = if edge.get("widthMm").is_some() {
                bounded(edge, "widthMm", 0., 0.127, 5.)?
            } else {
                0.
            };
            let (from, to) = (edge.string("from", "")?, edge.string("to", "")?);
            match (self.endpoint(&from), self.endpoint(&to)) {
                (Some(a), Some(b)) if a != b => {
                    if self.pads[a].no_connect || self.pads[b].no_connect {
                        return Err(format!("trace connects noConnect pin: {from} -> {to}"));
                    }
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
                        width,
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
        let mut power = HashSet::new();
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
                power.insert(net);
                names.push(format!("{} ({})", p.id, p.label));
            }
            if (ground && supply) || mixed {
                self.warnings
                    .push(format!("Power rail short: {}", names.join(", ")));
            }
        }
        for t in &mut self.traces {
            if t.width != 0. {
                continue;
            }
            let minor = pads[t.a].minor().min(pads[t.b].minor());
            t.width = if power.contains(&pads[t.a].net) {
                if minor < self.power_width && minor < 0.5 {
                    // A pitch-sized lattice may miss the center by half a cell.
                    // Keep the neck within the land on fine-pitch rails.
                    minor.max(0.15)
                } else {
                    self.power_width
                }
            } else if minor < 0.45 {
                self.trace_width.min(0.18)
            } else {
                self.trace_width
            };
        }
        Ok(())
    }
    fn check_bodies(&mut self) {
        // Reuse the oriented rectangle separating-axis test on both local frames.
        let mut bodies = Vec::new();
        for part in self.parts.iter().filter(|p| !p.hole() && !p.allow_overlap) {
            let rect = Pad {
                at: part.at,
                size: part.physical_size,
                angle: part.rot,
                ..Pad::default()
            };
            // A mounting drill can miss every land and still cut through the package.
            for hole in self.parts.iter().filter(|p| p.hole() && !p.allow_overlap) {
                let radius = self.pads[hole.pads.start].drill / 2.;
                if rect.point_distance(hole.at) < radius - 1e-9 {
                    self.warnings.push(format!(
                        "component body overlap: {} and mounting hole {}",
                        part.name, hole.name
                    ));
                }
            }
            for (name, other) in &bodies {
                // Edge contact alone is not an overlap.
                if !rect.separates(other, 1e-9) && !other.separates(&rect, 1e-9) {
                    self.warnings
                        .push(format!("component body overlap: {name} and {}", part.name));
                }
            }
            bodies.push((&part.name, rect));
        }
    }
    fn check_pads(&mut self) {
        for (i, p) in self.pads.iter().enumerate() {
            let (x, y) = p.at;
            let (w, h) = p.radius();
            if !p.hole() && p.net == 0 && !p.no_connect {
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
                let clearance = if p.hole() != q.hole() {
                    self.clearance.max(NPTH_CLEARANCE)
                } else if p.owner == q.owner && self.parts[p.owner].pitch < 1. {
                    0.12
                } else {
                    self.clearance
                };
                if dx < clearance && dy < clearance {
                    let gap = p.clearance(q);
                    if gap >= clearance - 1e-9 {
                        continue;
                    }
                    let issue = if p.hole() != q.hole() {
                        "NPTH pad clearance"
                    } else if gap <= 1e-9 {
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
    // Check final copper independently of the router's grid, including the
    // off-grid segments leading from the terminal pads on either layer.
    pub fn check_npth_routes(&mut self) {
        for hole in self.pads.iter().filter(|p| p.hole()) {
            let (x, y) = hole.at;
            let limit = hole.drill / 2. + self.clearance.max(NPTH_CLEARANCE) - 1e-9;
            for &((u, v), _) in &self.vias {
                if (x - u).hypot(y - v) < limit + VIA / 2. {
                    self.warnings.push(format!(
                        "NPTH via clearance: {} and via at ({u}, {v})",
                        hole.id
                    ));
                }
            }
            for trace in &self.traces {
                if trace.route.windows(2).any(|pair| {
                    let (a, b) = (pair[0].at, pair[1].at);
                    let dx = x - x.clamp(a.0.min(b.0), a.0.max(b.0));
                    let dy = y - y.clamp(a.1.min(b.1), a.1.max(b.1));
                    pair[0].back == pair[1].back && dx.hypot(dy) < limit + trace.width / 2.
                }) {
                    self.warnings.push(format!(
                        "NPTH track clearance: {} and {} -> {}",
                        hole.id, self.pads[trace.a].id, self.pads[trace.b].id
                    ));
                }
            }
        }
    }
    pub fn segments(&self) -> impl Iterator<Item = (Point, Point, usize, f64)> + '_ {
        self.traces.iter().flat_map(move |t| {
            t.route
                .windows(2)
                .filter(|w| w[0].back == w[1].back)
                .map(move |w| (w[0], w[1], self.pads[t.a].net, t.width))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn kind(label: &str) -> String {
        match rail(label) {
            None => "signal".into(),
            Some(Rail::Ground) => "gnd".into(),
            Some(Rail::Supply(None)) => "supply".into(),
            Some(Rail::Supply(Some(v))) => v.to_string(),
        }
    }

    #[test]
    fn common_rail_names() {
        for (expected, labels) in [
            (
                "gnd",
                "GND|GROUND|GND1|AGND|DGND|PGND|VSS|0V|V-|VNEG|PWR_GND",
            ),
            ("5", "5V|+5V|+5.0V|VCC_5V|5V_IN|VCC5V"),
            ("3.3", "3V3|3.3V|3.3 V|VCC_3V3|+3V30|V3V3"),
            ("12", "12V|12V_IN"),
            (
                "supply",
                "VIN|VBAT|VBAT+|VCC|VDD|V+|VMOT|VBUS|USB_VBUS|V_IN|AVDD",
            ),
            (
                "signal",
                "5V_ENABLE|3V3_EN|VBAT_SENSE|PWM_IN|M_POS|BTN_A|SDA|EN|OUT+|D_IN|V|5V_3V3_SEL",
            ),
        ] {
            for label in labels.split('|') {
                assert_eq!(kind(label), expected, "{label}");
            }
        }
    }

    fn one(fields: &str) -> Result<Board> {
        let input = format!(
            r#"{{"widthMm":80,"heightMm":80,"components":[{{"name":"U","lcsc":"C98765",{fields}}}]}}"#
        );
        Board::read(crate::json::parse(&input)?)
    }
    #[test]
    fn soic_ccw() {
        for kind in ["soic", "sop"] {
            let b = one(&format!(r#""type":"{kind}","pinCount":8"#)).unwrap();
            let pins = &b.pads;
            assert_eq!(pins[0].size, (1.55, 0.60));
            assert_eq!(pins[0].local, (-2.7, 1.905));
            assert_eq!(pins[3].local, (-2.7, -1.905));
            assert_eq!(pins[4].local, (2.7, -1.905));
            assert_eq!(pins[7].local, (2.7, 1.905));
            assert_eq!((b.grid_step, b.clearance), (0.5, 0.2));
        }
        assert_eq!(
            one(r#""type":"soic","pinCount":20"#).unwrap().pads[0]
                .local
                .0,
            -3.8
        );
    }
    #[test]
    fn tssop_28_and_half_mm_variants() {
        let b = one(r#""type":"tssop","pinCount":28,"pitchMm":0.65"#).unwrap();
        assert_eq!(b.pads.len(), 28);
        assert_eq!(b.pads[0].local.0, -2.9);
        assert!((b.pads[0].local.1 - 4.225).abs() < 1e-9);
        assert_eq!(b.pads[27].size, (1.45, 0.38));
        assert_eq!((b.grid_step, b.clearance), (0.25, 0.15));
        for kind in ["ssop", "msop"] {
            let b = one(&format!(r#""type":"{kind}","pitchMm":0.5"#)).unwrap();
            assert_eq!(b.pads[0].size, (1.45, 0.3));
        }
    }
    #[test]
    fn lga_14_and_qfn_ep() {
        let b = one(r#""type":"lga","pinCount":14,"sideCounts":[4,3,4,3],"exposedPadMm":[1,1.2]"#)
            .unwrap();
        assert_eq!(b.grid_step, 0.125);
        assert_eq!(b.pads[0].size, (0.8, 0.28));
        assert_eq!(b.pads[4].size, (0.28, 0.8));
        assert_eq!(b.pads[4].local.0, -0.5);
        assert_eq!(b.pads[11].local.0, 0.5);
        assert_eq!(b.endpoint(".U > .EP"), Some(14));
        assert_eq!(b.endpoint(".U > .pin15"), Some(14));
        assert_eq!(b.pads[14].size, (1., 1.2));
        assert!(b.warnings.iter().all(|w| w.contains("unconnected")));
        let b = one(r#""type":"qfn","pinCount":32,"epSizeMm":3"#).unwrap();
        assert_eq!(b.pads.len(), 33);
        assert_eq!(b.pads[32].local, (0., 0.));
        assert_eq!(b.pads[32].size, (3., 3.));
        for fields in [
            r#""type":"dfn","pinCount":14"#,
            r#""type":"qfn","pinCount":14,"sides":2"#,
            r#""type":"lga","sideCounts":[7,0,7,0]"#,
        ] {
            let b = one(fields).unwrap();
            assert_eq!(b.pads.len(), 14);
            assert!(b.pads.iter().all(|p| p.size == (0.8, 0.28)));
        }
    }
    #[test]
    fn qfp_32_ccw_and_rotation() {
        for kind in ["qfp", "tqfp", "lqfp"] {
            let b = one(&format!(
                r#""type":"{kind}","pinCount":32,"pcbRotation":90"#
            ))
            .unwrap();
            let p = &b.pads;
            assert_eq!(p.len(), 32);
            assert!(p[0].local.1 > p[7].local.1 && p[8].local.0 < p[15].local.0);
            assert!(p[16].local.1 < p[23].local.1 && p[24].local.0 > p[31].local.0);
            assert_eq!(p[0].at.0, 40. - p[0].local.1);
            assert_eq!(p[8].size, (p[0].size.1, p[0].size.0));
        }
    }
    #[test]
    fn dip_and_pico() {
        for (n, row) in [(8, 7.62), (24, 15.24), (40, 17.78)] {
            let extra = if n == 40 {
                r#","rowSpacingMm":17.78"#
            } else {
                ""
            };
            let b = one(&format!(r#""type":"dip","pinCount":{n}{extra}"#)).unwrap();
            assert_eq!(b.pads.len(), n);
            assert_eq!(b.pads[n - 1].local.0 - b.pads[0].local.0, row);
            assert!(b
                .pads
                .iter()
                .all(|p| p.drill == 1.0 && p.size == (1.7, 1.7)));
        }
    }
    #[test]
    fn rotated_bodies_use_local_extents_and_allow_touching() {
        // Axis-aligned bounds overlap throughout. Only the local Y separation changes.
        for (gap, overlaps) in [(0.01, false), (0., false), (-0.01, true)] {
            let d = (1. + gap) / 2f64.sqrt();
            let spec = format!(
                r#"{{"components":[
                {{"type":"custom","name":"A","pcbRotation":45,"pads":[{{"w":0.1,"h":0.1}}],
                 "bodyWidthMm":8,"bodyHeightMm":1}},
                {{"type":"custom","name":"B","pcbRotation":45,"pads":[{{"w":0.1,"h":0.1}}],
                 "bodyWidthMm":8,"bodyHeightMm":1,"pcbX":-{d},"pcbY":{d}}}
            ]}}"#
            );
            let b = Board::read(crate::json::parse(&spec).unwrap()).unwrap();
            assert_eq!(
                b.warnings
                    .iter()
                    .any(|s| s.contains("body overlap: A and B")),
                overlaps
            );
        }
    }

    #[test]
    fn regulators_tab_and_custom_aliases() {
        for kind in ["sot223", "to252"] {
            let b = one(&format!(
                r#""type":"{kind}","pinLabels":["A","B","C","OUT"]"#
            ))
            .unwrap();
            assert_eq!(b.endpoint(".U > .TAB"), Some(3));
            assert_eq!(b.endpoint(".U > .OUT"), Some(3));
            assert!(b.pads[0].local.1 < 0. && b.pads[3].local.1 > 0.);
            assert!(b.pads[0].size.0 < b.pads[3].size.0);
        }
        let b=one(r#""type":"custom","pcbRotation":90,"pads":[{"num":7,"name":"VCC","x":-1.25,"y":0.75,"w":0.5,"h":0.25},{"num":3,"x":1.25,"w":1.5,"h":2,"drill":0.8}]"#).unwrap();
        assert_eq!(b.endpoint(".U > .VCC"), Some(0));
        assert_eq!(b.endpoint(".U > .pin7"), Some(0));
        assert_eq!(b.pads[0].at, (39.25, 38.75));
        assert_eq!(b.pads[1].drill, 0.8);
        assert!(!b.pads[1].circle());
    }
    #[test]
    fn fine_pitch_clearance_is_local() {
        for (height, fail) in [(0.38, false), (0.381, true)] {
            let b = one(&format!(
                r#""type":"dfn","pinCount":4,"padHeightMm":{height}"#
            ))
            .unwrap();
            assert_eq!(b.warnings.iter().any(|w| w.contains("pad clearance")), fail);
        }
        let b = Board::read(
            crate::json::parse(
                r#"{"components":[
        {"type":"custom","name":"A","pads":[{"w":0.25,"h":0.25}]},
        {"type":"custom","name":"B","pcbX":0.39,"pads":[{"w":0.25,"h":0.25}]}]}"#,
            )
            .unwrap(),
        )
        .unwrap();
        assert!(b.warnings.iter().any(|w| w.contains("pad clearance")));
    }
    #[test]
    fn invalid_packages_and_rules() {
        for bad in [
            r#""type":"dip","pinCount":3"#,
            r#""type":"lqfp","pinCount":30"#,
            r#""type":"qfn","pinCount":14,"sideCounts":[4,4,4,4]"#,
            r#""type":"custom","pads":[]"#,
            r#""type":"custom","pads":[{"num":3,"w":1,"h":1,"drill":2}]"#,
            r#""type":"qfn","exposedPadMm":[0,1]"#,
            r#""type":"dip","footprint":"../bad""#,
        ] {
            assert!(one(bad).is_err(), "{bad}");
        }
        for rule in [
            r#""gridMm":0.01"#,
            r#""powerWidthMm":5.01"#,
            r#""clearanceMm":0.1"#,
            r#""traceWidthMm":0.126"#,
            r#""traces":[{"widthMm":6}]"#,
            r#""traces":[{"widthmm":2}]"#,
            r#""width":60"#,
            r#""powerwidthmm":2"#,
        ] {
            let spec = format!(r#"{{"components":[{{"type":"soic","name":"U"}}],{rule}}}"#);
            assert!(
                Board::read(crate::json::parse(&spec).unwrap()).is_err(),
                "{rule}"
            );
        }
        let large=Board::read(crate::json::parse(r#"{"components":[{"type":"lga","name":"U"}],"widthMm":500,"heightMm":500,"gridMm":0.1}"#).unwrap()).unwrap();
        assert_eq!(large.grid_step, 0.5);
    }

    #[test]
    fn mounting_hole_uses_round_drill_and_rotated_body() {
        for (x, y, overlap) in [
            (2., 0., false), // tangent to the rotated edge
            (1.99, 0., true),
            (1.8, 3.8, false), // bounding boxes overlap, circle misses the corner
            (1.6, 3.6, true),
        ] {
            let spec = format!(
                r#"{{"components":[
                    {{"name":"U1","type":"soic","pinCount":8,"pcbRotation":90,
                      "bodyWidthMm":6,"bodyHeightMm":2}},
                    {{"name":"H1","type":"hole","diameter":2,"pcbX":{x},"pcbY":{y}}}
                ]}}"#
            );
            let b = Board::read(crate::json::parse(&spec).unwrap()).unwrap();
            assert_eq!(
                b.warnings.iter().any(|w| w.contains("body overlap")),
                overlap,
                "hole at {x}, {y}"
            );
        }
    }

    #[test]
    fn rail_width_follows_entire_net_but_only_necks_at_small_pads() {
        let mut b=Board::read(crate::json::parse(r#"{
          "components":[{"name":"U","type":"tssop","pinCount":4,"pinLabels":["VDD","A","B","C"],
                         "noConnect":[2,3,4],"lcsc":"C777"},
            {"name":"J1","type":"pinheader","pinCount":1,"pcbX":-7,"lcsc":"C123"},
            {"name":"J2","type":"pinheader","pinCount":1,"pcbX":-14,"lcsc":"C123"}],
          "traces":[{"from":".J1 > .pin1","to":".J2 > .pin1"},{"from":".U > .VDD","to":".J1 > .pin1"}]
        }"#).unwrap()).unwrap();
        assert_eq!(b.traces[0].width, 0.6);
        assert_eq!(b.traces[1].width, 0.38);
        crate::router::route(&mut b);
        assert!(b.warnings.is_empty(), "{:?}", b.warnings);
    }
}
