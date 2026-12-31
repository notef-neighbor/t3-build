//! The KiCad file is read back with KiCad's own rules here, without help from the drawing code.
use super::*;
use crate::{json, kicad, svg};
use std::collections::{BTreeMap, BTreeSet};

const TEMPLATES: [(&str, &str); 5] = [
    ("bmi088", include_str!("fixtures/bmi088.json")),
    (
        "pwm_motor_controller",
        include_str!("fixtures/pwm_motor_controller.json"),
    ),
    (
        "sensor_breakout",
        include_str!("fixtures/sensor_breakout.json"),
    ),
    (
        "smart_pocket_gadget",
        include_str!("fixtures/smart_pocket_gadget.json"),
    ),
    (
        "imu_servo_controller",
        include_str!("fixtures/imu_servo_controller.json"),
    ),
];
/// `MAX_INLINE_SVG` in t3_preview.py.
const MAX_INLINE_SVG: usize = 300_000;

fn board(spec: &str) -> Board {
    Board::read(json::parse(spec).unwrap()).unwrap()
}

#[derive(Debug, Clone)]
enum Node {
    Atom(String),
    List(Vec<Node>),
}
impl Node {
    fn list(&self) -> &[Node] {
        match self {
            Node::List(v) => v,
            _ => &[],
        }
    }
    fn text(&self) -> &str {
        match self {
            Node::Atom(s) => s,
            _ => panic!("expected an atom, found {self:?}"),
        }
    }
    fn head(&self) -> &str {
        match self.list().first() {
            Some(Node::Atom(s)) => s,
            _ => "",
        }
    }
    fn all<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Node> {
        self.list().iter().filter(move |n| n.head() == name)
    }
    fn get(&self, name: &str) -> &Node {
        let mut list = self.list().iter();
        list.find(|n| n.head() == name)
            .unwrap_or_else(|| panic!("no ({name} in {self:?}"))
    }
    fn arg(&self, i: usize) -> &str {
        self.list()[i].text()
    }
    fn num(&self, i: usize) -> f64 {
        self.arg(i).parse().unwrap()
    }
}
fn parse(text: &str) -> Node {
    let mut stack = vec![vec![]];
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            '(' => stack.push(vec![]),
            ')' => {
                let done = stack.pop().unwrap();
                stack.last_mut().expect("too many )").push(Node::List(done));
            }
            '"' => {
                let mut s = String::new();
                loop {
                    match chars.next().expect("open string") {
                        '"' => break,
                        '\\' => s.push(chars.next().unwrap()),
                        c => s.push(c),
                    }
                }
                stack.last_mut().unwrap().push(Node::Atom(s));
            }
            c if c.is_whitespace() => {}
            c => {
                let mut s = c.to_string();
                while chars
                    .peek()
                    .is_some_and(|c| !c.is_whitespace() && !"()\"".contains(*c))
                {
                    s.push(chars.next().unwrap());
                }
                stack.last_mut().unwrap().push(Node::Atom(s));
            }
        }
    }
    assert_eq!(stack.len(), 1, "unbalanced parentheses");
    let mut top = stack.pop().unwrap();
    assert_eq!(top.len(), 1, "more than one expression");
    top.pop().unwrap()
}

/// Points of the sheet in micrometres, so that equality is exact.
type Um = (i64, i64);
fn um(x: f64, y: f64) -> Um {
    ((x * 1000.).round() as i64, (y * 1000.).round() as i64)
}
struct Sheet {
    /// Reference, pad number and connection point of every placed pin, power symbols included.
    pins: Vec<(String, String, Um)>,
    rails: Vec<(String, Um)>,
    wires: Vec<(Um, Um)>,
    junctions: Vec<Um>,
    unused: Vec<Um>,
    labels: Vec<(String, Um)>,
    libraries: BTreeSet<String>,
}
fn read(text: &str) -> Sheet {
    let root = parse(text);
    assert_eq!(root.head(), "kicad_sch");
    assert_eq!(root.get("version").arg(1), "20230121");
    let mut definitions = BTreeMap::new();
    for def in root.get("lib_symbols").all("symbol") {
        let id = def.arg(1).to_string();
        let base = id.split_once(':').unwrap().1;
        let mut pins = vec![];
        for unit in def.all("symbol") {
            assert!(
                [format!("{base}_0_1"), format!("{base}_1_1")].contains(&unit.arg(1).to_string())
            );
            for pin in unit.all("pin") {
                let at = pin.get("at");
                pins.push((
                    pin.get("number").arg(1).to_string(),
                    pin.arg(1).to_string(),
                    pin.get("name").arg(1).to_string(),
                    (at.num(1), at.num(2)),
                ));
            }
        }
        assert!(definitions.insert(id.clone(), pins).is_none(), "{id} twice");
    }
    let mut s = Sheet {
        pins: vec![],
        rails: vec![],
        wires: vec![],
        junctions: vec![],
        unused: vec![],
        labels: vec![],
        libraries: definitions.keys().cloned().collect(),
    };
    let mut ids = BTreeSet::new();
    for node in root.list() {
        if let Some(id) = node.list().iter().find(|n| n.head() == "uuid") {
            assert!(ids.insert(id.arg(1).to_string()), "uuid twice");
        }
    }
    let at = |n: &Node| um(n.get("at").num(1), n.get("at").num(2));
    s.junctions = root.all("junction").map(at).collect();
    s.unused = root.all("no_connect").map(at).collect();
    s.labels = root
        .all("label")
        .map(|n| (n.arg(1).to_string(), at(n)))
        .collect();
    for w in root.all("wire") {
        let p: Vec<_> = w
            .get("pts")
            .all("xy")
            .map(|p| um(p.num(1), p.num(2)))
            .collect();
        assert!(p.len() == 2 && p[0] != p[1] && (p[0].0 == p[1].0 || p[0].1 == p[1].1));
        s.wires.push((p[0], p[1]));
    }
    for placed in root.all("symbol") {
        let id = placed.get("lib_id").arg(1);
        let a = placed.get("at");
        let reference = placed
            .get("instances")
            .get("project")
            .get("path")
            .get("reference")
            .arg(1);
        let pins = &definitions[id];
        assert_eq!(placed.all("pin").count(), pins.len());
        for (number, ty, name, (x, y)) in pins {
            // The definition has Y up, the sheet has Y down, and the angle turns counter-clockwise.
            let (dx, dy) = match a.arg(3) {
                "0" => (*x, -*y),
                "90" => (-*y, -*x),
                "180" => (-*x, *y),
                "270" => (*y, *x),
                other => panic!("angle {other}"),
            };
            let p = um(a.num(1) + dx, a.num(2) + dy);
            if ty == "power_in" && reference.starts_with("#PWR") {
                s.rails.push((name.clone(), p));
            } else {
                s.pins.push((reference.to_string(), number.clone(), p));
            }
        }
    }
    s
}
impl Sheet {
    fn on(w: &(Um, Um), p: Um) -> bool {
        let (a, b) = *w;
        p.0 >= a.0.min(b.0) && p.0 <= a.0.max(b.0) && p.1 >= a.1.min(b.1) && p.1 <= a.1.max(b.1)
    }
    /// Pins of each electrical net with the names on it.
    fn netlist(&self) -> Vec<(BTreeSet<String>, BTreeSet<String>)> {
        // Everything that sits at one point, or on a wire at that point, is connected.
        let mut nodes: Vec<(Um, Option<String>, Option<String>)> = vec![];
        for (r, n, p) in &self.pins {
            nodes.push((*p, Some(format!("{r}.{n}")), None));
        }
        nodes.extend(self.rails.iter().map(|(n, p)| (*p, None, Some(n.clone()))));
        nodes.extend(
            self.labels
                .iter()
                .map(|(n, p)| (*p, None, Some(format!("/{n}")))),
        );
        nodes.extend(self.junctions.iter().map(|p| (*p, None, None)));
        nodes.extend(
            self.wires
                .iter()
                .flat_map(|w| [(w.0, None, None), (w.1, None, None)]),
        );
        let mut group: Vec<usize> = (0..nodes.len()).collect();
        let merge = |group: &mut Vec<usize>, a: usize, b: usize| {
            let (from, to) = (group[a], group[b]);
            if from != to {
                group
                    .iter_mut()
                    .filter(|g| **g == from)
                    .for_each(|g| *g = to);
            }
        };
        for i in 0..nodes.len() {
            for j in 0..i {
                let named = nodes[i].2.is_some() && nodes[i].2 == nodes[j].2;
                if nodes[i].0 == nodes[j].0 || named {
                    merge(&mut group, i, j);
                }
            }
        }
        for w in &self.wires {
            let on: Vec<usize> = (0..nodes.len())
                .filter(|&i| Self::on(w, nodes[i].0))
                .collect();
            on.windows(2).for_each(|v| merge(&mut group, v[0], v[1]));
        }
        let mut found: BTreeMap<usize, (BTreeSet<String>, BTreeSet<String>)> = BTreeMap::new();
        for (i, (_, pin, name)) in nodes.into_iter().enumerate() {
            let g = found.entry(group[i]).or_default();
            g.0.extend(pin);
            g.1.extend(name);
        }
        found.into_values().collect()
    }
}
fn check(name: &str, b: &Board) -> (Schematic, String) {
    let drawn = place::build(b, false);
    assert!(
        matches_board(b, &drawn),
        "{name}: {:#?}",
        differences(b, &drawn)
    );
    let (text, library) = kicad::schematic(b, &drawn);
    let sheet = read(&text);

    // Same nets, under the same names as in the board file.
    let mut expected = BTreeMap::new();
    for p in b.pads.iter().filter(|p| !p.hole()) {
        let key = if p.net == 0 {
            p.id.clone()
        } else {
            drawn.nets[p.net].kicad_name()
        };
        expected
            .entry(key)
            .or_insert_with(BTreeSet::new)
            .insert(p.id.clone());
    }
    let mut seen = 0;
    for (mut pins, names) in sheet.netlist() {
        pins.retain(|p| !p.starts_with('#'));
        if pins.is_empty() {
            assert!(names.is_empty(), "{name}: {names:?} without a pin");
            continue;
        }
        seen += 1;
        assert!(names.len() < 2, "{name}: {names:?} are joined");
        match names.first() {
            Some(n) => assert_eq!(&expected[n], &pins, "{name}: {n}"),
            None => assert!(expected.values().any(|v| *v == pins), "{name}: {pins:?}"),
        }
    }
    assert_eq!(seen, expected.len(), "{name}");

    // Every pin with a net touches a wire end or another pin, and never the middle of a wire.
    let pins: Vec<Um> = sheet
        .pins
        .iter()
        .map(|p| p.2)
        .chain(sheet.rails.iter().map(|r| r.1))
        .collect();
    let ends: Vec<Um> = sheet.wires.iter().flat_map(|w| [w.0, w.1]).collect();
    let labels: Vec<Um> = sheet.labels.iter().map(|l| l.1).collect();
    let open: BTreeSet<&str> = b
        .pads
        .iter()
        .filter(|p| p.net == 0)
        .map(|p| p.id.as_str())
        .collect();
    for (r, n, p) in &sheet.pins {
        assert_eq!(
            (p.0 % 2540, p.1 % 2540),
            (0, 0),
            "{name}: {r}.{n} is off the grid"
        );
        for w in sheet.wires.iter().filter(|w| Sheet::on(w, *p)) {
            assert!(
                w.0 == *p || w.1 == *p,
                "{name}: a wire runs through {r}.{n}"
            );
        }
        let joined =
            ends.contains(p) || labels.contains(p) || pins.iter().filter(|o| *o == p).count() > 1;
        assert_ne!(
            joined,
            open.contains(format!("{r}.{n}").as_str()),
            "{name}: {r}.{n}"
        );
    }
    // A dot wherever three or more ends meet, and nowhere else.
    let dots: BTreeSet<Um> = sheet.junctions.iter().copied().collect();
    for p in ends.iter().chain(&pins).copied().collect::<BTreeSet<_>>() {
        let wires = ends.iter().filter(|e| **e == p).count();
        let count = wires + pins.iter().filter(|e| **e == p).count();
        assert_eq!(
            dots.contains(&p),
            wires > 0 && count >= 3,
            "{name}: dot at {p:?}"
        );
        assert!(
            !sheet
                .wires
                .iter()
                .any(|w| Sheet::on(w, p) && w.0 != p && w.1 != p),
            "{name}: a wire ends on another at {p:?}"
        );
    }
    let marked: BTreeSet<Um> = sheet.unused.iter().copied().collect();
    let declared = b.pads.iter().filter(|p| p.no_connect);
    let declared: BTreeSet<Um> = declared
        .map(|p| {
            sheet
                .pins
                .iter()
                .find(|s| format!("{}.{}", s.0, s.1) == p.id)
                .unwrap()
                .2
        })
        .collect();
    assert_eq!(marked, declared, "{name}: no-connect marks");

    let library = format!("(kicad_symbol_lib {library})");
    assert!(
        parse(&library).all("symbol").count() > 0,
        "{name}: empty library"
    );
    let picture = svg::schematic(&drawn);
    assert!(
        picture.len() < MAX_INLINE_SVG,
        "{name}: {} bytes",
        picture.len()
    );
    assert!(picture.starts_with("<svg ") && picture.ends_with("</svg>\n"));
    (drawn, text)
}
fn differences(b: &Board, d: &Schematic) -> Vec<String> {
    let mut found = vec![];
    for (name, pads) in connectivity(d) {
        let net = b.pads[pads[0]].net;
        let all = (0..b.pads.len()).filter(|&i| b.pads[i].net == net).count();
        if net != 0 && all != pads.len() || pads.iter().any(|&i| b.pads[i].net != net) {
            let ids: Vec<_> = pads
                .iter()
                .map(|&i| (&b.pads[i].id, &d.nets[b.pads[i].net].name))
                .collect();
            found.push(format!("{name}: {ids:?} of {all}"));
        }
    }
    found
}
/// Texts, symbols and wires that cover each other.
fn collisions(d: &Schematic) -> Vec<String> {
    let hit = |a: Rect, b: Rect| a.0 < b.2 && b.0 < a.2 && a.1 < b.3 && b.1 < a.3;
    let mut boxes: Vec<(String, Rect)> = vec![];
    let mut bodies: Vec<(String, Rect)> = vec![];
    for (i, s) in d.symbols.iter().enumerate() {
        let id = format!("{i}:{}{}", s.reference, s.value);
        bodies.push((id.clone(), s.body_rect()));
        if s.kind != Kind::Ic {
            boxes.extend(s.texts().map(|t| (format!("{} of {id}", t.s), t.rect())));
        }
    }
    boxes.extend(
        d.labels
            .iter()
            .map(|l| (format!("label {}", l.name), l.text().rect())),
    );
    boxes.extend(d.texts.iter().map(|t| (t.s.clone(), t.rect())));
    let mut found = vec![];
    for (i, (name, r)) in boxes.iter().enumerate() {
        for (other, o) in boxes[..i].iter().chain(&bodies) {
            if hit(*r, *o) {
                found.push(format!("{name} on {other}"));
            }
        }
        for (_, a, b) in &d.wires {
            let (a, b) = (mm(*a), mm(*b));
            if hit(
                *r,
                (
                    a.0.min(b.0),
                    a.1.min(b.1),
                    a.0.max(b.0) + 1e-9,
                    a.1.max(b.1) + 1e-9,
                ),
            ) {
                found.push(format!("{name} on a wire at {a:?}"));
            }
        }
    }
    for (i, (name, r)) in bodies.iter().enumerate() {
        for (other, o) in &bodies[..i] {
            if hit(*r, *o) {
                found.push(format!("{name} on {other}"));
            }
        }
        for (_, a, b) in &d.wires {
            let (a, b) = (mm(*a), mm(*b));
            let inner = (r.0 + 0.01, r.1 + 0.01, r.2 - 0.01, r.3 - 0.01);
            if hit(
                inner,
                (
                    a.0.min(b.0),
                    a.1.min(b.1),
                    a.0.max(b.0) + 1e-9,
                    a.1.max(b.1) + 1e-9,
                ),
            ) {
                found.push(format!("wire at {a:?} through {name}"));
            }
        }
    }
    let r = (10., 10., d.paper.1 - 10., d.paper.2 - 10.);
    let title = (
        d.paper.1 - 10. - TITLE_MM.0,
        d.paper.2 - 10. - TITLE_MM.1,
        r.2,
        r.3,
    );
    for (name, b) in boxes.iter().chain(&bodies) {
        if b.0 < r.0 || b.1 < r.1 || b.2 > r.2 || b.3 > r.3 || hit(*b, title) {
            found.push(format!("{name} leaves the sheet"));
        }
    }
    found
}

#[test]
fn templates_show_the_routed_circuit_without_overlaps() {
    for (name, spec) in TEMPLATES {
        let b = board(spec);
        let (drawn, text) = check(name, &b);
        assert_eq!(collisions(&drawn), Vec::<String>::new(), "{name}");
        assert!(text.contains(r#"(text "Decoupling""#), "{name}");
        assert!(text.contains(r#"(lib_id "power:GND")"#), "{name}");
        assert!(text.contains(r#"(lib_id "Device:C")"#), "{name}");
        assert_eq!(
            drawn.paper.0,
            if name == "imu_servo_controller" {
                "A3"
            } else {
                "A4"
            }
        );
    }
}
#[test]
fn bmi088_breakout_reads_like_a_datasheet_circuit() {
    let b = board(TEMPLATES[0].1);
    let (d, text) = check("bmi088", &b);
    let sheet = read(&text);
    for id in [
        "Device:R",
        "Device:C",
        "power:+3V3",
        "power:GND",
        "T3:U1",
        "T3:J1",
        "T3:J2",
    ] {
        assert!(sheet.libraries.contains(id), "{id}");
    }
    let u1 = d.symbols.iter().find(|s| s.reference == "U1").unwrap();
    let side = |out: P| -> BTreeSet<&str> {
        u1.pins
            .iter()
            .filter(|p| p.out == out)
            .map(|p| p.name.as_str())
            .collect()
    };
    assert_eq!(side((0, -1)), ["VDD", "VDDIO"].into());
    assert_eq!(side((0, 1)), ["GNDA", "GNDIO"].into());
    assert_eq!(
        side((-1, 0)),
        ["CSB1", "CSB2", "PS", "SCL", "SDA", "SDO1", "SDO2"].into()
    );
    assert_eq!(side((1, 0)), ["INT1", "INT2", "INT3", "INT4", "NC"].into());
    // The bus is wired from the connector to the chip, with the pull-ups on dots, not on labels.
    for net in ["SCL", "SDA", "INT1", "INT3"] {
        assert_eq!(
            d.labels.iter().filter(|l| l.name == net).count(),
            1,
            "{net}"
        );
    }
    for (r, net) in [("R1", "SCL"), ("R2", "SDA")] {
        let s = d.symbols.iter().find(|s| s.reference == r).unwrap();
        assert_eq!(s.rot % 180, 0, "{r} stands upright");
        let low = s
            .pins
            .iter()
            .map(|p| s.pin_at(p))
            .max_by_key(|p| p.1)
            .unwrap();
        let i = d.nets.iter().position(|n| n.name == net).unwrap();
        assert!(d.junctions.iter().any(|j| j.0 == low.0
            && j.1 > low.1
            && d.wires.iter().any(|w| w.0 == i && (w.1 == *j || w.2 == *j))));
    }
    assert!(sheet.wires.len() > 20 && sheet.junctions.len() >= 8);
    assert!(svg::schematic(&d).len() < 250_000);
}
#[test]
fn turned_symbols_keep_their_pins() {
    // KiCad turns a resistor by 90 degrees so that pin 1 points left.
    let b = board(TEMPLATES[0].1);
    let r = b.parts.iter().position(|p| p.name == "R1").unwrap();
    for (out, rot) in [((0, -1), 0), ((-1, 0), 90), ((0, 1), 180), ((1, 0), 270)] {
        let mut s = symbols::standard(&b, r, Kind::Resistor);
        s.attach(b.parts[r].pads.start, (10, 10), out);
        assert_eq!(s.rot, rot);
        assert_eq!(s.pin_at(&s.pins[0]), (10, 10));
        assert_eq!(s.pin_at(&s.pins[1]), (10 - 4 * out.0, 10 - 4 * out.1));
    }
}
#[test]
fn polarity_follows_the_labels() {
    let part = |fields: &str| {
        board(&format!(
            r#"{{"widthMm":40,"heightMm":40,"components":[{{"name":"X1","lcsc":"C1",{fields}}}]}}"#
        ))
    };
    let pad = |s: &Symbol, name: &str| {
        s.pins
            .iter()
            .find(|p| p.name == name)
            .unwrap()
            .number
            .clone()
    };
    let b = part(r#""type":"led""#);
    let s = symbols::standard(&b, 0, Kind::Led);
    assert_eq!(
        (s.lib.as_str(), pad(&s, "K"), pad(&s, "A")),
        ("Device:LED", "1".into(), "2".into())
    );
    let b = part(r#""type":"diode","pinLabels":["A","K"]"#);
    let s = symbols::standard(&b, 0, Kind::Diode);
    assert_eq!(
        (s.lib.as_str(), pad(&s, "K"), pad(&s, "A")),
        ("T3:D_K2_A1", "2".into(), "1".into())
    );
    let b = part(r#""type":"mosfet""#);
    let s = symbols::standard(&b, 0, Kind::Mosfet);
    assert_eq!(s.lib, "Device:Q_NMOS_GSD");
    assert_eq!([pad(&s, "G"), pad(&s, "S"), pad(&s, "D")], ["1", "2", "3"]);
    let b = part(r#""type":"mosfet","channelType":"p","pinLabels":["G","D","S"]"#);
    assert_eq!(
        symbols::standard(&b, 0, Kind::Mosfet).lib,
        "Device:Q_PMOS_GDS"
    );
}
#[test]
fn rails_keep_separate_names() {
    // Two rails with the same label are not joined on the board. The drawing must not join them either.
    let b = board(
        r#"{"widthMm":60,"heightMm":40,"components":[
        {"name":"J1","type":"pinheader","pinCount":2,"lcsc":"C1","pinLabels":["3V3","GND"]},
        {"name":"J2","type":"pinheader","pinCount":2,"lcsc":"C1","pinLabels":["+3V3","GND"]},
        {"name":"C1","type":"capacitor","lcsc":"C1"},{"name":"C2","type":"capacitor","lcsc":"C1"}],
        "traces":[{"from":".J1 > .pin1","to":".C1 > .pin1"},{"from":".J1 > .pin2","to":".C1 > .pin2"},
        {"from":".J2 > .pin1","to":".C2 > .pin1"},{"from":".J2 > .pin2","to":".C2 > .pin2"}]}"#,
    );
    let names: Vec<String> = nets(&b).into_iter().skip(1).map(|n| n.name).collect();
    assert_eq!(names, ["+3V3", "GND", "+3V3_2", "GND_2"]);
    check("twins", &b);
}
#[test]
fn rail_names() {
    for s in ["GND", "agnd", "GNDA", "GNDIO", "VSS", "0V", "GND_PWR"] {
        assert_eq!(rail_name(s), Some(true), "{s}");
    }
    for s in [
        "3V3", "+3.3V", "5V", "+12V", "24V", "VIN", "VBUS", "VBAT", "VDDIO", "V+", "VMOT",
        "VSERVO", "V_MOTOR", "PWR", "+9",
    ] {
        assert_eq!(rail_name(s), Some(false), "{s}");
    }
    for s in ["SDA", "PWR_EN", "5V_ENABLE", "VOUT_SENSE", "M_POS", "D+"] {
        assert_eq!(rail_name(s), None, "{s}");
    }
    assert_eq!(
        ["3V3", "+3.3V", "5.0V", "vbus"].map(power_name),
        ["+3V3", "+3V3", "+5V", "VBUS"]
    );
}

/// Repeatable pseudo-random boards: any mix of parts and nets must give a correct, legible sheet.
/// Set T3_PCB_RANDOM_BOARDS to try more than 80 and T3_PCB_RANDOM_SPECS to a folder to keep the specs for a look at the drawings.
#[test]
fn random_boards_are_drawn_correctly() {
    const LABELS: [&str; 24] = [
        "SCL", "SDA", "INT1", "INT2", "VDD", "GND", "EN", "OUT1", "OUT2", "PWM0", "GPIO1", "GPIO2",
        "GPIO3", "MISO", "MOSI", "CS", "VDDIO", "GNDA", "NC", "RST", "TX", "RX", "FOO", "",
    ];
    let seeds = std::env::var("T3_PCB_RANDOM_BOARDS").map_or(80, |s| s.parse::<u64>().unwrap());
    let mut crowded = vec![];
    for seed in 0..seeds {
        let mut state = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
        let mut roll = |n: usize| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 20) as usize % n
        };
        let mut parts = vec![];
        let mut pins: Vec<(String, usize)> = vec![];
        for i in 0..2 + roll(16) {
            let kind = roll(10);
            let (name, body, count) = match kind {
                0 | 1 => (format!("R{i}"), r#""type":"resistor""#.to_string(), 2),
                2 => (format!("C{i}"), r#""type":"capacitor""#.into(), 2),
                3 => (format!("LED{i}"), r#""type":"led""#.into(), 2),
                4 => (format!("D{i}"), r#""type":"diode""#.into(), 2),
                5 => (format!("Q{i}"), r#""type":"mosfet""#.into(), 3),
                6 | 7 => {
                    let n = 1 + roll(9);
                    let labels: Vec<_> = (0..n)
                        .map(|_| format!("\"{}\"", LABELS[roll(24)]))
                        .collect();
                    let body = format!(
                        r#""type":"pinheader","pinCount":{n},"pinLabels":[{}]"#,
                        labels.join(",")
                    );
                    (format!("J{i}"), body, n)
                }
                8 => {
                    let pads: Vec<_> = (0..4)
                        .map(|k| format!(r#"{{"num":{},"x":{k},"y":0,"w":0.5,"h":0.5}}"#, k + 1))
                        .collect();
                    (
                        format!("SW{i}"),
                        format!(r#""type":"button","pads":[{}]"#, pads.join(",")),
                        4,
                    )
                }
                _ => {
                    let n = 8 + 4 * roll(8);
                    let labels: Vec<_> = (0..n)
                        .map(|_| format!("\"{}\"", LABELS[roll(24)]))
                        .collect();
                    let body = format!(
                        r#""type":"soic","pinCount":{n},"pinLabels":[{}]"#,
                        labels.join(",")
                    );
                    (format!("U{i}"), body, n)
                }
            };
            pins.extend((1..=count).map(|p| (name.clone(), p)));
            let unused = if roll(3) == 0 {
                pins.pop().unwrap().1.to_string()
            } else {
                String::new()
            };
            parts.push(format!(
                r#"{{"name":"{name}","lcsc":"C1","allowOverlap":1,"noConnect":[{unused}],{body}}}"#
            ));
        }
        let mut traces = vec![];
        for _ in 0..roll(pins.len() * 2 + 1) {
            // Few hubs give rails and buses, the rest gives short nets.
            let a = &pins[if roll(2) == 0 {
                roll(pins.len().min(6))
            } else {
                roll(pins.len())
            }];
            let b = &pins[roll(pins.len())];
            if a != b {
                traces.push(format!(
                    r#"{{"from":".{} > .pin{}","to":".{} > .pin{}"}}"#,
                    a.0, a.1, b.0, b.1
                ));
            }
        }
        let spec = format!(
            r#"{{"widthMm":100,"heightMm":100,"components":[{}],"traces":[{}]}}"#,
            parts.join(","),
            traces.join(",")
        );
        let b = board(&spec);
        if let Some(folder) = std::env::var_os("T3_PCB_RANDOM_SPECS") {
            std::fs::write(
                std::path::Path::new(&folder).join(format!("seed{seed}.json")),
                &spec,
            )
            .unwrap();
        }
        let (d, _) = check(&format!("seed {seed}"), &b);
        let found = collisions(&d);
        if !found.is_empty() {
            crowded.push((seed, found));
        }
        // The plain drawing is the safety net, so it must hold on its own.
        let plain = place::build(&b, true);
        assert!(
            matches_board(&b, &plain),
            "seed {seed}: {:#?}",
            differences(&b, &plain)
        );
    }
    assert!(crowded.is_empty(), "{} sheets: {crowded:#?}", crowded.len());
}
