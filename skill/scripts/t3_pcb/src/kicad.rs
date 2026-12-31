//! KiCad 7 board and schematic syntax, with embedded symbols.
use crate::schematic::{mm, Align, Kind, PinType, Prim, Schematic, Symbol, Text, F, P};
use crate::{board::*, json::quote as q, Result};
use std::{collections::BTreeMap, fmt::Write, fs, path::Path};
fn uid(n: usize) -> String {
    format!("00000000-0000-4000-8000-{n:012x}")
}
// Keep placed pads and reusable footprint geometry identical.
fn pads(s: &mut String, b: &Board, c: &Part, names: Option<&Schematic>) {
    if let Some((w, h)) = c.body {
        let (x, y) = c.courtyard(b);
        let attr = if b.pads[c.pads.clone()].iter().any(|p| p.drill > 0.) {
            "through_hole"
        } else {
            "smd"
        };
        writeln!(s, "  (attr {attr})").unwrap();
        for (layer, dx, dy, width) in [
            ("F.Fab", w / 2., h / 2., 0.1),
            ("F.CrtYd", x, y, 0.05),
            ("F.SilkS", x, y, 0.12),
        ] {
            writeln!(s,r#"  (fp_rect (start {} {}) (end {dx} {dy}) (stroke (width {width}) (type default)) (fill none) (layer "{layer}"))"#,-dx,-dy).unwrap();
        }
        let (px, py) = c.pin_one(b);
        writeln!(s,r#"  (fp_circle (center {px} {}) (end {} {}) (stroke (width 0.1) (type default)) (fill solid) (layer "F.Fab"))"#,-py,px+0.12,-py).unwrap();
    }
    for p in &b.pads[c.pads.clone()] {
        let (num, kind, layers) = if p.hole() {
            ("".into(), "np_thru_hole circle", r#""*.Cu" "*.Mask""#)
        } else if p.drill > 0. {
            (
                p.num.to_string(),
                if p.circle() {
                    "thru_hole circle"
                } else {
                    "thru_hole rect"
                },
                r#""*.Cu" "*.Mask""#,
            )
        } else {
            (
                p.num.to_string(),
                "smd rect",
                r#""F.Cu" "F.Paste" "F.Mask""#,
            )
        };
        let drill = if p.drill > 0. {
            format!(" (drill {})", p.drill)
        } else {
            String::new()
        };
        let net = match names {
            Some(d) if p.net != 0 => {
                format!(" (net {} {})", p.net, q(&d.nets[p.net].kicad_name()))
            }
            _ => String::new(),
        };
        writeln!(s,r#"  (pad "{num}" {kind} (at {:.6} {:.6} {}) (size {} {}){drill} (layers {layers}){net})"#,p.local.0,-p.local.1,if names.is_some() {c.rot}else{0.},p.size.0,p.size.1).unwrap();
    }
}
fn libraries(b: &Board, out: &Path, symbols: &str) -> Result<()> {
    let pretty = out.join("T3.pretty");
    fs::create_dir_all(&pretty)?;
    for c in &b.parts {
        let mut footprint = format!(
            r#"(footprint "{}" (version 20221018) (generator t3_pcb) (layer "F.Cu")
 (fp_text reference "REF**" (at 0 {}) (layer "F.SilkS") (effects (font (size 0.85 0.65) (thickness 0.13))))
 (fp_text value "{}" (at 0 0) (layer "F.Fab") hide (effects (font (size 1 1) (thickness 0.15))))
"#,
            c.footprint,
            if c.body.is_some() {
                -c.courtyard(b).1 - 1.
            } else {
                -2.
            },
            c.footprint
        );
        pads(&mut footprint, b, c, None);
        footprint.push_str(")\n");
        fs::write(pretty.join(format!("{}.kicad_mod", c.footprint)), footprint)?;
    }
    fs::write(
        out.join("T3.kicad_sym"),
        format!("(kicad_symbol_lib (version 20220914) (generator t3_pcb)\n{symbols})\n"),
    )?;
    for (table, uri) in [("fp", "T3.pretty"), ("sym", "T3.kicad_sym")] {
        let path = out.join(format!("{table}-lib-table"));
        let contents = format!(
            r#"({table}_lib_table
  (lib (name "T3")(type "KiCad")(uri "${{KIPRJMOD}}/{uri}")(options "")(descr "Generated T3 Build parts"))
)
"#
        );
        if !path.exists() {
            fs::write(path, contents)?;
        }
    }
    Ok(())
}
pub(crate) fn pcb(b: &Board, d: &Schematic) -> String {
    let mut s = String::from(
        r#"(kicad_pcb (version 20221018) (generator t3_pcb)
 (general (thickness 1.6)) (paper "A4")
 (layers (0 "F.Cu" signal) (31 "B.Cu" signal)
 (34 "B.Paste" user) (35 "F.Paste" user) (36 "B.SilkS" user "B.Silkscreen") (37 "F.SilkS" user "F.Silkscreen")
 (38 "B.Mask" user) (39 "F.Mask" user) (44 "Edge.Cuts" user) (47 "F.CrtYd" user "F.Courtyard") (48 "B.Fab" user) (49 "F.Fab" user))
 (setup (pad_to_mask_clearance 0.05))
"#,
    );
    for (net, name) in d.nets.iter().enumerate() {
        writeln!(
            s,
            " (net {net} {})",
            if net == 0 {
                q("")
            } else {
                q(&name.kicad_name())
            }
        )
        .unwrap()
    }
    writeln!(s,r#" (gr_rect (start 0 0) (end {} {}) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts"))"#,b.w,b.h).unwrap();
    for (i, c) in b.parts.iter().enumerate() {
        writeln!(
            s,
            r#" (footprint "T3:{}" (layer "F.Cu") (tstamp {}) (at {:.6} {:.6} {})"#,
            c.footprint,
            uid(i + 2),
            c.at.0,
            b.h - c.at.1,
            c.rot
        )
        .unwrap();
        if !c.hole() {
            writeln!(s, r#"  (path "/{}")"#, uid(i + 2)).unwrap()
        } else {
            s.push_str("  (attr board_only exclude_from_pos_files exclude_from_bom)\n");
        }
        let (pos, hide) = match b.silk.iter().find(|(v, _)| *v == c.name) {
            Some((_, (x, y))) => (transform((0., 0.), (x - c.at.0, y - c.at.1), -c.rot), ""),
            None => ((0., 0.), "hide"),
        };
        writeln!(s,r#"  (fp_text reference "{}" (at {:.6} {:.6} {}) (layer "F.SilkS") {hide} (effects (font (size 0.85 0.65) (thickness 0.13))))
  (fp_text value {} (at 0 0) (layer "F.Fab") hide (effects (font (size 1 1) (thickness 0.15))))"#,c.name,pos.0,-pos.1,-c.rot,q(&crate::schematic::display_value(c))).unwrap();
        pads(&mut s, b, c, Some(d));
        s.push_str(" )\n");
    }
    for (a, z, net, width) in b.segments() {
        writeln!(s,r#" (segment (start {:.6} {:.6}) (end {:.6} {:.6}) (width {width:?}) (layer "{}") (net {net}))"#,a.at.0,b.h-a.at.1,z.at.0,b.h-z.at.1,if a.back{"B.Cu"}else{"F.Cu"}).unwrap();
    }
    for ((x, y), net) in &b.vias {
        writeln!(s,r#" (via (at {x:.6} {:.6}) (size {VIA}) (drill {DRILL}) (layers "F.Cu" "B.Cu") (net {net}))"#,b.h-y).unwrap()
    }
    s.push_str(")\n");
    s
}
/// Millimetres without trailing zeros or a negative zero.
fn n(v: f64) -> String {
    let v = (v * 1e4).round() / 1e4;
    format!("{}", if v == 0. { 0. } else { v })
}
fn at(p: P) -> String {
    let (x, y) = mm(p);
    format!("{} {}", n(x), n(y))
}
// Symbol definitions have Y pointing up, unlike the sheet.
fn up(v: F) -> String {
    format!("{} {}", n(v.0), n(-v.1))
}
fn font(t: &Text, mirrored: bool) -> String {
    let side = match (t.align, mirrored) {
        (Align::Middle, _) => "",
        (Align::Start, false) | (Align::End, true) => " (justify left)",
        _ => " (justify right)",
    };
    let bold = if t.bold { " bold" } else { "" };
    format!("(effects (font (size {0} {0}){bold}){side})", n(t.size))
}
/// KiCad turns fields together with their symbol. Undo it so that every text reads left to right.
fn field(s: &Symbol, name: &str, value: &str, text: Option<&Text>) -> String {
    let Some(text) = text else {
        let p = at(s.at);
        return format!(
            "  (property {} {} (at {p} 0) (effects (font (size 1.27 1.27)) hide))\n",
            q(name),
            q(value)
        );
    };
    let mut text = text.clone();
    let turned = s.rot % 180 != 0;
    if turned && text.align != Align::Middle {
        let half = text.width() / 2.;
        text.at.0 += if text.align == Align::Start {
            half
        } else {
            -half
        };
        text.align = Align::Middle;
    }
    format!(
        "  (property {} {} (at {} {} {}) {})\n",
        q(name),
        q(value),
        n(text.at.0),
        n(text.at.1),
        if turned { 90 } else { 0 },
        font(&text, s.rot == 180)
    )
}
fn definition(s: &Symbol, id: &str) -> String {
    let base = s.lib.split_once(':').unwrap().1;
    let small = "(effects (font (size 1.27 1.27)))";
    let hidden = "(effects (font (size 1.27 1.27)) hide)";
    let (prefix, options) = match s.kind {
        Kind::Resistor => ("R", "(pin_numbers hide) (pin_names (offset 0) hide)"),
        Kind::Capacitor => ("C", "(pin_numbers hide) (pin_names (offset 0) hide)"),
        Kind::Inductor => ("L", "(pin_numbers hide) (pin_names (offset 0) hide)"),
        Kind::Diode | Kind::Led => ("D", "(pin_numbers hide) (pin_names (offset 0) hide)"),
        Kind::Mosfet => ("Q", "(pin_numbers hide) (pin_names (offset 0) hide)"),
        Kind::Switch => ("SW", "(pin_numbers hide) (pin_names (offset 0) hide)"),
        Kind::Header => ("J", "(pin_names (offset 1.9))"),
        Kind::Ic => ("U", "(pin_names (offset 0.762))"),
        Kind::Power | Kind::Ground => ("#PWR", "(power) (pin_names (offset 0))"),
        Kind::Flag => (
            "#FLG",
            "(power) (pin_numbers hide) (pin_names (offset 0) hide)",
        ),
    };
    let mut d = format!(
        r#"  (symbol {} {options} (in_bom yes) (on_board yes)
   (property "Reference" "{prefix}" (at 0 2.54 0) {})
   (property "Value" {} (at 0 -2.54 0) {small})
   (property "Footprint" "" (at 0 0 0) {hidden})
   (property "Datasheet" "" (at 0 0 0) {hidden})
   (symbol {}
"#,
        q(id),
        if prefix.starts_with('#') {
            hidden
        } else {
            small
        },
        q(if s.part.is_some() && !s.lib.starts_with("T3:") {
            base
        } else {
            &s.value
        }),
        q(&format!("{base}_0_1"))
    );
    let stroke = "(stroke (width 0.254) (type default))";
    for g in &s.graphics {
        let points = |v: &[F]| {
            v.iter()
                .map(|p| format!("(xy {})", up(*p)))
                .collect::<Vec<_>>()
                .join(" ")
        };
        match g {
            Prim::Line(v) => writeln!(
                d,
                "    (polyline (pts {}) {stroke} (fill (type none)))",
                points(v)
            ),
            Prim::Solid(v) => {
                let mut v = v.clone();
                v.push(v[0]);
                writeln!(
                    d,
                    "    (polyline (pts {}) {stroke} (fill (type outline)))",
                    points(&v)
                )
            }
            Prim::Body(a, b) => writeln!(
                d,
                "    (rectangle (start {}) (end {}) {stroke} (fill (type background)))",
                up(*a),
                up(*b)
            ),
            Prim::Circle(c, r) => writeln!(
                d,
                "    (circle (center {}) (radius {}) {stroke} (fill (type none)))",
                up(*c),
                n(*r)
            ),
            Prim::Arc(a, m, b) => writeln!(
                d,
                "    (arc (start {}) (mid {}) (end {}) {stroke} (fill (type none)))",
                up(*a),
                up(*m),
                up(*b)
            ),
        }
        .unwrap();
    }
    writeln!(d, "   )\n   (symbol {}", q(&format!("{base}_1_1"))).unwrap();
    for p in &s.pins {
        let ty = match p.ty {
            PinType::Passive => "passive",
            PinType::Input => "input",
            PinType::Output => "output",
            PinType::Bidirectional => "bidirectional",
            PinType::PowerIn => "power_in",
            PinType::PowerOut => "power_out",
        };
        // The angle runs from the connection point to the body.
        let angle = match p.out {
            (-1, 0) => 0,
            (1, 0) => 180,
            (0, 1) => 90,
            _ => 270,
        };
        let hide = if matches!(s.kind, Kind::Power | Kind::Ground) {
            " hide"
        } else {
            ""
        };
        writeln!(
            d,
            "    (pin {ty} line (at {} {angle}) (length {}){hide} (name {} {small}) (number {} {small}))",
            up(mm(p.at)),
            n(p.length),
            q(if p.name.is_empty() { "~" } else { &p.name }),
            q(&p.number)
        )
        .unwrap();
    }
    d.push_str("   )\n  )\n");
    d
}
/// The sheet, and the same symbols as a library.
pub(crate) fn schematic(b: &Board, d: &Schematic) -> (String, String) {
    let root = uid(1);
    let mut serial = 100_000;
    let mut next = || {
        serial += 1;
        uid(serial)
    };
    let kinds: BTreeMap<&str, &Symbol> = d.symbols.iter().map(|s| (s.lib.as_str(), s)).collect();
    let embedded: String = kinds.iter().map(|(id, s)| definition(s, id)).collect();
    let own = kinds.keys().any(|id| id.starts_with("T3:"));
    let library = kinds
        .iter()
        .filter(|(id, _)| !own || id.starts_with("T3:"))
        .map(|(id, s)| definition(s, id.split_once(':').unwrap().1))
        .collect();

    let mut sheet = String::new();
    for p in &d.junctions {
        writeln!(
            sheet,
            " (junction (at {}) (diameter 0) (color 0 0 0 0) (uuid {}))",
            at(*p),
            next()
        )
        .unwrap();
    }
    for p in &d.no_connects {
        writeln!(sheet, " (no_connect (at {}) (uuid {}))", at(*p), next()).unwrap();
    }
    for (_, p, r) in &d.wires {
        writeln!(
            sheet,
            " (wire (pts (xy {}) (xy {})) (stroke (width 0) (type default)) (uuid {}))",
            at(*p),
            at(*r),
            next()
        )
        .unwrap();
    }
    for (p, r) in &d.frames {
        let corners = [*p, (r.0, p.1), *r, (p.0, r.1), *p].map(|c| format!("(xy {})", at(c)));
        writeln!(
            sheet,
            " (polyline (pts {}) (stroke (width 0) (type dash)) (uuid {}))",
            corners.join(" "),
            next()
        )
        .unwrap();
    }
    for t in &d.texts {
        writeln!(
            sheet,
            " (text {} (at {} {} 0) {} (uuid {}))",
            q(&t.s),
            n(t.at.0),
            n(t.at.1),
            font(t, false),
            next()
        )
        .unwrap();
    }
    for l in &d.labels {
        let side = if l.angle == 180 { "right" } else { "left" };
        writeln!(
            sheet,
            " (label {} (at {} {}) (effects (font (size 1.27 1.27)) (justify {side} bottom)) (uuid {}))",
            q(&l.name),
            at(l.at),
            l.angle,
            next()
        )
        .unwrap();
    }
    let mut marks = [0; 2];
    for s in &d.symbols {
        let (reference, id) = match s.part {
            Some(i) => (s.reference.clone(), uid(i + 2)),
            None => {
                let flag = s.kind == Kind::Flag;
                marks[flag as usize] += 1;
                let count = marks[flag as usize];
                (
                    format!("#{}{count:02}", if flag { "FLG" } else { "PWR" }),
                    next(),
                )
            }
        };
        let yes = |v: bool| if v { "yes" } else { "no" };
        writeln!(
            sheet,
            " (symbol (lib_id {}) (at {} {}) (unit 1) (in_bom yes) (on_board yes) (dnp {}) (uuid {id})",
            q(&s.lib),
            at(s.at),
            s.rot,
            yes(s.dnp)
        )
        .unwrap();
        sheet += &field(s, "Reference", &reference, s.reference_text.as_ref());
        sheet += &field(s, "Value", &s.value, s.value_text.as_ref());
        sheet += &field(s, "Footprint", &s.footprint, None);
        sheet += &field(s, "Datasheet", "~", None);
        if let Some(code) = s.part.map(|i| &b.parts[i].lcsc).filter(|c| !c.is_empty()) {
            sheet += &field(s, "LCSC", code, None);
        }
        for p in &s.pins {
            let id = p.pad.map_or_else(&mut next, |j| uid(10_000 + j));
            writeln!(sheet, "  (pin {} (uuid {id}))", q(&p.number)).unwrap();
        }
        writeln!(
            sheet,
            "  (instances (project {} (path \"/{root}\" (reference {}) (unit 1)))))",
            q(&b.name),
            q(&reference)
        )
        .unwrap();
    }
    let paper = if d.paper.0 == "User" {
        format!("(paper \"User\" {} {})", n(d.paper.1), n(d.paper.2))
    } else {
        format!("(paper {})", q(d.paper.0))
    };
    let text = format!(
        r#"(kicad_sch (version 20230121) (generator t3_pcb)
 (uuid {root}) {paper}
 (title_block (title {}) (rev "1.0") (company "T3 Build")
  (comment 1 {})
  (comment 2 "Generated by t3-pcb {}")
 )
 (lib_symbols
{embedded} )
{sheet} (sheet_instances (path "/" (page "1")))
)
"#,
        q(&d.title),
        q(&d.comment),
        crate::VERSION
    );
    (text, library)
}
pub fn write(b: &Board, d: &Schematic, out: &Path) -> Result<()> {
    fs::create_dir_all(out)?;
    let base = out.join(&b.name);
    fs::write(base.with_extension("kicad_pcb"), pcb(b, d))?;
    let (sheet, symbols) = schematic(b, d);
    fs::write(base.with_extension("kicad_sch"), sheet)?;
    libraries(b, out, &symbols)?;
    let clearance = b.clearance;
    let track = b.trace_width;
    let min_width = b
        .traces
        .iter()
        .map(|t| t.width)
        .fold(track.min(0.2), f64::min);
    fs::write(
        base.with_extension("kicad_pro"),
        format!(
            r#"{{"meta":{{"filename":"{}.kicad_pro","version":1}},"board":{{"design_settings":{{"rules":{{"min_clearance":{clearance},"min_track_width":{min_width},"min_hole_clearance":{clearance},"min_copper_edge_clearance":0.5}}}}}},"net_settings":{{"classes":[{{"name":"Default","clearance":{clearance},"track_width":{track},"via_diameter":0.65,"via_drill":0.3}}],"meta":{{"version":3}}}}}}"#,
            b.name
        ),
    )?;
    Ok(())
}
