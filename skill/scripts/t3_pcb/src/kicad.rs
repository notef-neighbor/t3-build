//! KiCad 7 board and schematic syntax, with embedded symbols and net labels.
use crate::{board::*, json::quote as q, Result};
use std::{fmt::Write, fs, path::Path};
fn uid(n: usize) -> String {
    format!("00000000-0000-4000-8000-{n:012x}")
}
// Keep placed pads and reusable footprint geometry identical.
fn pads(s: &mut String, b: &Board, c: &Part, placed: bool) {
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
        let net = if placed && p.net != 0 {
            format!(" (net {} {})", p.net, q(&format!("/{}", b.nets[p.net])))
        } else {
            String::new()
        };
        writeln!(s,r#"  (pad "{num}" {kind} (at {:.6} {:.6} {}) (size {} {}){drill} (layers {layers}){net})"#,p.local.0,-p.local.1,if placed {c.rot}else{0.},p.size.0,p.size.1).unwrap();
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
        pads(&mut footprint, b, c, false);
        footprint.push_str(")\n");
        fs::write(pretty.join(format!("{}.kicad_mod", c.footprint)), footprint)?;
    }
    fs::write(
        out.join("T3.kicad_sym"),
        format!(
            "(kicad_symbol_lib (version 20220914) (generator t3_pcb)\n{})\n",
            symbols.replace("(symbol \"T3:", "(symbol \"")
        ),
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
pub(crate) fn pcb(b: &Board) -> String {
    let mut s = String::from(
        r#"(kicad_pcb (version 20221018) (generator t3_pcb)
 (general (thickness 1.6)) (paper "A4")
 (layers (0 "F.Cu" signal) (31 "B.Cu" signal)
 (34 "B.Paste" user) (35 "F.Paste" user) (36 "B.SilkS" user "B.Silkscreen") (37 "F.SilkS" user "F.Silkscreen")
 (38 "B.Mask" user) (39 "F.Mask" user) (44 "Edge.Cuts" user) (47 "F.CrtYd" user "F.Courtyard") (48 "B.Fab" user) (49 "F.Fab" user))
 (setup (pad_to_mask_clearance 0.05))
"#,
    );
    for (net, name) in b.nets.iter().enumerate() {
        writeln!(
            s,
            " (net {net} {})",
            if net == 0 {
                q("")
            } else {
                q(&format!("/{name}"))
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
  (fp_text value {} (at 0 0) (layer "F.Fab") hide (effects (font (size 1 1) (thickness 0.15))))"#,c.name,pos.0,-pos.1,-c.rot,q(&c.value)).unwrap();
        pads(&mut s, b, c, true);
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
fn schematic(b: &Board, lib: &mut String) -> String {
    let root = uid(1);
    let mut sheet = String::new();
    let mut y = 25.4;
    let mut col = 0;
    let max_pins = b.parts.iter().map(|c| c.pads.len()).max().unwrap_or(0);
    let height = (max_pins as f64 * 2.54 + 60.).max(210.);
    for (i, c) in b.parts.iter().enumerate().filter(|(_, p)| !p.hole()) {
        let id = uid(i + 2);
        let name = &c.name;
        let h = 2.54 * (c.pads.len() + 1) as f64;
        if y + h > height - 12. {
            col += 1;
            y = 25.4;
        }
        let x = 30.48 + col as f64 * 68.58;
        let lib_id = format!("T3:{name}");
        let font = "(effects (font (size 1.27 1.27)))";
        writeln!(lib,r#"  (symbol "{lib_id}" (pin_names (offset 0.508)) (in_bom yes) (on_board yes)
   (property "Reference" "U" (id 0) (at 0 5.08 0) {font})
   (property "Value" {} (id 1) (at 0 2.54 0) {font})
   (symbol "{name}_0_1" (rectangle (start -10.16 0) (end 10.16 -{h:.4}) (stroke (width 0.254) (type default)) (fill (type background))))
   (symbol "{name}_1_1""#,q(&c.value)).unwrap();
        writeln!(sheet,r#" (symbol (lib_id "{lib_id}") (at {x:.4} {y:.4} 0) (unit 1) (in_bom yes) (on_board yes) (uuid {id})
  (property "Reference" "{name}" (id 0) (at {x:.4} {:.4} 0) {font})
  (property "Value" {} (id 1) (at {x:.4} {:.4} 0) {font})
  (property "Footprint" "T3:{}" (id 2) (at {x:.4} {y:.4} 0) (effects (font (size 1 1)) hide))"#,y-5.08,q(&c.value),y-2.54,c.footprint).unwrap();
        let mut wires = String::new();
        for j in c.pads.clone() {
            let p = &b.pads[j];
            let dy = (j - c.pads.start + 1) as f64 * 2.54;
            let py = y + dy;
            let pin = if p.label.is_empty() { "~" } else { &p.label };
            writeln!(lib,r#"    (pin passive line (at 15.24 -{dy:.4} 180) (length 5.08) (name {} {font}) (number "{}" {font}))"#,q(pin),p.num).unwrap();
            writeln!(sheet, r#"  (pin "{}" (uuid {}))"#, p.num, uid(10000 + j)).unwrap();
            if p.no_connect {
                writeln!(
                    wires,
                    r#" (no_connect (at {:.4} {py:.4}) (uuid {}))"#,
                    x + 15.24,
                    uid(40000 + j)
                )
                .unwrap();
            } else if p.net != 0 {
                writeln!(wires,r#" (wire (pts (xy {:.4} {py:.4}) (xy {:.4} {py:.4})) (stroke (width 0) (type default)) (uuid {}))
 (label {} (at {:.4} {py:.4} 0) (effects (font (size 1.1 1.1)) (justify left bottom)) (uuid {}))"#,x+15.24,x+20.32,uid(20000+j),q(&b.nets[p.net]),x+20.32,uid(30000+j)).unwrap()
            }
        }
        lib.push_str("   ))\n");
        writeln!(
            sheet,
            r#"  (instances (project "{}" (path "/{root}" (reference "{name}") (unit 1)))))
{wires}"#,
            b.name
        )
        .unwrap();
        y += h + 12.7;
    }
    let width = (297_f64).max((col + 1) as f64 * 68.58 + 30.);
    format!(
        r#"(kicad_sch (version 20230121) (generator t3_pcb)
 (uuid {root}) (paper "User" {width:.4} {height:.4})
 (lib_symbols
{lib} )
{sheet} (sheet_instances (path "/" (page "1")))
)
"#
    )
}
pub fn write(b: &Board, out: &Path) -> Result<()> {
    fs::create_dir_all(out)?;
    let base = out.join(&b.name);
    fs::write(base.with_extension("kicad_pcb"), pcb(b))?;
    let mut symbols = String::new();
    fs::write(base.with_extension("kicad_sch"), schematic(b, &mut symbols))?;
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
