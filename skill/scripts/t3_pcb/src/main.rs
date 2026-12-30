mod board;
mod gerber;
mod json;
mod kicad;
mod router;
mod svg;

use board::*;
use json::quote as q;
use std::{env, fs, path::Path, time::Instant};
const VERSION: &str = "t3-pcb 0.1.0 (pure-rust)";
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
fn list(items: impl Iterator<Item = String>) -> String {
    format!("[{}]", items.collect::<Vec<_>>().join(","))
}
fn circuit(b: &Board) -> String {
    let mut records = vec![format!(
        r#"{{"type":"pcb_board","name":{},"width":{},"height":{},"layers":2}}"#,
        q(&b.name),
        b.w,
        b.h
    )];
    for part in &b.parts {
        let (x, y) = part.at;
        if part.hole() {
            records.push(format!(
                r#"{{"type":"pcb_hole","name":{},"x":{x},"y":{y},"hole_diameter":{}}}"#,
                q(&part.name),
                b.pads[part.pads.start].drill
            ));
            continue;
        }
        let ftype = if part.kind == "pinheader" {
            "simple_pin_header"
        } else {
            &part.kind
        };
        records.push(format!(r#"{{"type":"source_component","name":{},"ftype":{},"value":{},"footprint":{},"pin_count":{},"supplier_part_numbers":{{"jlcpcb":[{}]}},"x":{x},"y":{y},"rotation":{}}}"#,q(&part.name),q(ftype),q(&part.value),q(&part.footprint),part.pads.len(),q(&part.lcsc),part.rot));
        for p in &b.pads[part.pads.clone()] {
            let id = q(&p.id);
            records.push(format!(
                r#"{{"type":"source_port","source_port_id":{id},"name":{},"pin_number":{}}}"#,
                q(&p.label),
                p.num
            ));
            records.push(format!(r#"{{"type":"pcb_port","pcb_port_id":{id},"source_port_id":{id},"x":{:.6},"y":{:.6},"size":[{},{}],"drill":{},"net":{}}}"#,p.at.0,p.at.1,p.size.0,p.size.1,p.drill,p.net));
        }
    }
    for (i, name) in b.nets.iter().enumerate().skip(1) {
        records.push(format!(
            r#"{{"type":"source_net","net":{i},"name":{},"pins":{}}}"#,
            q(name),
            list(b.pads.iter().filter(|p| p.net == i).map(|p| q(&p.id)))
        ));
    }
    for t in &b.traces {
        let ids = format!("[{},{}]", q(&b.pads[t.a].id), q(&b.pads[t.b].id));
        let net = b.pads[t.a].net;
        records.push(format!(
            r#"{{"type":"source_trace","connected_source_port_ids":{ids},"net":{net}}}"#
        ));
        if !t.route.is_empty() {
            let route = list(t.route.iter().map(|p| {
                format!(
                    r#"{{"x":{},"y":{},"layer":"{}","width":{WIDTH}}}"#,
                    p.at.0,
                    p.at.1,
                    if p.back { "B.Cu" } else { "F.Cu" }
                )
            }));
            records.push(format!(
                r#"{{"type":"pcb_trace","connectsTo":{ids},"net":{net},"route":{route}}}"#
            ));
        }
    }
    for ((x, y), net) in &b.vias {
        records.push(format!(r#"{{"type":"pcb_via","x":{x},"y":{y},"net":{net},"outer_diameter":{VIA},"hole_diameter":{DRILL}}}"#));
    }
    for msg in &b.warnings {
        records.push(format!(r#"{{"type":"drc_warning","message":{}}}"#, q(msg)))
    }
    list(records.into_iter())
}
fn csv(b: &Board, out: &Path) -> Result<()> {
    let mut bom =
        String::from("\"Designator\",\"Comment\",\"Value\",\"Footprint\",\"JLCPCB Part #\"\r\n");
    let mut cpl = String::from("\"Designator\",\"Mid X\",\"Mid Y\",\"Layer\",\"Rotation\"\r\n");
    for part in b.parts.iter().filter(|p| !p.hole()) {
        for (i, v) in [
            &part.name,
            &part.kind,
            &part.value,
            &part.footprint,
            &part.lcsc,
        ]
        .iter()
        .enumerate()
        {
            if i > 0 {
                bom.push(',')
            }
            bom.push_str(&format!("\"{}\"", v.replace('"', "\"\"")));
        }
        bom.push_str("\r\n");
        cpl.push_str(&format!(
            "\"{}\",\"{:.4}mm\",\"{:.4}mm\",\"Top\",\"{}\"\r\n",
            part.name, part.at.0, part.at.1, part.rot
        ));
    }
    fs::write(out.join("bom_jlcpcb.csv"), bom)?;
    fs::write(out.join("cpl_jlcpcb.csv"), cpl)?;
    Ok(())
}
fn run() -> Result<()> {
    let start = Instant::now();
    let args: Vec<_> = env::args_os().collect();
    if args.len() == 2 && args[1] == "--version" {
        println!("{VERSION}");
        return Ok(());
    }
    if args.len() != 3 {
        return Err("usage: t3-pcb <board_spec.json> <output_mfg_dir>".into());
    }
    let input = fs::read_to_string(&args[1])?;
    let mut b = Board::read(json::parse(&input)?)?;
    router::route(&mut b);
    gerber::place_silk(&mut b);
    fs::create_dir_all(&args[2])?;
    let out = fs::canonicalize(&args[2])?;
    let gerbers = gerber::write(&b, &out.join("gerbers"))?;
    kicad::write(&b, &out.join("kicad"))?;
    svg::write(&b, &out)?;
    csv(&b, &out)?;
    fs::write(out.join("circuit.json"), circuit(&b))?;
    let path = |s: &str| q(&out.join(s).to_string_lossy());
    let mut files = vec![format!(
        r#""gerberFiles":{}"#,
        list(gerbers.iter().map(|s| path(&format!("gerbers/{s}"))))
    )];
    for (key, file) in [
        ("gerberDir", "gerbers"),
        ("bomCsv", "bom_jlcpcb.csv"),
        ("cplCsv", "cpl_jlcpcb.csv"),
        ("circuitJson", "circuit.json"),
        ("pcbSvg", "pcb_layout.svg"),
        ("schematicSvg", "schematic.svg"),
    ] {
        files.push(format!("{}:{}", q(key), path(file)));
    }
    for (key, ext) in [
        ("kicadPcb", "pcb"),
        ("kicadSch", "sch"),
        ("kicadPro", "pro"),
    ] {
        files.push(format!(
            "{}:{}",
            q(key),
            path(&format!("kicad/{}.kicad_{ext}", b.name))
        ));
    }
    let libs: std::collections::BTreeSet<_> = b
        .parts
        .iter()
        .map(|c| format!("kicad/T3.pretty/{}.kicad_mod", c.footprint))
        .chain(
            [
                "kicad/T3.kicad_sym",
                "kicad/sym-lib-table",
                "kicad/fp-lib-table",
            ]
            .iter()
            .map(|s| s.to_string()),
        )
        .collect();
    files.push(format!(
        r#""kicadLibraries":{}"#,
        list(libs.iter().map(|p| path(p)))
    ));
    let components = b.parts.iter().filter(|p| !p.hole()).count();
    let routed = b.traces.iter().filter(|t| !t.route.is_empty()).count();
    println!(
        r#"{{"ok":true,"engine":"t3-pcb (rust)","board":{},"sizeMm":[{},{}],"components":{components},"routedTraces":{routed},"vias":{},"drcWarnings":{},"files":{{{}}},"elapsedMs":{:.3}}}"#,
        q(&b.name),
        b.w,
        b.h,
        b.vias.len(),
        list(b.warnings.iter().map(|s| q(s))),
        files.join(","),
        start.elapsed().as_secs_f64() * 1000.
    );
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("t3-pcb: {e}");
        std::process::exit(1)
    }
}
