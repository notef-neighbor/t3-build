mod board;
mod gerber;
mod json;
mod kicad;
mod router;
mod schematic;
mod svg;

use board::*;
use json::quote as q;
use json::Json;
use std::{env, fs, path::Path, time::Instant};
// Also compiled directly with rustc by the Python first-run installer.
const VERSION: &str = "0.2.2";
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
fn list(items: impl Iterator<Item = String>) -> String {
    format!("[{}]", items.collect::<Vec<_>>().join(","))
}
fn circuit(b: &Board) -> String {
    let mut records = vec![format!(
        r#"{{"type":"pcb_board","name":{},"width":{},"height":{},"layers":2,"version":"{VERSION}","gridMm":{},"clearanceMm":{},"traceWidthMm":{},"powerWidthMm":{}}}"#,
        q(&b.name),
        b.w,
        b.h,
        b.grid_step,
        b.clearance,
        b.trace_width,
        b.power_width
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
        let supplier = if part.lcsc.is_empty() {
            String::new()
        } else {
            q(&part.lcsc)
        };
        records.push(format!(r#"{{"type":"source_component","name":{},"ftype":{},"value":{},"footprint":{},"pin_count":{},"dnp":{},"supplier_part_numbers":{{"jlcpcb":[{supplier}]}},"x":{x},"y":{y},"rotation":{}}}"#,q(&part.name),q(ftype),q(&part.value),q(&part.footprint),part.pads.len(),part.dnp,part.rot));
        for p in &b.pads[part.pads.clone()] {
            let id = q(&p.id);
            records.push(format!(
                r#"{{"type":"source_port","source_port_id":{id},"name":{},"pin_number":{}}}"#,
                q(&p.label),
                p.num
            ));
            records.push(format!(r#"{{"type":"pcb_port","pcb_port_id":{id},"source_port_id":{id},"x":{:.6},"y":{:.6},"size":[{},{}],"drill":{},"net":{},"rotation":{},"no_connect":{}}}"#,p.at.0,p.at.1,p.size.0,p.size.1,p.drill,p.net,p.angle,p.no_connect));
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
        let width = t.width;
        let ids = format!("[{},{}]", q(&b.pads[t.a].id), q(&b.pads[t.b].id));
        let net = b.pads[t.a].net;
        records.push(format!(
            r#"{{"type":"source_trace","connected_source_port_ids":{ids},"net":{net},"widthMm":{width}}}"#
        ));
        if !t.route.is_empty() {
            let route = list(t.route.iter().map(|p| {
                format!(
                    r#"{{"x":{:.6},"y":{:.6},"layer":"{}","width":{width}}}"#,
                    p.at.0,
                    p.at.1,
                    if p.back { "B.Cu" } else { "F.Cu" }
                )
            }));
            records.push(format!(
                r#"{{"type":"pcb_trace","connectsTo":{ids},"net":{net},"widthMm":{width},"route":{route}}}"#
            ));
        }
    }
    for ((x, y), net) in &b.vias {
        records.push(format!(r#"{{"type":"pcb_via","x":{x:.6},"y":{y:.6},"net":{net},"outer_diameter":{VIA},"hole_diameter":{DRILL}}}"#));
    }
    for msg in &b.warnings {
        records.push(format!(r#"{{"type":"drc_warning","message":{}}}"#, q(msg)))
    }
    list(records.into_iter())
}
fn cell(v: &str) -> String {
    let prefix = if v.trim_start().starts_with(['=', '+', '-', '@']) {
        "'"
    } else {
        ""
    };
    format!("\"{prefix}{}\"", v.replace('"', "\"\""))
}
fn csv(b: &Board, out: &Path) -> Result<()> {
    let mut bom =
        String::from("\"Designator\",\"Comment\",\"Value\",\"Footprint\",\"JLCPCB Part #\"\r\n");
    let mut cpl = String::from("\"Designator\",\"Mid X\",\"Mid Y\",\"Layer\",\"Rotation\"\r\n");
    for part in b.parts.iter().filter(|p| !p.hole() && !p.dnp) {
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
            bom.push_str(&cell(v));
        }
        bom.push_str("\r\n");
        let fields = [
            part.name.clone(),
            format!("{:.4}mm", part.at.0),
            format!("{:.4}mm", part.at.1),
            "Top".into(),
            part.rot.to_string(),
        ];
        cpl.push_str(&fields.map(|s| cell(&s)).join(","));
        cpl.push_str("\r\n");
    }
    fs::write(out.join("bom_jlcpcb.csv"), bom)?;
    fs::write(out.join("cpl_jlcpcb.csv"), cpl)?;
    Ok(())
}
// The shared JSON reader represents true, false and null as Json::Other.
// Recover the two safety-sensitive flags from a numeric view of the same
// document. Leave strings, keys and all non-flag fields in the original tree.
fn parse_spec(input: &str) -> json::Result<Json> {
    let mut spec = json::parse(input)?;
    let flags = ["allowOverlap", "dnp"];
    let Json::Object(root) = &mut spec else {
        return Ok(spec);
    };
    let Some(Json::Array(parts)) = root.get_mut("components") else {
        return Ok(spec);
    };
    if !parts
        .iter()
        .any(|p| flags.iter().any(|key| p.get(key).is_some()))
    {
        return Ok(spec);
    }
    let mut view = input.as_bytes().to_vec();
    let mut quoted = false;
    let mut i = 0;
    while i < view.len() {
        match view[i] {
            b'\\' if quoted => i += 1,
            b'"' => quoted = !quoted,
            b't' if !quoted => view[i..i + 4].copy_from_slice(b"1   "),
            b'f' if !quoted => view[i..i + 5].copy_from_slice(b"0    "),
            _ => {}
        }
        i += 1;
    }
    let decoded = json::parse(std::str::from_utf8(&view).unwrap())?;
    for (part, decoded) in parts.iter_mut().zip(decoded.array("components")?) {
        let Json::Object(fields) = part else { continue };
        for key in flags {
            if let Some(value) = fields.get_mut(key) {
                match (&*value, decoded.get(key)) {
                    (Json::Other, Some(Json::Number(n))) => *value = Json::Number(*n),
                    _ => return Err(format!("{key} must be true or false")),
                }
            }
        }
    }
    Ok(spec)
}

fn run() -> Result<()> {
    let start = Instant::now();
    let args: Vec<_> = env::args_os().collect();
    if args.len() == 2 && args[1] == "--version" {
        println!("t3-pcb {VERSION} (pure-rust)");
        return Ok(());
    }
    if args.len() != 3 {
        return Err("usage: t3-pcb <board_spec.json> <output_mfg_dir>".into());
    }
    let input = fs::read_to_string(&args[1])?;
    let mut b = Board::read(parse_spec(&input)?)?;
    let route_start = Instant::now();
    router::route(&mut b);
    let routing_ms = route_start.elapsed().as_secs_f64() * 1000.;
    gerber::place_silk(&mut b);
    fs::create_dir_all(&args[2])?;
    let out = fs::canonicalize(&args[2])?;
    let gerbers = gerber::write(&b, &out.join("gerbers"))?;
    let drawing = schematic::build(&b);
    kicad::write(&b, &drawing, &out.join("kicad"))?;
    svg::write(&b, &drawing, &out)?;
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
        r#"{{"ok":true,"engine":"t3-pcb (rust)","version":"{VERSION}","routingMs":{routing_ms:.3},"gridMm":{},"clearanceMm":{},"nets":{},"traces":{},"board":{},"sizeMm":[{},{}],"components":{components},"routedTraces":{routed},"vias":{},"drcWarnings":{},"files":{{{}}},"elapsedMs":{:.3}}}"#,
        b.grid_step,
        b.clearance,
        b.nets.len() - 1,
        b.traces.len(),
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
