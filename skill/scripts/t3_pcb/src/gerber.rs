//! RS-274X, metric 4.6 coordinates, positive images. Excellon uses explicit decimals.
use crate::{board::*, Result};
use std::{collections::BTreeMap, fmt::Write, fs, path::Path};

fn xy((x, y): XY) -> String {
    format!("X{}Y{}", (x * 1e6).round() as i64, (y * 1e6).round() as i64)
}
fn line(s: &mut String, a: XY, b: XY) {
    writeln!(s, "{}D02*\n{}D01*", xy(a), xy(b)).unwrap()
}
fn rect(s: &mut String, p: &Pad, extra: f64, fill: bool) {
    let (w, h) = (p.size.0 / 2. + extra, p.size.1 / 2. + extra);
    if fill {
        s.push_str("G36*\n")
    }
    for (i, point) in [(-w, -h), (w, -h), (w, h), (-w, h), (-w, -h)]
        .iter()
        .enumerate()
    {
        writeln!(
            s,
            "{}D0{}*",
            xy(transform(p.at, *point, p.angle)),
            if i == 0 { 2 } else { 1 }
        )
        .unwrap();
    }
    if fill {
        s.push_str("G37*\n")
    }
}
// Segment lettering for plotted artwork, independent of installed fonts.
fn glyph(c: char) -> &'static str {
    match c.to_ascii_uppercase() {
        'A' => "abcefg",
        'B' => "abcdgkl",
        'C' => "adef",
        'D' => "abcdkl",
        'E' => "adefg",
        'F' => "aefg",
        'G' => "acdef",
        'H' => "bcefg",
        'I' => "adkl",
        'J' => "bcde",
        'K' => "efij",
        'L' => "def",
        'M' => "bcefhi",
        'N' => "bcefhj",
        'O' | '0' => "abcdef",
        'P' => "abefg",
        'Q' => "abcdefj",
        'R' => "abefgj",
        'S' | '5' => "acdfg",
        'T' => "akl",
        'U' => "bcdef",
        'V' => "efim",
        'W' => "bcefmj",
        'X' => "hijm",
        'Y' => "hil",
        'Z' => "adim",
        '1' => "bc",
        '2' => "abdeg",
        '3' => "abcdg",
        '4' => "bcfg",
        '6' => "acdefg",
        '7' => "abc",
        '8' => "abcdefg",
        '9' => "abcdfg",
        '-' => "g",
        '_' => "d",
        _ => "",
    }
}
const CHAR: f64 = 0.9;
pub fn place_silk(b: &mut Board) {
    let mut occupied: Vec<_> = b.pads.iter().map(|p| (p.at, p.radius())).collect();
    for c in b.parts.iter().filter(|p| p.body.is_some()) {
        let (x, y) = c.courtyard(b);
        let (s, cos) = c.rot.to_radians().sin_cos();
        occupied.push((
            c.at,
            (x * cos.abs() + y * s.abs(), x * s.abs() + y * cos.abs()),
        ));
    }
    for c in b.parts.iter().filter(|p| !p.hole()) {
        let (x, y) = c.at;
        let half = CHAR * c.name.len() as f64 / 2.;
        'find: for n in 0..25 {
            let dy = 1.4 + n as f64 * 0.55;
            for pos in [
                (x, y + dy),
                (x, y - dy),
                (x + dy + half, y),
                (x - dy - half, y),
            ] {
                if pos.0 - half < 0.4 || pos.0 + half > b.w - 0.4 || pos.1 < 1. || pos.1 > b.h - 1.
                {
                    continue;
                }
                if occupied.iter().any(|&((u, v), (w, h))| {
                    (pos.0 - u).abs() < half + w + 0.25 && (pos.1 - v).abs() < 0.85 + h
                }) {
                    continue;
                }
                occupied.push((pos, (half, 0.55)));
                b.silk.push((c.name.clone(), pos));
                break 'find;
            }
        }
    }
}
fn lettering(s: &mut String, text: &str, (x, y): XY) {
    let segments = [
        (0, 2, 2, 2),
        (2, 2, 2, 1),
        (2, 1, 2, 0),
        (0, 0, 2, 0),
        (0, 0, 0, 1),
        (0, 1, 0, 2),
        (0, 1, 2, 1),
        (0, 2, 1, 1),
        (1, 1, 2, 2),
        (1, 1, 2, 0),
        (1, 2, 1, 1),
        (1, 1, 1, 0),
        (0, 0, 1, 1),
    ];
    for (i, c) in text.chars().enumerate() {
        let cx = x + (i as f64 - (text.len() as f64 - 1.) / 2.) * CHAR;
        let point = |u: i32, v: i32| (cx + (u - 1) as f64 * 0.29, y + (v - 1) as f64 * 0.5);
        for k in glyph(c).bytes() {
            let (a, b, c, d) = segments[(k - b'a') as usize];
            line(s, point(a, b), point(c, d));
        }
    }
}
fn layer(b: &Board, name: &str) -> String {
    let mut s = format!("G04 t3-pcb {name}*\n%FSLAX46Y46*%\n%MOMM*%\n%LPD*%\n");
    let back = name.starts_with('B');
    let mask = name.ends_with("Mask");
    let paste = name.ends_with("Paste");
    let copper = name.ends_with("Cu");
    let extra = if mask { 0.05 } else { 0. };
    // Use deterministic aperture numbers and the same diameter on both layers.
    let mut apertures = BTreeMap::new();
    let mut add = |diameter: f64| {
        let next = 10 + apertures.len();
        *apertures.entry(diameter.to_bits()).or_insert(next)
    };
    if copper {
        for t in &b.traces {
            add(t.width);
        }
        if !b.vias.is_empty() {
            add(VIA);
        }
    }
    let pen = add(0.1);
    let silk = add(0.15);
    if mask || copper {
        for p in b.pads.iter().filter(|p| p.circle() && (mask || !p.hole())) {
            add(p.size.0 + 2. * extra);
        }
    }
    let mut codes: Vec<_> = apertures.iter().collect();
    codes.sort_by_key(|(_, code)| *code);
    for (&diameter, code) in codes {
        writeln!(s, "%ADD{code}C,{:?}*%", f64::from_bits(diameter)).unwrap();
    }
    let code = |diameter: f64| apertures[&diameter.to_bits()];
    writeln!(s, "G01*\nD{pen}*").unwrap();
    if name == "Edge_Cuts" {
        let points = [(0., 0.), (b.w, 0.), (b.w, b.h), (0., b.h), (0., 0.)];
        for w in points.windows(2) {
            line(&mut s, w[0], w[1]);
        }
    } else if matches!(name, "F_SilkScreen" | "F_Fab") {
        if name == "F_SilkScreen" {
            writeln!(s, "D{silk}*").unwrap();
            for (label, pos) in &b.silk {
                lettering(&mut s, label, *pos);
            }
        } else {
            for p in &b.pads {
                rect(&mut s, p, 0., false);
            }
        }
        for c in &b.parts {
            if let Some((w, h)) = c.body {
                let (x, y) = if name == "F_Fab" {
                    (w / 2., h / 2.)
                } else {
                    c.courtyard(b)
                };
                let corners = [(-x, -y), (x, -y), (x, y), (-x, y), (-x, -y)]
                    .map(|p| transform(c.at, p, c.rot));
                for edge in corners.windows(2) {
                    line(&mut s, edge[0], edge[1]);
                }
            }
        }
    } else if copper || mask || paste {
        for p in &b.pads {
            if (p.hole() && !mask) || (back && p.drill == 0.) || (paste && p.drill > 0.) {
                continue;
            }
            if p.circle() {
                writeln!(s, "D{}*\n{}D03*", code(p.size.0 + 2. * extra), xy(p.at)).unwrap();
            } else {
                rect(&mut s, p, extra, true);
            }
        }
        if copper {
            for t in &b.traces {
                let mut selected = false;
                for edge in t
                    .route
                    .windows(2)
                    .filter(|w| w[0].back == back && w[1].back == back)
                {
                    if !selected {
                        writeln!(s, "D{}*", code(t.width)).unwrap();
                        selected = true;
                    }
                    line(&mut s, edge[0].at, edge[1].at);
                }
            }
            if !b.vias.is_empty() {
                writeln!(s, "D{}*", code(VIA)).unwrap();
                for (pos, _) in &b.vias {
                    writeln!(s, "{}D03*", xy(*pos)).unwrap();
                }
            }
        }
    }
    s.push_str("M02*\n");
    s
}
fn drill(b: &Board, npth: bool) -> String {
    let mut tools: BTreeMap<u32, Vec<XY>> = BTreeMap::new();
    for p in b.pads.iter().filter(|p| p.drill > 0. && p.hole() == npth) {
        tools
            .entry((p.drill * 1e6).round() as u32)
            .or_default()
            .push(p.at);
    }
    if !npth && !b.vias.is_empty() {
        tools
            .entry((DRILL * 1e6) as u32)
            .or_default()
            .extend(b.vias.iter().map(|v| v.0));
    }
    let mut s = String::from("M48\nMETRIC,TZ\nG90\n");
    for (i, d) in tools.keys().enumerate() {
        writeln!(s, "T{:02}C{:.6}", i + 1, *d as f64 / 1e6).unwrap()
    }
    s.push_str("%\nG05\n");
    for (i, pts) in tools.values().enumerate() {
        writeln!(s, "T{:02}", i + 1).unwrap();
        for (x, y) in pts {
            writeln!(s, "X{x:.6}Y{y:.6}").unwrap()
        }
    }
    s.push_str("M30\n");
    s
}
pub fn write(b: &Board, out: &Path) -> Result<Vec<String>> {
    fs::create_dir_all(out)?;
    let mut names = vec![];
    let mut attrs = vec![];
    for (layer_id, func) in [
        ("F_Cu", "Copper,L1,Top"),
        ("B_Cu", "Copper,L2,Bot"),
        ("F_Mask", "Soldermask,Top"),
        ("B_Mask", "Soldermask,Bot"),
        ("F_Paste", "Paste,Top"),
        ("B_Paste", "Paste,Bot"),
        ("F_SilkScreen", "Legend,Top"),
        ("B_SilkScreen", "Legend,Bot"),
        ("Edge_Cuts", "Profile,NP"),
        ("F_Fab", "AssemblyDrawing,Top"),
    ] {
        let file = format!("{layer_id}.gbr");
        fs::write(out.join(&file), layer(b, layer_id))?;
        let polarity = if layer_id.ends_with("Mask") {
            "Negative"
        } else {
            "Positive"
        };
        attrs.push(format!(
            r#"{{"Path":"{file}","FileFunction":"{func}","FilePolarity":"{polarity}"}}"#
        ));
        names.push(file);
    }
    for (file, npth) in [("drill-L1-L2.drl", false), ("drill_npth.drl", true)] {
        fs::write(out.join(file), drill(b, npth))?;
        names.push(file.to_string());
    }
    let job = format!(
        r#"{{"Header":{{"GenerationSoftware":{{"Vendor":"T3 Build","Application":"t3-pcb","Version":"{}"}}}},"GeneralSpecs":{{"ProjectId":{{"Name":"{}","Revision":"1"}},"Size":{{"X":{},"Y":{}}},"LayerNumber":2,"BoardThickness":1.6}},"FilesAttributes":[{}]}}"#,
        crate::VERSION,
        b.name,
        b.w,
        b.h,
        attrs.join(",")
    );
    fs::write(out.join("Gerber_job.gbrjob"), job)?;
    names.push("Gerber_job.gbrjob".into());
    Ok(names)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn actual_apertures_and_kicad_widths() {
        let mut b=Board::read(crate::json::parse(r#"{
        "components":[{"name":"J1","type":"pinheader","pinCount":2,"pcbX":-6,"pcbRotation":90,"lcsc":"C124375"},
        {"name":"J2","type":"pinheader","pinCount":2,"pcbX":6,"pcbRotation":90,"lcsc":"C124375"}],
        "traces":[{"from":".J1 > .pin1","to":".J2 > .pin1","widthMm":0.15},
        {"from":".J1 > .pin2","to":".J2 > .pin2","widthMm":1.2}]}"#).unwrap()).unwrap();
        crate::router::route(&mut b);
        assert!(b.warnings.is_empty(), "{:?}", b.warnings);
        let g = layer(&b, "F_Cu");
        let k = crate::kicad::pcb(&b, &crate::schematic::build(&b));
        for (i, t) in b.traces.iter().enumerate() {
            let code = 10 + i;
            assert!(g.contains(&format!("%ADD{code}C,{}*%", t.width)));
            assert!(g.contains(&format!("D{code}*\n{}D02*", xy(b.pads[t.a].at))));
            assert!(k
                .lines()
                .any(|l| l.contains("(segment ") && l.contains(&format!("(width {})", t.width))));
        }
        assert_eq!(b.clearance, 0.15);
    }
}
