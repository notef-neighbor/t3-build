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
    let mut s=format!("G04 t3-pcb {name}*\n%FSLAX46Y46*%\n%MOMM*%\n%LPD*%\n%ADD10C,{WIDTH}*%\n%ADD11C,{VIA}*%\n%ADD12C,1.700*%\n%ADD13C,1.800*%\n%ADD14C,0.100*%\n%ADD15C,0.150*%\n");
    let mask = name.ends_with("Mask");
    if mask {
        for (i, p) in b.pads.iter().filter(|p| p.hole()).enumerate() {
            writeln!(s, "%ADD{}C,{:.6}*%", 16 + i, p.drill + 0.1).unwrap();
        }
    }
    s.push_str("G01*\nD14*\n");
    let back = name.starts_with('B');
    if name == "Edge_Cuts" {
        let points = [(0., 0.), (b.w, 0.), (b.w, b.h), (0., b.h), (0., 0.)];
        for w in points.windows(2) {
            line(&mut s, w[0], w[1])
        }
    } else if name == "F_SilkScreen" {
        s.push_str("D15*\n");
        for (label, pos) in &b.silk {
            lettering(&mut s, label, *pos)
        }
    } else if name == "F_Fab" {
        for p in &b.pads {
            rect(&mut s, p, 0., false)
        }
    } else if !name.ends_with("SilkScreen") {
        if mask {
            for (i, p) in b.pads.iter().filter(|p| p.hole()).enumerate() {
                writeln!(s, "D{}*\n{}D03*", 16 + i, xy(p.at)).unwrap();
            }
        }
        let paste = name.ends_with("Paste");
        if !back {
            for p in b.pads.iter().filter(|p| p.drill == 0.) {
                rect(&mut s, p, if mask { 0.05 } else { 0. }, true)
            }
        }
        if !paste {
            s.push_str(if mask { "D13*\n" } else { "D12*\n" });
            for p in b.pads.iter().filter(|p| p.drill > 0. && !p.hole()) {
                writeln!(s, "{}D03*", xy(p.at)).unwrap()
            }
        }
        if name.ends_with("Cu") {
            s.push_str("D10*\n");
            for (a, z, _) in b.segments().filter(|(a, _, _)| a.back == back) {
                line(&mut s, a.at, z.at)
            }
            s.push_str("D11*\n");
            for (pos, _) in &b.vias {
                writeln!(s, "{}D03*", xy(*pos)).unwrap()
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
        r#"{{"Header":{{"GenerationSoftware":{{"Vendor":"T3 Build","Application":"t3-pcb","Version":"0.1.0"}}}},"GeneralSpecs":{{"ProjectId":{{"Name":"{}","Revision":"1"}},"Size":{{"X":{},"Y":{}}},"LayerNumber":2,"BoardThickness":1.6}},"FilesAttributes":[{}]}}"#,
        b.name,
        b.w,
        b.h,
        attrs.join(",")
    );
    fs::write(out.join("Gerber_job.gbrjob"), job)?;
    names.push("Gerber_job.gbrjob".into());
    Ok(names)
}
