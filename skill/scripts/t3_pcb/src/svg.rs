//! Copper preview and the schematic as SVG.
use crate::schematic::{mm, Align, Kind, Prim, Schematic, Text, F, TITLE_MM};
use crate::{board::*, Result};
use std::{fmt::Write, fs, path::Path};
fn escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}
fn layout(b: &Board) -> String {
    let (w, h) = (b.w, b.h);
    let mut s = format!(
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="-1 -1 {} {}" width="1080" height="{:.0}">
<title>{} • {} × {} mm</title>
<defs><linearGradient id="mask" x2="1" y2="1"><stop stop-color="#10433d"/><stop offset="1" stop-color="#071e26"/></linearGradient>
<linearGradient id="au" x2="0" y2="1"><stop stop-color="#fff0af"/><stop offset="1" stop-color="#eca537"/></linearGradient></defs>
<rect width="{w}" height="{h}" fill="url(#mask)" stroke="#65dbbe" stroke-width=".12"/>
<g transform="translate(0 {h}) scale(1 -1)" stroke-linecap="round">"##,
        w + 2.,
        h + 2.,
        1080. * (h + 2.) / (w + 2.),
        b.name,
        w,
        h
    );
    for (back, color) in [(true, "#459afe"), (false, "#ff625b")] {
        writeln!(s, r#"<g stroke="{color}">"#).unwrap();
        for (a, z, _, width) in b.segments().filter(|(a, _, _, _)| a.back == back) {
            writeln!(
                s,
                r#"<path stroke-width="{width:?}" d="M{:.6} {:.6} L{:.6} {:.6}"/>"#,
                a.at.0, a.at.1, z.at.0, z.at.1
            )
            .unwrap()
        }
        s.push_str("</g>\n")
    }
    for p in &b.pads {
        let (x, y) = p.at;
        let (w, h) = p.size;
        writeln!(
            s,
            r#"<g transform="translate({x:.6} {y:.6}) rotate({})"><title>{} {}</title>"#,
            p.angle,
            p.id,
            escape(&b.nets[p.net])
        )
        .unwrap();
        if !p.circle() {
            writeln!(
                s,
                r#"<rect x="{}" y="{}" width="{w}" height="{h}" fill="url(#au)"/>"#,
                -w / 2.,
                -h / 2.
            )
            .unwrap();
        }
        if p.drill > 0. {
            if !p.hole() && p.circle() {
                writeln!(s, r#"<circle r="{}" fill="url(#au)"/>"#, w / 2.).unwrap()
            }
            writeln!(
                s,
                r##"<circle r="{}" fill="#020b10" stroke="#90b7ac" stroke-width=".08"/>"##,
                p.drill / 2.
            )
            .unwrap();
        }
        s.push_str("</g>\n")
    }
    for c in &b.parts {
        if let Some((w, h)) = c.body {
            let (px, py) = c.pin_one(b);
            writeln!(
                s,
                r##"<g transform="translate({} {}) rotate({})"><title>{} {}</title>
<rect x="{}" y="{}" width="{w}" height="{h}" fill="none" stroke="#f0fff7" stroke-width=".09"/>
<circle class="pin-1" cx="{px}" cy="{py}" r=".14" fill="#ffffff"/></g>"##,
                c.at.0,
                c.at.1,
                c.rot,
                c.name,
                escape(&c.value),
                -w / 2.,
                -h / 2.
            )
            .unwrap();
        }
    }
    for ((x, y), _) in &b.vias {
        writeln!(s,r##"<circle cx="{x}" cy="{y}" r="{}" fill="#020b10" stroke="#ffe6a3" stroke-width="{}"/>"##,(VIA+DRILL)/4.,(VIA-DRILL)/2.).unwrap()
    }
    s.push_str(r##"</g><g fill="#f6ffff" font-family="monospace" font-size="1.16" font-weight="bold" text-anchor="middle">"##);
    for (label, (x, y)) in &b.silk {
        writeln!(s, r#"<text x="{x}" y="{}">{label}</text>"#, h - y + 0.38).unwrap()
    }
    s.push_str("</g></svg>");
    s
}
fn n(v: f64) -> String {
    let v = (v * 1e3).round() / 1e3;
    format!("{}", if v == 0. { 0. } else { v })
}
fn path(points: &[F]) -> String {
    let list: Vec<String> = points
        .iter()
        .map(|p| format!("{} {}", n(p.0), n(p.1)))
        .collect();
    format!("M{}", list.join("L"))
}
fn text(out: &mut String, class: &str, t: &Text) {
    let anchor = match t.align {
        Align::Start => "",
        Align::Middle => " text-anchor=\"middle\"",
        Align::End => " text-anchor=\"end\"",
    };
    let bold = if t.bold { " font-weight=\"bold\"" } else { "" };
    // A monospaced advance of 0.6 em stays inside the width reserved for the KiCad font.
    let size = if t.size == 1.27 {
        String::new()
    } else {
        format!(" font-size=\"{}\"", n(t.size * 1.42))
    };
    let place = if t.up {
        format!(
            "transform=\"translate({} {})rotate(-90)\"",
            n(t.at.0 + t.size * 0.48),
            n(t.at.1)
        )
    } else {
        format!("x=\"{}\" y=\"{}\"", n(t.at.0), n(t.at.1 + t.size * 0.48))
    };
    writeln!(
        out,
        "<text class=\"{class}\" {place}{size}{anchor}{bold}>{}</text>",
        escape(&t.s)
    )
    .unwrap();
}
fn title_block(d: &Schematic) -> String {
    let (w, h) = (d.paper.1, d.paper.2);
    let (x, y) = (w - 10. - TITLE_MM.0, h - 10. - TITLE_MM.1 + 8.);
    let mut s = format!(
        "<g class=\"frame\"><path d=\"M5 5H{}V{}H5ZM10 10H{}V{}H10ZM{x} {}V{y}H{}M{x} {}H{}M{x} {}H{}M{} {}V{}\"/></g>\n",
        w - 5., h - 5., w - 10., h - 10., h - 10., w - 10., y + 12., w - 10., y + 19., w - 10., x + 74., y + 19., h - 10.
    );
    let mut add = |words: &str, dx: f64, dy: f64, size: f64, bold: bool| {
        // Long board names shrink instead of leaving the block.
        let room = TITLE_MM.0 - dx - 2.;
        let mut t = Text::new(words, (x + dx, y + dy), size, Align::Start);
        t.size = size.min(room / t.width() * size);
        t.bold = bold;
        text(&mut s, "part", &t);
    };
    add(&d.title, 2.5, 6., 2.6, true);
    add(&d.comment, 2.5, 15.5, 1.5, false);
    add(
        &format!("T3 Build  /  t3-pcb {}", crate::VERSION),
        2.5,
        22.5,
        1.4,
        false,
    );
    add(&format!("{}  Rev 1.0", d.paper.0), 76.5, 22.5, 1.4, false);
    s
}
pub(crate) fn schematic(d: &Schematic) -> String {
    let (w, h) = (d.paper.1, d.paper.2);
    let mut s = format!(
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {0} {1}" width="{2}" height="{3}">
<title>{4}</title>
<style>.part{{fill:#153e5b}}.name{{fill:#0b5563}}.num{{fill:#a4262c}}.rail{{fill:#840000}}.net{{fill:#0b4f2c}}.head{{fill:#5b4b8a}}
path,circle,rect{{stroke-linecap:round;stroke-linejoin:round;fill:none}}.sym *{{stroke:#840000;stroke-width:.254}}.sym .body{{fill:#ffffc2}}.sym .solid{{fill:#840000}}.wire{{stroke:#008400;stroke-width:.2}}.dot{{fill:#008400}}.nc{{stroke:#153e5b;stroke-width:.2}}.box{{stroke:#5b4b8a;stroke-width:.18;stroke-dasharray:1.4 .9}}.frame path{{stroke:#7a2e2e;stroke-width:.18}}</style>
<rect width="{0}" height="{1}" style="fill:#fdfcf7"/>
"##,
        n(w),
        n(h),
        n((w * 4.).round()),
        n((h * 4.).round()),
        escape(&d.title)
    );
    s += "<g font-family=\"DejaVu Sans Mono,Menlo,Consolas,monospace\" font-size=\"1.8\">\n";
    s += &title_block(d);
    for (a, b) in &d.frames {
        let (a, b) = (mm(*a), mm(*b));
        writeln!(
            s,
            "<path class=\"box\" d=\"M{} {}H{}V{}H{}Z\"/>",
            n(a.0),
            n(a.1),
            n(b.0),
            n(b.1),
            n(a.0)
        )
        .unwrap();
    }
    let wires: String = d
        .wires
        .iter()
        .map(|(_, a, b)| path(&[mm(*a), mm(*b)]))
        .collect();
    writeln!(s, "<path class=\"wire\" d=\"{wires}\"/>").unwrap();
    for sym in &d.symbols {
        writeln!(
            s,
            "<g class=\"sym\"><title>{} {}</title>",
            escape(&sym.reference),
            escape(&sym.value)
        )
        .unwrap();
        let mut strokes = String::new();
        for g in &sym.graphics {
            let turn = |v: &[F]| v.iter().map(|p| sym.point(*p)).collect::<Vec<_>>();
            match g {
                Prim::Line(v) => strokes += &path(&turn(v)),
                Prim::Solid(v) => {
                    writeln!(s, "<path class=\"solid\" d=\"{}Z\"/>", path(&turn(v))).unwrap()
                }
                Prim::Body(a, b) => {
                    let (a, b) = (sym.point(*a), sym.point(*b));
                    writeln!(
                        s,
                        "<rect class=\"body\" x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\"/>",
                        n(a.0.min(b.0)),
                        n(a.1.min(b.1)),
                        n((a.0 - b.0).abs()),
                        n((a.1 - b.1).abs())
                    )
                    .unwrap()
                }
                Prim::Circle(c, r) => {
                    let c = sym.point(*c);
                    writeln!(
                        s,
                        "<circle cx=\"{}\" cy=\"{}\" r=\"{}\"/>",
                        n(c.0),
                        n(c.1),
                        n(*r)
                    )
                    .unwrap()
                }
                Prim::Arc(a, m, b) => {
                    let v = [sym.point(*a), sym.point(*m), sym.point(*b)];
                    let r = (v[0].0 - v[2].0).hypot(v[0].1 - v[2].1) / 2.;
                    let turn = (v[1].0 - v[0].0) * (v[2].1 - v[0].1)
                        - (v[1].1 - v[0].1) * (v[2].0 - v[0].0);
                    write!(
                        strokes,
                        "{}A{r} {r} 0 0 {} {} {}",
                        path(&v[..1]),
                        (turn > 0.) as u8,
                        n(v[2].0),
                        n(v[2].1),
                        r = n(r)
                    )
                    .unwrap()
                }
            }
        }
        for p in sym.pins.iter().filter(|p| p.length > 0.) {
            let (a, out) = (mm(sym.pin_at(p)), sym.pin_out(p));
            strokes += &path(&[
                a,
                (a.0 - out.0 as f64 * p.length, a.1 - out.1 as f64 * p.length),
            ]);
        }
        writeln!(s, "<path d=\"{strokes}\"/></g>").unwrap();
        if sym.pin_text {
            let gap = if sym.kind == Kind::Header { 1.9 } else { 0.762 };
            for p in &sym.pins {
                let (a, out) = (mm(sym.pin_at(p)), sym.pin_out(p));
                let (dx, dy) = (out.0 as f64, out.1 as f64);
                let inside = p.length + gap;
                let middle = p.length / 2.;
                let upright = out.0 == 0;
                let align = if out == (-1, 0) || out == (0, 1) {
                    Align::Start
                } else {
                    Align::End
                };
                let mut name =
                    Text::new(&p.name, (a.0 - dx * inside, a.1 - dy * inside), 1.27, align);
                let mut number = Text::new(
                    &p.number,
                    (a.0 - dx * middle, a.1 - dy * middle),
                    1.0,
                    Align::Middle,
                );
                name.up = upright;
                number.up = upright;
                let side = if upright {
                    &mut number.at.0
                } else {
                    &mut number.at.1
                };
                *side -= 0.75;
                if !p.name.is_empty() {
                    text(&mut s, "name", &name);
                }
                text(&mut s, "num", &number);
            }
        }
        let class = if sym.part.is_some() { "part" } else { "rail" };
        for t in sym.texts() {
            text(&mut s, class, t);
        }
    }
    for p in &d.junctions {
        let p = mm(*p);
        writeln!(
            s,
            "<circle class=\"dot\" cx=\"{}\" cy=\"{}\" r=\".5\" style=\"fill:#008400\"/>",
            n(p.0),
            n(p.1)
        )
        .unwrap();
    }
    for p in &d.no_connects {
        let (x, y) = mm(*p);
        let arm = 0.65;
        writeln!(
            s,
            "<path class=\"nc\" d=\"{}{}\"/>",
            path(&[(x - arm, y - arm), (x + arm, y + arm)]),
            path(&[(x - arm, y + arm), (x + arm, y - arm)])
        )
        .unwrap();
    }
    for l in &d.labels {
        text(&mut s, "net", &l.text());
    }
    for t in &d.texts {
        text(&mut s, "head", t);
    }
    s.push_str("</g></svg>\n");
    s
}
pub fn write(b: &Board, d: &Schematic, out: &Path) -> Result<()> {
    fs::write(out.join("pcb_layout.svg"), layout(b))?;
    fs::write(out.join("schematic.svg"), schematic(d))?;
    Ok(())
}
