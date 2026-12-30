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
fn schematic(b: &Board) -> String {
    let mut parts = String::new();
    let mut bottom = 0;
    let mut heights = [86; 3];
    for c in b.parts.iter().filter(|c| !c.hole()) {
        let col = (0..3).min_by_key(|&i| heights[i]).unwrap();
        let x = 32 + col * 380;
        let y = heights[col];
        let h = 32 * c.pads.len() + 22;
        heights[col] += h + 70;
        bottom = bottom.max(heights[col]);
        let value = if c.kind == "pinheader" {
            format!("1 × {}   /   2.54 mm", c.pads.len())
        } else {
            escape(&c.value)
        };
        writeln!(parts,r##"<g transform="translate({x} {y})">
<text font-weight="bold" font-size="17">{}</text><text x="118" fill="#406385">{value}</text>
<g transform="translate(0 14)"><rect x="0" y="0" width="150" height="{h}" rx="3" stroke="#20445c" stroke-width="2" fill="#fff"/>
<g transform="translate(24 {})" stroke="#153e5b" stroke-width="2.4" fill="none">"##,c.name,h/2).unwrap();
        parts.push_str(match c.kind.as_str(){
            "resistor"=>r#"<path d="M0 -26V-17L-7 -13L7 -7L-7 0L7 7L-7 13L0 17V26"/>"#,
            "capacitor"=>r#"<path d="M0 -26V-4M-12 -4H12M-12 4H12M0 4V26"/>"#,
            "mosfet"=>r#"<path d="M-11 0H-4M-4 -18V18M1 -18V-9M1 -5V5M1 9V18M1 -14H13V-29M1 14H13V29M1 0H13V14M6 -4L1 0L6 4"/>"#,
            "led"=>r#"<path d="M0 -26V-10M-10 -10H10M0 10V26M-10 10L0 -10L10 10ZM13 -3l8 -8h-5M15 5l8 -8h-5"/>"#,
            "diode"=>r#"<path d="M0 -26V-10M-10 -10H10M0 10V26M-10 10L0 -10L10 10Z"/>"#,
            _=>""
        });
        parts.push_str("</g>");
        for (i, p) in b.pads[c.pads.clone()].iter().enumerate() {
            let y = 27 + i * 32;
            if c.kind == "pinheader" {
                writeln!(parts,r##"<circle cx="23" cy="{y}" r="5" stroke="#153e5b" stroke-width="2" fill="none"/>"##).unwrap()
            }
            let net = if p.net == 0 { "NC" } else { &b.nets[p.net] };
            writeln!(parts,r##"<g transform="translate(0 {y})"><text x="139" y="5" text-anchor="end">{}  {}</text>
<path d="M150 0H173V-6H199" stroke="#087963" stroke-width="2" fill="none"/><circle cx="199" cy="-6" r="3" fill="#087963"/>
<text x="207" y="-1" fill="#087963" font-weight="bold">{}</text></g>"##,p.num,escape(&p.label),escape(net)).unwrap();
        }
        parts.push_str("</g></g>\n")
    }
    format!(
        r##"<svg xmlns="http://www.w3.org/2000/svg" width="1160" height="{bottom}" viewBox="0 0 1160 {bottom}">
<rect width="100%" height="100%" fill="#f4f8fa"/>
<g font-family="monospace" fill="#11344c" font-size="14"><text x="32" y="40" font-size="22" font-weight="bold">{}</text>
<text x="1122" y="40" text-anchor="end">{} NETS   /   {} COMPONENTS</text>{parts}</g></svg>"##,
        b.name,
        b.nets.len() - 1,
        b.parts.iter().filter(|p| !p.hole()).count()
    )
}
pub fn write(b: &Board, out: &Path) -> Result<()> {
    fs::write(out.join("pcb_layout.svg"), layout(b))?;
    fs::write(out.join("schematic.svg"), schematic(b))?;
    Ok(())
}
