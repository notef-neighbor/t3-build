"""Files intended for the workshop. Mesh coordinates in millimetres except GLB (m)."""

from __future__ import annotations

import csv
import itertools
import math
import re
import unicodedata
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

import cadquery as cq
import numpy as np
import trimesh

from .geometry import matrix
from .plate_config import content_types, metadata
from .scene import (
    PROCESSES,
    exports_stl,
    face_text,
    is_manufactured,
    is_physical,
    is_printable,
    process_spec,
)

METHODS = {key: spec.labels for key, spec in PROCESSES.items()}
FILAMENTS = {"pla", "petg", "tpu", "abs", "asa", "nylon", "resin"}


def color(hex_):
    return tuple(bytes.fromhex(hex_[1:]))


def write_3mf(path, parts, settings):
    ns = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    root = ET.Element("model", {"xmlns": ns, "unit": "millimeter", "xml:lang": "en-US"})
    resources = ET.SubElement(root, "resources")
    bases = ET.SubElement(resources, "basematerials", id="1")
    build = ET.SubElement(root, "build")
    for i, (p, m) in enumerate(parts):
        ET.SubElement(
            bases,
            "base",
            name=p.material + " " + p.id,
            displaycolor=p.info.get("plateColor", p.color).upper() + "FF",
        )
        obj = ET.SubElement(
            resources, "object", id=str(i + 2), type="model", name=p.id, pid="1", pindex=str(i)
        )
        mesh = ET.SubElement(obj, "mesh")
        verts = ET.SubElement(mesh, "vertices")
        for x, y, z in m.vertices:
            ET.SubElement(verts, "vertex", x=f"{x:.9g}", y=f"{y:.9g}", z=f"{z:.9g}")
        faces = ET.SubElement(mesh, "triangles")
        for a, b, c in m.faces:
            ET.SubElement(faces, "triangle", v1=str(a), v2=str(b), v3=str(c))
        ET.SubElement(build, "item", objectid=str(i + 2))
    profile = metadata([p.info for p, _ in parts], settings["nozzle"], settings["embedSettings"])
    with ZipFile(path, "w", compression=ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", content_types(bool(profile)))
        for name, data in profile.items():
            z.writestr(name, data)
        z.writestr(
            "_rels/.rels",
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rId1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>',
        )
        z.writestr("3D/3dmodel.model", ET.tostring(root, encoding="utf-8", xml_declaration=True))


def cut_template(path, p):
    """Verify a constant cross-section before producing nominal tool paths."""
    import ezdxf
    import shapely
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.units import mm
    from reportlab.pdfgen.canvas import Canvas
    from shapely.geometry import Polygon

    m = p.mesh.copy().apply_transform(matrix(p.print_rot))
    m.apply_translation(-m.bounds[0])
    w, h, t = m.extents
    top = abs(m.triangles[:, :, 2] - t).max(axis=1) < 1e-5
    bottom = abs(m.triangles[:, :, 2]).max(axis=1) < 1e-5
    if np.any(abs(m.face_normals[~(top | bottom), 2]) > 1e-5) or not top.any():
        raise ValueError(f"{p.id}: cut requires a constant section normal to Z after print_rot")
    shape = shapely.union_all([Polygon(tri[:, :2]) for tri in m.triangles[top]]).simplify(1e-6)
    if shape.geom_type != "Polygon" or abs(shape.area * t - m.volume) > max(1e-4, m.volume * 1e-5):
        raise ValueError(f"{p.id}: cutting outline is not a single prismatic part")
    rings = [list(r.coords) for r in [shape.exterior, *shape.interiors]]
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:.7f}mm" height="{h:.7f}mm" viewBox="0 0 {w:.7f} {h:.7f}">'
    ]
    dxf = ezdxf.new("R2010", units=ezdxf.units.MM)
    for ring in rings:
        pts = " ".join(f"{x:.6f},{h - y:.6f}" for x, y in ring[:-1])
        svg.append(f'<polygon points="{pts}" fill="none" stroke="#000" stroke-width="0.10"/>')
        dxf.modelspace().add_lwpolyline(ring[:-1], close=True)
    path.with_suffix(".svg").write_text("\n".join(svg + ["</svg>"]), encoding="utf-8")
    dxf.saveas(str(path.with_suffix(".dxf")))
    c = Canvas(str(path.with_suffix(".pdf")), pagesize=A4)
    c.setTitle(p.id + " | 1:1 | mm")
    # 180 x 250 mm windows, 10 mm overlap. Matching crosses at the overlap midpoints.
    nx = max(1, math.ceil((w - 10) / 170))
    ny = max(1, math.ceil((h - 10) / 240))
    for j in range(ny):
        for i in range(nx):
            c.saveState()
            c.scale(mm, mm)
            c.setFont("Helvetica", 3.1)
            c.drawString(
                15,
                283,
                f"{p.id}    /    {w:.2f} x {h:.2f} x {t:.2f} mm     /     column {i + 1} of {nx}, row {j + 1} of {ny} (from bottom)",
            )
            c.setLineWidth(0.17)
            c.line(15, 12, 65, 12)
            for x in (15, 65):
                c.line(x, 10, x, 14)
            c.drawString(70, 11, "50 mm   /   Print 100%   /   10 mm overlap   /   No kerf allowance")
            c.translate(15, 22)
            c.setStrokeGray(0.6)
            c.setLineWidth(0.1)
            c.rect(0, 0, 180, 250)
            for x in (5, 175):
                for y in (5, 245):
                    c.line(x - 2, y, x + 2, y)
                    c.line(x, y - 2, x, y + 2)
            mask = c.beginPath()
            mask.rect(-0.1, -0.1, 180.2, 250.2)
            c.clipPath(mask, stroke=0)
            c.translate(-i * 170, -j * 240)
            c.setLineWidth(0.18)
            c.setStrokeGray(0)
            for ring in rings:
                stroke = c.beginPath()
                stroke.moveTo(*ring[0])
                for pt in ring[1:]:
                    stroke.lineTo(*pt)
                c.drawPath(stroke)
            c.restoreState()
            c.showPage()
    c.save()
    p.info["templatePages"] = nx * ny


def manufacturing(folder, d, beds):
    base = folder / "parts"
    base.mkdir()
    products = [p for p in d.parts.values() if is_physical(p)]
    scene = trimesh.Scene()
    asm = cq.Assembly(name="model")
    for p in products:
        mesh = p.mesh.copy()
        # glTF is right handed, Y up, meters.
        mesh.apply_transform(matrix((-90, 0, 0)))
        mesh.apply_scale(0.001)
        mesh.visual.face_colors = list(color(p.color)) + [255]
        scene.add_geometry(mesh, geom_name=p.id, node_name=p.id)
        if p.info["cad"]:
            asm.add(p.shape, name=p.id, color=cq.Color(*(i / 255 for i in color(p.color))))
            if is_manufactured(p):
                p.shape.exportStep(str(base / (p.id + ".step")))
        if process_spec(p).export_cut_2d:
            cut_template(base / p.id, p)
        if exports_stl(p):
            m = p.mesh.copy().apply_transform(matrix(p.print_rot))
            m.apply_translation(-m.bounds[0])
            m.export(base / (p.id + ".stl"))
    scene.export(str(folder / "model.glb"))
    if all(p.info["cad"] for p in products):
        asm.export(str(folder / "assembly.step"))
    for i in range(1, beds + 1):
        posed = [
            (p, p.mesh.copy().apply_transform(p.info["placement"]))
            for p in products
            if p.info.get("bed") == i
        ]
        write_3mf(folder / f"plate-{i:02d}.3mf", posed, d.settings)


def safe_cell(value):
    s = str(value)
    return "'" + s if s.lstrip().startswith(("=", "+", "-", "@")) else value


def _shopping_key(label):
    return " ".join(unicodedata.normalize("NFKC", label).casefold().split())


def shopping_list(parts: list[dict], supplies: list | None = None) -> list[dict]:
    """Group report parts in first-seen order. Supply text never implies a quantity."""
    groups = {}
    buy_labels = set()
    for part in parts:
        if part.get("process") != "buy":
            continue
        label = (part.get("label") or "").strip() or part["id"]
        material = (part.get("material") or "").strip()
        name, mat = _shopping_key(label), _shopping_key(material)
        if mat in FILAMENTS:
            mat = ""
        key = (name, mat)
        if key not in groups:
            if mat and mat not in name:
                label += f" ({material})"
            groups[key] = {"label": label, "qty": 0, "ids": []}
            buy_labels.update((name, _shopping_key(label)))
        item = groups[key]
        item["qty"] += int(part.get("qty", 1))
        item["ids"].append(part["id"])

    items = list(groups.values())
    for item in items:
        item["qty"] = f"×{item['qty']}"
    extra = {}
    for supply in supplies or ():
        if isinstance(supply, dict):
            label = (supply.get("label") or supply.get("name") or "").strip()
            qty = supply.get("qty")
        else:
            label, qty = supply.strip(), None
        name = _shopping_key(label)
        if not name or name in buy_labels:
            continue
        item = extra.setdefault(name, {"label": label, "qty": "", "ids": []})
        if qty is not None and not item["qty"]:
            item["qty"] = str(qty).strip()
    return items + list(extra.values())


def dim(v):
    return " × ".join(f"{n:.2f}".rstrip("0").rstrip(".") for n in v)


def figure(x):
    """Short enough to read, without hiding a small number."""
    return f"{x:.3g}" if abs(x) < 1 else f"{round(x, 2):g}"


def counted(n, word):
    return f"{n} {word}" + "s" * (n != 1)


def markdown(blocks):
    """Blank lines between paragraphs, none between the items of a list. Drops headings without content."""
    blocks = [b.strip() for b in blocks if b.strip()]
    kept = [
        b
        for b, after in itertools.zip_longest(blocks, blocks[1:], fillvalue="## ")
        if not (b.startswith("## ") and after.startswith("## "))
    ]
    item = re.compile(r"- |\d+\. ")
    text = kept[0]
    for before, b in itertools.pairwise(kept):
        text += ("\n" if item.match(before) and item.match(b) else "\n\n") + b
    return text + "\n"


def documentation(folder, d, report):
    t = d.t
    supplies = [item for item in shopping_list(report["parts"], d.supplies) if not item["ids"]]
    with (folder / "bom.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "ID",
                t("零件", "Part"),
                t("数量", "Quantity"),
                t("工艺", "Process"),
                t("材料", "Material"),
                t("尺寸 mm（制造朝向）", "Size in mm (as made)"),
                t("实心估重 g", "Weight if solid, g"),
                t("板号", "Plate"),
                t("建议壁线数", "Suggested walls"),
                t("建议填充 %", "Suggested infill %"),
                t("建议层高 mm", "Suggested layer mm"),
                t("贴床面积 mm²", "Area on the bed mm²"),
                t("悬空面积 mm²", "Free area mm²"),
                t("备注", "Notes"),
            ]
        )
        for p in d.parts.values():
            if not is_physical(p):
                continue
            a = p.info
            setup = a.get("setup") or {}
            row = [
                p.id,
                p.label,
                1,
                t(*process_spec(p).labels),
                p.material,
                dim(a.get("stock", a["size"])),
                "" if a["solidGrams"] is None else round(a["solidGrams"], 3),
                a.get("bed", ""),
                *(setup.get(k, "") for k in ("walls", "infill", "layer")),
                a.get("contactArea", ""),
                a.get("overhangArea", ""),
                p.note,
            ]
            writer.writerow([safe_cell(value) for value in row])
        for item in supplies:
            writer.writerow(["", safe_cell(item["label"]), safe_cell(item["qty"]), "supply", *([""] * 10)])
    gap = t("　", "  ")
    lines = [
        f"# {d.title} · {report['version']}",
        d.summary,
        t("## 尺寸和设计条件", "## Dimensions and design conditions"),
    ]
    lines.extend(f"- {v['label']}{gap}{v['value']:g} {v['unit']}" for v in d.params.values())
    lines.extend(f"- {s}" for s in d.notes)
    lines.append(t("## 零件与备料", "## Parts and material"))
    for p in d.parts.values():
        if is_physical(p):
            a = p.info
            facts = [t(*process_spec(p).labels), p.material, f"{dim(a.get('stock', a['size']))} mm"]
            lines.append(
                f"- **{p.label}** (`{p.id}`) × 1 · {' · '.join(filter(None, facts))}{gap}{p.note}"
            )
    lines.extend(f"- {s['label']}{gap}{s['qty']}".rstrip() for s in supplies)
    if report["beds"]:
        plates(lines, d, report, t)
    if any(process_spec(p).export_cut_2d for p in d.parts.values()):
        lines.append(t("## 下料", "## Cutting"))
        lines.append(
            t(
                "SVG / DXF 用毫米，轮廓为名义尺寸，未补刀缝。A4 模板选择实际大小或 100% 打印，先量 50 mm "
                "校准线。多页按左下起算的列、行拼合，相邻页重叠 10 mm，十字对齐，裁切前核实厚度。",
                "SVG and DXF use millimeters and nominal outlines without kerf compensation. Print the A4 "
                "templates at actual size and measure the 50 mm calibration line first. Join pages by column "
                "and row from the lower left. Neighbouring pages overlap by 10 mm, so align the crosses. "
                "Check the sheet thickness before cutting.",
            )
        )
    if any(p.process == "cnc" for p in d.parts.values()):
        lines.append(t("## 机加工", "## Machining"))
        lines.append(
            t(
                "把每个零件的 STEP 文件（毫米）连同材料交给加工方。内角半径、倒扣、螺纹、公差和表面处理都没有检查，请另行注明。",
                "Give the workshop the STEP file of each part, in millimeters, and its material. Inner corner radii, undercuts, "
                "threads, tolerances and finish were not checked, so state them yourself.",
            )
        )
    lines.append(t("## 制作与装配", "## Making and assembly"))
    lines.extend(f"{i}. {s['text']}" for i, s in enumerate(d.steps, 1))
    lines.append(t("## 检查记录", "## Checks"))
    lines.extend(
        f"- {c['label']}{gap}{figure(c['value'])} {c['unit']}{gap}{c['note']}".rstrip() for c in d.checks
    )
    a = report["interference"]
    if a["pairs"]:
        lines.append(
            t(
                f"- 在 {a['samples']} 个位置检查了 {a['pairs']} 对零件有没有重叠，最大重叠 "
                f"{figure(a['maxOverlap'])} mm³。两个位置之间可能漏检，没有重叠也不等于留有间隙。",
                f"- Checked {counted(a['pairs'], 'pair')} of parts for overlaps at "
                f"{counted(a['samples'], 'position')}. Largest overlap {figure(a['maxOverlap'])} mm³. "
                "Something between two positions can be missed, and no overlap does not mean enough clearance.",
            )
        )
    for scene in report["scenes"]:
        a = scene["interference"]
        lines.append(
            f"- {scene['driver']['label']} · "
            + t(
                f"{a['samples']} 个位置，最大重叠 {figure(a['maxOverlap'])} mm³。",
                f"{counted(a['samples'], 'position')}, largest overlap {figure(a['maxOverlap'])} mm³.",
            )
        )
    if d.driver.get("spin"):
        r = d.driver["spin"]
        lines.append(
            t(
                f"- 拨转估算采用均匀实心密度和理想传动比。输入端等效转动惯量 {r['inertia']:.5g} kg·m²，"
                f"假设黏性阻尼 {r['damping']:.5g} N·m·s/rad，角冲量 {r['impulse']:.5g} N·m·s。未测量实际摩擦。",
                "- The spin estimate assumes solid uniform density and ideal ratios. Inertia at the input "
                f"{r['inertia']:.5g} kg·m², viscous damping {r['damping']:.5g} N·m·s/rad, angular impulse "
                f"{r['impulse']:.5g} N·m·s. Real friction was not measured.",
            )
        )
    for study in report["studies"]:
        lines.append(
            f"- {study['label']} · "
            + t(
                f"固定 {face_text(study['fixed'])} · 受力面 {face_text(study['loaded'])}",
                f"fixed {face_text(study['fixed'])} · loaded {face_text(study['loaded'])}",
            )
            + f" · {study['force']} N · E = {study['young']:g} MPa · ν = {study['poisson']:g} · "
            + t(
                f"最大位移 {study['displacement']:.5g} mm · 单元等效应力峰值 {study['peak']:.5g} MPa。"
                "线弹性静力估算，峰值随网格与边界条件而变，未模拟连接、冲击、倾覆、分层和填充。",
                f"largest displacement {study['displacement']:.5g} mm · peak element stress "
                f"{study['peak']:.5g} MPa. Linear elastic estimate. The peak depends on mesh and supports. "
                "Joints, impact, tipping, layers and infill are not modeled.",
            )
        )
    if d.settings.get("sketches"):
        lines.append(
            t(
                "- 含手工草图。已复查最终几何与重叠，参数公式和装配文字按基础模型生成，需复查草图对配合和工艺的影响。",
                "- Contains hand-drawn features. The final geometry and overlaps were checked again. Formulas "
                "and assembly texts describe the base model, so review what the sketches change.",
            )
        )
    lines.append(
        t(
            "先试制关键配合并实测。涉及承重或人身安全时请交由具备资质的人员复核。",
            "Make and measure a test piece of every critical fit first. Have a qualified person review "
            "anything that carries loads or affects safety.",
        )
    )
    (folder / "make.md").write_text(markdown(lines), encoding="utf-8")


def plates(lines, d, report, t):
    """The printing chapter of make.md."""
    m = d.machine
    name = {
        "common": t("未指定机型，按全部内置机型的共用范围", "Any listed printer"),
        "custom": t("自定义打印平台", "Custom bed"),
    }.get(m["id"], m["name"])
    lines.append(f"## {name} · {m['nozzle']:g} mm " + t("喷嘴", "nozzle"))
    setup = t(
        f"有效范围 {dim(d.bed)} mm，边距 {m['margin']:g} mm，件间距 {d.gap:g} mm。",
        f"Usable volume {dim(d.bed)} mm, margin {m['margin']:g} mm, spacing {d.gap:g} mm.",
    )
    if m["reserve"]:
        if d.settings.get("assembled"):
            setup += t(
                f"装配组外周每侧另留 {m['reserve']:g} mm（内部零件保持装配间隙）。",
                f" Another {m['reserve']:g} mm is kept free around the outer perimeter of the assembled group (internal parts keep their assembled gaps).",
            )
        else:
            setup += t(
                f"每件每侧另留 {m['reserve']:g} mm。",
                f" Another {m['reserve']:g} mm is kept free on each side of a part.",
            )
    if any(m["origin"]):
        setup += t(f"床面左下角坐标 {m['origin']} mm。", f" The bed starts at {m['origin']} mm.")
    if m["exclude"]:
        areas = "; ".join(f"X {x:g}–{r:g}, Y {y:g}–{b:g} mm" for x, y, r, b in m["exclude"])
        setup += t(
            f"从左下角量起，这些区域不放零件：{areas}。",
            f" No parts in these areas, measured from the lower left corner: {areas}.",
        )
    lines.append(setup)
    lines.append(
        t(
            "形状已经检查过，但还没有切片。请在切片软件里选好打印机、喷嘴和材料，切片后看一遍逐层预览，重点是"
            "第一层、悬空的地方和换料塔。文件里的尺寸和颜色不会替你选打印机或耗材。",
            "The shapes were checked, but nothing was sliced. Choose your printer, nozzle and material in the "
            "slicer and go through the layer preview: first layer, free surfaces, purge tower. The sizes and "
            "colors in these files do not choose a printer or filament for you.",
        )
    )
    lines.extend("- " + w for w in d.warnings)
    count = len([p for p in d.parts.values() if is_printable(p)])
    actual = len([p for p in d.parts.values() if p.info.get("bed")])
    if count != actual:
        lines.append(
            t(
                f"本次试打只排入 {actual}/{count} 个打印件，完整装配仍需其余零件。",
                f"This test print holds {actual} of {count} printed parts. The assembly needs the rest.",
            )
        )
    lines.append(t("## 打印准备", "## Preparing the print"))
    lines.append(
        t(
            f"共 {report['beds']} 盘。3MF 文件里有形状、位置和颜色。单独导入 STL 时单位选毫米。重量按实心计算，"
            "实际用料取决于填充和支撑。",
            f"{counted(report['beds'], 'plate')}. The 3MF files hold shapes, positions and colors. STL files are "
            "in millimeters. Weights assume solid parts, real use depends on infill and supports.",
        )
    )
    if d.settings.get("embedSettings") and any(
        p.info.get("setup") and p.info.get("bed") for p in d.parts.values()
    ):
        layer_fit = [
            p.info["setup"]["layer"] <= m["nozzle"] * 0.8 + 1e-9
            for p in d.parts.values()
            if p.info.get("bed")
            and isinstance(p.info.get("setup"), dict)
            and p.info["setup"].get("layer")
        ]
        if layer_fit and all(layer_fit):
            lines.append(
                t(
                    "3MF 附有逐件壁数和填充建议。拓竹及 Orca 格式另含合适的层高范围。导入后核对参数，若未生效请按下表设置。",
                    "The 3MF files include walls and infill per part, and layer heights for Bambu Studio and "
                    "OrcaSlicer. Check them after importing, and enter the values below if they were not read.",
                )
            )
        elif any(layer_fit):
            lines.append(
                t(
                    "3MF 附有逐件壁数和填充建议。未超出喷嘴上限的零件另含层高范围；超出上限的零件已省略层高，请在切片软件中手动调整。",
                    "The 3MF files include walls and infill per part, plus layer heights for parts within the "
                    "nozzle limit (layer heights exceeding the nozzle limit were omitted — adjust those "
                    "manually in your slicer).",
                )
            )
        else:
            lines.append(
                t(
                    "3MF 附有逐件壁数和填充建议（超出喷嘴上限的层高已省略，请在切片软件中手动调整）。",
                    "The 3MF files include walls and infill per part (layer heights exceeding the nozzle limit "
                    "were omitted — adjust layer height manually in your slicer).",
                )
            )
    lines.append(
        t(
            "壁数、填充和层高是建议值，请在切片软件里核对。悬空面指比 45° 更平、下面没有材料的面。短的可以"
            "直接桥接，其余需要支撑。",
            "Walls, infill and layer height are suggestions, check them in your slicer. Free surfaces are "
            "flatter than 45° with nothing below. Short ones can be bridged, others need supports.",
        )
    )
    for i in range(1, report["beds"] + 1):
        parts = [p for p in d.parts.values() if p.info.get("bed") == i]
        lines.append(
            t(f"### 第 {i} 盘 · {len(parts)} 件", f"### Plate {i} · {counted(len(parts), 'part')}")
        )
        for p in parts:
            a = p.info
            s = a["setup"]
            info = (
                t(
                    f" · {s['walls']} 道壁 · {s['infill']}% 填充 · {s['layer']} mm 层高",
                    f" · {s['walls']} walls · {s['infill']}% infill · {s['layer']} mm layers",
                )
                if s
                else ""
            )
            lines.append(
                f"- {p.label} · {p.material} {a.get('plateColor', p.color)}{info}"
                + t(
                    f" · 贴床 {a['contactArea']:.0f} mm² · 悬空 {a['overhangArea']:.0f} mm²",
                    f" · {a['contactArea']:.0f} mm² on the bed · {a['overhangArea']:.0f} mm² hanging free",
                )
            )
