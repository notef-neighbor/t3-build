"""Data-only import helpers. Never execute a design as part of inspection."""

from __future__ import annotations

import math
import re
import threading
from collections import Counter
from io import BytesIO
from pathlib import Path
from zipfile import ZipFile

import cadquery as cq
import numpy as np
import trimesh
from defusedxml import ElementTree as SafeXML

MOST = 40  # entries per list, enough for a part and still readable for an assembly
_step_lock = threading.Lock()


def _svg_length_mm(raw):
    m = re.fullmatch(r"((?:\d+(?:\.\d*)?|\.\d+)(?:e[+-]?\d+)?)\s*(mm|cm|in)", (raw or "").strip(), re.I)
    if not m:
        return None
    val = float(m.group(1))
    unit = m.group(2).lower()
    if val <= 0 or not math.isfinite(val):
        return None
    factor = {"mm": 1.0, "cm": 10.0, "in": 25.4}[unit]
    return val * factor


def _step_solids(path):
    # OpenCASCADE reports parse errors directly on its native console printer.
    # Mute only that printer, leaving Python stdout (including CLI JSON) alone.
    from OCP.Message import Message, Message_PrinterOStream

    with _step_lock:
        messenger = Message.DefaultMessenger_s()
        printers = [p for p in messenger.Printers() if isinstance(p, Message_PrinterOStream)]
        try:
            for printer in printers:
                messenger.RemovePrinter(printer)
            return cq.importers.importStep(str(path)).solids().vals()
        finally:
            for printer in printers:
                messenger.AddPrinter(printer)


def _dxf_units_warning(path: Path, scale: float) -> str | None:
    if scale != 1.0:
        return None
    try:
        import ezdxf

        units = int(ezdxf.readfile(str(path)).units)
    except Exception:
        return None
    names = {1: ("inches", 25.4), 2: ("feet", 304.8), 5: ("centimetres", 10.0), 6: ("metres", 1000.0)}
    if units in names:
        label, factor = names[units]
        return f"DXF header specifies {label} ($INSUNITS={units}); pass --scale {factor:g} if dimensions are not already in mm."
    return None


def read_shapes(path, *, scale=1.0, thickness=None, width=None, chord=0.15):
    """Return separate CAD solids or mesh instances in world coordinates."""
    path = Path(path)
    typ = path.suffix.lower()
    if scale <= 0 or not math.isfinite(scale):
        raise ValueError("Use a positive unit scale")
    if typ in (".step", ".stp"):
        shapes = _step_solids(path)
    elif typ in (".svg", ".dxf"):
        if typ == ".svg" and thickness is not None and thickness < 1e-3:
            raise ValueError(f"SVG thickness {thickness:g} mm is too small. Set --thickness to at least 0.001 mm")
        if thickness is None or not math.isfinite(thickness) or thickness <= 0:
            raise ValueError("Provide a positive extrusion thickness for planar input")
        if typ == ".svg":
            shapes = svg_solids(path, width, thickness, chord)
        else:
            shapes = (
                cq.importers.importDXF(str(path)).wires().toPending().extrude(thickness).solids().vals()
            )
    elif typ in (".stl", ".obj", ".3mf"):
        if typ == ".3mf":
            with ZipFile(path) as z:
                if sum(i.file_size for i in z.infolist()) > 512 * 1024**2:
                    raise ValueError("3MF expanded size exceeds 512 MiB")
                for name in z.namelist():
                    if name.lower().endswith((".model", ".xml", ".rels")):
                        SafeXML.fromstring(z.read(name), forbid_dtd=True)
        scene = trimesh.load_scene(
            BytesIO(path.read_bytes()),
            file_type=typ[1:],
            process=True,
            allow_remote=False,
            **({"skip_materials": True} if typ == ".obj" else {}),
        )
        shapes = []
        for inst in scene.dump():
            if isinstance(inst, trimesh.Trimesh) and len(inst.faces):
                if typ == ".3mf" and inst.units:
                    inst = inst.convert_units("mm")
                if not inst.is_watertight:
                    inst.merge_vertices()
                shapes.extend(inst.split(only_watertight=False, repair=False))
        for mesh in shapes:
            mesh.apply_scale(scale)
            mesh.remove_unreferenced_vertices()
        if not shapes:
            raise ValueError("No triangle mesh found")
        return shapes
    else:
        raise ValueError("Use STEP, STL, OBJ, 3MF, DXF or SVG")
    if not shapes:
        raise ValueError("No closed solids found")
    return [s if scale == 1 else s.scale(scale) for s in shapes]


def svg_solids(path, width, thickness, chord):
    """Closed vector outlines only, interpreted with the even-odd fill rule."""
    from shapely.geometry import Polygon
    from svgelements import SVG, Close, Line, Move, Shape
    from svgelements import Path as SvgPath

    doc = SafeXML.parse(path, forbid_dtd=True)
    for el in doc.iter():
        tag = el.tag.split("}")[-1]
        if tag in (
            "text",
            "image",
            "script",
            "use",
            "foreignObject",
            "clipPath",
            "mask",
            "style",
            "pattern",
        ):
            raise ValueError(f"Flatten/outline SVG {tag} before extrusion")
    root = doc.getroot()
    mm_w, mm_h = (_svg_length_mm(root.get(key)) for key in ("width", "height"))
    if width is None and mm_w is None and mm_h is None:
        raise ValueError("Set --width in mm to calibrate the SVG artwork bounding box")
    if width is not None and (not math.isfinite(width) or width <= 0):
        raise ValueError("Set --width to a positive width in mm")
    if root.get("viewBox") and (mm_w or mm_h):
        # Keep svgelements in viewBox units. Otherwise it already maps outlines
        # to the viewport, applying a second, rounded physical-to-pixel scale.
        root.attrib.pop("width", None)
        root.attrib.pop("height", None)
    svg = SVG.parse(BytesIO(SafeXML.tostring(root)), reify=True)
    if svg.viewbox and (mm_w or mm_h):
        if not (svg.viewbox.width > 0 and svg.viewbox.height > 0):
            raise ValueError("SVG viewBox must have positive width and height")
        kx = mm_w / svg.viewbox.width if mm_w else mm_h / svg.viewbox.height
        ky = mm_h / svg.viewbox.height if mm_h else kx
    else:
        # Without a viewBox one SVG user unit is one CSS pixel.
        kx = ky = 25.4 / 96
    curves = []
    for shape in svg.elements():
        if isinstance(shape, Shape):
            curves.extend(SvgPath(q) for q in SvgPath(shape).as_subpaths())
    if not curves or not chord > 0:
        raise ValueError("No outlines found, or invalid chord length")
    boxes = np.array([c.bbox() for c in curves])
    x0, y0 = boxes[:, :2].min(0)
    x1, y1 = boxes[:, 2:].max(0)
    if not np.isfinite(boxes).all() or not x1 > x0 or not y1 > y0:
        raise ValueError("SVG artwork must have nonzero width and height")
    if width is not None:
        factor = width / ((x1 - x0) * kx)
        kx, ky = kx * factor, ky * factor
    size = (x1 - x0) * kx, (y1 - y0) * ky
    if min(size) < 1e-3:
        raise ValueError(f"SVG artwork is too small ({size[0]:g} × {size[1]:g} mm). Increase --width")
    area = Polygon()
    for c in curves:
        # For a compound path, Move.start can still be the previous contour's endpoint.
        start = c[0].end if isinstance(c[0], Move) else c.first_point
        if abs(start - c.current_point) > 1e-5:
            raise ValueError("Open SVG contour. Close the path before extrusion")
        pts = []
        for seg in c:
            if isinstance(seg, Move) or seg.length() <= 1e-12:
                continue
            n = 1 if isinstance(seg, (Line, Close)) else max(4, math.ceil(seg.length() * max(kx, ky) / chord))
            if n > 5000:
                raise ValueError("Excessive SVG complexity. Simplify paths or increase chord")
            for j in range(n):
                x, y = seg.point(j / n)
                pts.append(((x - x0) * kx, (y1 - y) * ky))
        poly = Polygon(pts)
        if not poly.is_valid:
            raise ValueError("Invalid SVG contour or self-intersection")
        if poly.area < 1e-6:
            raise ValueError(f"SVG contour area {poly.area:g} mm² is too small. Increase --width")
        area = area.symmetric_difference(poly)
    if area.is_empty or not area.is_valid or area.geom_type not in ("Polygon", "MultiPolygon"):
        raise ValueError("SVG outlines cancel out or do not form valid regions")

    def wire(ring):
        return cq.Wire.makePolygon([(x, y, 0) for x, y in list(ring.coords)[:-1]], close=True)

    return [
        cq.Solid.extrudeLinear(wire(p.exterior), [wire(r) for r in p.interiors], (0, 0, thickness))
        for p in ([area] if area.geom_type == "Polygon" else area.geoms)
    ]


def features(solid):
    """What a change can start from: where flat faces are, and the center lines of holes and round edges."""
    flat, round_, other = {}, {}, Counter()
    for face in solid.Faces():
        kind = face.geomType()
        if kind == "PLANE":
            normal, place = face.normalAt().toTuple(), face.Center().toTuple()
            axis = max(range(3), key=lambda i: abs(normal[i]))
            if abs(normal[axis]) > 0.99999:
                side = flat.setdefault("-+"[normal[axis] > 0] + "xyz"[axis], Counter())
                side[round(place[axis], 3) + 0.0] += face.Area()
                continue
        elif kind == "CYLINDER":
            cylinder = face._geomAdaptor().Cylinder()
            u0, u1, v0, v1 = face._uvBounds()
            center, axis = cylinder.Location(), cylinder.Axis().Direction()
            line = [[c + v * a for c, a in zip(center.Coord(), axis.Coord())] for v in (v0, v1)]
            middle = face._geomAdaptor().Value((u0 + u1) / 2, (v0 + v1) / 2).Coord()
            outward = np.subtract(middle, np.mean(line, axis=0))
            hollow = np.dot(face.normalAt(cq.Vector(*middle)).toTuple(), outward) < 0
            ends = sorted(tuple(round(x, 3) + 0.0 for x in end) for end in line)
            # Many programs save a hole as two halves.
            key = (round(cylinder.Radius(), 3), bool(hollow), *ends)
            round_[key] = round_.get(key, 0) + math.degrees(u1 - u0)
            continue
        other[kind.lower()] += 1
    found = {"holes": [], "cylinders": [], "rounded": []}
    for (radius, hollow, start, end), angle in sorted(round_.items()):
        where = " to ".join("({:g}, {:g}, {:g})".format(*point) for point in (start, end))
        if angle > 359:
            found["holes" if hollow else "cylinders"].append(f"diameter {2 * radius:g} mm, {where}")
        else:
            side = "inner" if hollow else "outer"
            found["rounded"].append(f"radius {radius:g} mm, {angle:.0f}° {side}, center line {where}")
    for lines in found.values():
        if len(lines) > MOST:
            lines[MOST:] = [f"and {len(lines) - MOST} more"]
    found["flat"] = {
        side: ", ".join(f"{x:g}" for x in sorted(place for place, _ in places.most_common(MOST)))
        for side, places in sorted(flat.items(), key=lambda item: (item[0][1], item[0][0]))
    }
    return {**{k: v for k, v in found.items() if v}, **({"other": dict(other)} if other else {})}


def inspect_file(path, **kw):
    result = []
    for i, obj in enumerate(read_shapes(path, **kw)):
        if isinstance(obj, trimesh.Trimesh):
            result.append(
                {
                    "index": i,
                    "type": "mesh",
                    "faces": len(obj.faces),
                    "bounds": obj.bounds.tolist(),
                    "size": obj.extents.tolist(),
                    "watertight": bool(obj.is_watertight),
                    "valid_volume": bool(obj.is_volume),
                    "volume": float(obj.volume) if obj.is_volume else None,
                }
            )
        else:
            box = obj.BoundingBox()
            result.append(
                {
                    "index": i,
                    "type": "solid",
                    "faces": len(obj.Faces()),
                    "valid": obj.isValid(),
                    "size": [box.xlen, box.ylen, box.zlen],
                    "volume": obj.Volume(),
                    "bounds": [[box.xmin, box.ymin, box.zmin], [box.xmax, box.ymax, box.zmax]],
                    **features(obj),
                }
            )
    return result


def init_file(project, path, *, scale=1.0, thickness=None, width=None):
    """Copy a data file to a new project and write the trusted import recipe."""
    import shutil

    from .pipeline import ROOT, write_json

    suffix = path.suffix.lower()
    if suffix not in (".svg", ".dxf") and thickness is not None:
        raise ValueError("Use thickness only for SVG or DXF")
    if width is not None and suffix != ".svg":
        raise ValueError("Use width only for SVG")
    if suffix == ".svg" and scale != 1:
        raise ValueError("Calibrate SVG using --width and --thickness in mm")
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("Use a positive scale")
    data = inspect_file(
        path, scale=scale, thickness=thickness / scale if thickness is not None else None, width=width
    )
    if suffix == ".svg" and width is None:
        # The editable recipe's width slider controls the artwork, not its canvas.
        width = max(p["bounds"][1][0] for p in data) - min(p["bounds"][0][0] for p in data)
    warnings = []
    bad_meshes = [p["index"] for p in data if p.get("type") == "mesh" and (not p.get("watertight") or not p.get("valid_volume"))]
    if bad_meshes:
        warnings.append(
            f"Imported mesh part(s) {bad_meshes[:8]} are not watertight with positive volume; repair the mesh before building/printing."
        )
    if suffix == ".dxf":
        dxf_warn = _dxf_units_warning(path, scale)
        if dxf_warn:
            warnings.append(dxf_warn)
    target = project / "inputs"
    target.mkdir(parents=True, exist_ok=True)
    name = "original" + suffix
    shutil.copyfile(path, target / name)
    write_json(
        target / "import.json", {"file": name, "scale": scale, "thickness": thickness, "width": width}
    )
    shutil.copyfile(ROOT / "assets/imported.py", project / "design.py")
    out = {"project": str(project), "input": name, "parts": data}
    if warnings:
        out["warnings"] = warnings
    return out
