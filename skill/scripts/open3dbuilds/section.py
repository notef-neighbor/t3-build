"""Cut the assembly with a plane and export the exact contours and joint coordinates in millimetres."""

from __future__ import annotations

import html
import math
from pathlib import Path

import numpy as np

from . import physics, scene as scene_loader
from .scene import is_keepout, is_locked_ref, is_physical

# Normal and the directions of u and v on the page.
PLANES = {
    "XY": ((0, 0, 1), (1, 0, 0), (0, 1, 0)),
    "YZ": ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    "XZ": ((0, 1, 0), (1, 0, 0), (0, 0, 1)),
}
_TOUCH = 1e-6  # mm. A face closer to the plane than this lies in it


def _vector(value, field):
    v = np.asarray(value, float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError(f"{field} must be three finite numbers")
    return v


def _frame(plane, normal):
    """Name, normal and page axes. A custom normal gets a repeatable right-handed basis."""
    if normal is None:
        name = str(plane).upper()
        if name not in PLANES:
            raise ValueError(f"Unknown plane {plane}. Expected XY, YZ, XZ or a custom normal")
        return name, *(np.array(v, float) for v in PLANES[name])
    n = _vector(normal, "normal")
    length = float(np.linalg.norm(n))
    if not length:
        raise ValueError("normal must not be zero")
    n /= length
    # The less aligned axis stays on the page: Z points up, or X points right when seen from above.
    if abs(n[2]) < .9:
        u = np.cross((0, 0, 1), n)
        u /= np.linalg.norm(u)
        return "custom", n, u, np.cross(n, u)
    v = np.cross(n, (1, 0, 0))
    v /= np.linalg.norm(v)
    return "custom", n, np.cross(v, n), v


def _area(points):
    x, y = (points - points[0]).T
    return abs(float(x @ np.roll(y, -1) - y @ np.roll(x, -1))) / 2


def _inside(point, polygon):
    """Even-odd rule."""
    a, b = polygon, np.roll(polygon, -1, axis=0)
    rows = (a[:, 1] > point[1]) != (b[:, 1] > point[1])
    a, b = a[rows], b[rows]
    crossing = a[:, 0] + (point[1] - a[:, 1]) * (b[:, 0] - a[:, 0]) / (b[:, 1] - a[:, 1])
    return bool(np.count_nonzero(crossing > point[0]) % 2)


def _contours(mesh, origin, n, u, v):
    cut = mesh.section(plane_origin=origin, plane_normal=n)
    found = []
    for line in cut.discrete if cut is not None else []:
        line = np.asarray(line, float)
        closed = len(line) > 3 and bool(np.allclose(line[0], line[-1], atol=1e-6))
        if closed:
            line = line[:-1]
        flat = np.column_stack(((line - origin) @ u, (line - origin) @ v))
        ring = np.vstack((line, line[:1])) if closed else line
        length = float(np.linalg.norm(np.diff(ring, axis=0), axis=1).sum())
        found.append(dict(space=line, flat=flat, closed=closed, length=length))
    rings = [c for c in found if c["closed"]]
    for c in rings:
        # Contours of a solid never cross, so one point decides. An odd depth bounds a hole.
        depth = sum(_inside(c["flat"][0], other["flat"]) for other in rings if other is not c)
        c.update(area=_area(c["flat"]), hole=bool(depth % 2))
    return found


def _motion(motion):
    if not motion:
        return None
    out = dict(axis=list(motion["axis"]), pivotMm=list(motion["pivot"]))
    if "frames" in motion:
        return dict(out, frames=[list(f) for f in motion["frames"]])
    return dict(out, degrees=motion["degrees"], slideMm=list(motion["slide"]))


def _part(p, origin, n, u, v):
    contours = _contours(p["mesh"], origin, n, u, v)
    out = dict(
        id=p["id"], label=p["label"], color=p["color"], process=p["process"], densityGCm3=p["density"],
        boundsMm=p["mesh"].bounds.tolist(),
        transform4x4=np.eye(4).tolist(),  # meshes are already in assembly coordinates
        motion=_motion(p["motion"]),
        areaMm2=math.fsum(-c["area"] if c["hole"] else c["area"] for c in contours if c["closed"]),
        contours_2d_mm=[dict(points=c["flat"].tolist(), closed=c["closed"], lengthMm=c["length"],
                             areaMm2=c.get("area"), hole=c.get("hole", False)) for c in contours],
        contours_3d_mm=[dict(points=c["space"].tolist(), closed=c["closed"]) for c in contours],
    )
    if is_locked_ref(p):
        out["locked"] = True
    if is_keepout(p):
        out["keepout"] = p["keepout"]
    return out


def _warnings(parts, meshes, origin, n):
    warnings = []
    for p in parts:
        if any(not c["closed"] for c in p["contours_2d_mm"]):
            warnings.append(f"{p['id']} has an open contour, so its area is incomplete. Check that its mesh is closed.")
        heights = (meshes[p["id"]].vertices - origin) @ n
        if abs(heights.max()) < _TOUCH or abs(heights.min()) < _TOUCH:
            warnings.append(f"{p['id']} only touches the plane with its surface. "
                            "Move the plane slightly with offset_mm.")
    if not any(p["contours_2d_mm"] for p in parts):
        warnings.append("The plane does not cut any selected part.")
    return warnings


def _svg(data):
    drawn = [(p, c) for p in data["parts"] for c in p["contours_2d_mm"]]
    # Page coordinates point down, v points up. The origin stays in view as the reference.
    points = np.vstack([np.zeros((1, 2)), *(c["points"] for _, c in drawn)]) * [1, -1]
    lo, hi = points.min(axis=0), points.max(axis=0)
    size = max(float((hi - lo).max()), 1.)
    em = size / 40
    named = [p for p in data["parts"] if p["contours_2d_mm"]]
    cut = data["plane"]
    title = f"{data['title']}: section {cut['name']} at [{', '.join(f'{v:g}' for v in cut['originMm'])}] mm"
    x, y = lo - 3 * em
    def _legend_label(p):
        if p.get("keepout"):
            return f"{p['label']} (keepout)"
        if p.get("locked"):
            return f"{p['label']} (locked)"
        return p["label"]

    # Letters are about 0.6 em wide, Chinese and Japanese ones a whole em.
    longest = max(sum(1 if ord(c) > 0x2E80 else .6 for c in label)
                  for label in (title, *(_legend_label(p) for p in named)))
    width = max(float(hi[0] - lo[0]) + 6 * em, (longest + 7) * em)
    height = float(hi[1] - lo[1]) + (9 + 1.5 * len(named)) * em
    scale = 900 / max(width, height)
    nice = 10 ** math.floor(math.log10(size / 3))
    bar = max(k * nice for k in (1, 2, 5) if k * nice <= size / 3 * 1.0001)

    def text(tx, ty, value, extra=""):
        return (f'<text x="{tx:.4f}" y="{ty:.4f}" font-size="{em:.4f}" fill="#222"{extra}>'
                f"{html.escape(value)}</text>")

    def line(x1, y1, x2, y2, color, wide=1):
        return (f'<line x1="{x1:.4f}" y1="{y1:.4f}" x2="{x2:.4f}" y2="{y2:.4f}" stroke="{color}" '
                f'stroke-width="{wide}" vector-effect="non-scaling-stroke"/>')

    out = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width * scale:.0f}" height="{height * scale:.0f}" '
        f'viewBox="{x:.4f} {y:.4f} {width:.4f} {height:.4f}" font-family="sans-serif">',
        f"<title>{html.escape(title)}</title>",
        f'<rect x="{x:.4f}" y="{y:.4f}" width="{width:.4f}" height="{height:.4f}" fill="#fff"/>',
    ]
    for p in named:
        path = " ".join("M" + " L".join(f"{a:.4f},{-b:.4f}" for a, b in c["points"]) + (" Z" if c["closed"] else "")
                        for c in p["contours_2d_mm"])
        color = html.escape(p["color"])
        if p.get("keepout"):
            out.append(
                f'<path id="{html.escape(p["id"])}" data-role="keepout" d="{path}" fill="{color}" fill-opacity="0.12" '
                f'fill-rule="evenodd" stroke="{color}" stroke-width="1.3" stroke-dasharray="5 3" vector-effect="non-scaling-stroke"/>'
            )
        elif p.get("locked"):
            out.append(
                f'<path id="{html.escape(p["id"])}" data-role="locked-ref" d="{path}" fill="{color}" fill-opacity="0.14" '
                f'fill-rule="evenodd" stroke="{color}" stroke-width="1.2" vector-effect="non-scaling-stroke"/>'
            )
        else:
            out.append(f'<path id="{html.escape(p["id"])}" d="{path}" fill="{color}" fill-opacity="0.25" '
                       f'fill-rule="evenodd" stroke="{color}" stroke-width="1.5" vector-effect="non-scaling-stroke"/>')
    arm = 2 * em
    out += [line(-arm, 0, arm, 0, "#c33"), line(0, -arm, 0, arm, "#393"),
            text(arm * 1.1, em * .35, "u"), text(em * .3, -arm * 1.1, "v")]
    row = float(hi[1]) + 3.5 * em
    left = float(lo[0])
    out += [line(left, row, left + bar, row, "#222", 2), line(left, row - em * .4, left, row + em * .4, "#222", 2),
            line(left + bar, row - em * .4, left + bar, row + em * .4, "#222", 2),
            text(left + bar + em * .6, row + em * .35, f"{bar:g} mm"), text(left, row + 2 * em, title)]
    for i, p in enumerate(named):
        ty = row + (3.5 + 1.5 * i) * em
        out.append(f'<rect x="{left:.4f}" y="{ty - em * .8:.4f}" width="{em:.4f}" height="{em:.4f}" '
                   f'fill="{html.escape(p["color"])}"/>')
        out.append(text(left + 1.5 * em, ty, _legend_label(p)))
    return "\n".join([*out, "</svg>"]) + "\n"


def export_section(
    project: Path,
    *,
    plane: str = "XY",
    origin_mm: tuple[float, float, float] | None = None,
    normal: tuple[float, float, float] | None = None,
    offset_mm: float = 0.0,
    part_ids: list[str] | None = None,
    include_reference: bool = False,
    include_keepouts: bool = True,
    output: Path | None = None,
    svg_output: Path | None = None,
) -> dict:
    """Slice the assembled parts and write JSON, and an SVG on request.

    The plane goes through origin_mm plus offset_mm along its normal. That point is (0, 0) of the
    2D contours. A closed contour does not repeat its first point. `areaMm2` of a contour is what it
    encloses, `areaMm2` of a part is its material, without holes. Locked references and keepout
    volumes are included by default; plain reference parts are left out unless included or named.
    """
    project = Path(project).resolve()
    name, n, u, v = _frame(plane, normal)
    offset = float(offset_mm)
    if not math.isfinite(offset):
        raise ValueError("offset_mm must be finite")
    origin = _vector((0, 0, 0) if origin_mm is None else origin_mm, "origin_mm") + offset * n

    scene = scene_loader.load(project)
    known = {p["id"]: p for p in scene["parts"]}
    if part_ids:
        unknown = [pid for pid in part_ids if pid not in known]
        if unknown:
            raise ValueError(f"Unknown part: {', '.join(unknown)}. This project has: {', '.join(known)}")
        selected = [known[pid] for pid in dict.fromkeys(part_ids)]
    else:
        selected = [
            p
            for p in scene["parts"]
            if is_physical(p)
            or is_locked_ref(p)
            or (include_keepouts and is_keepout(p))
            or include_reference
        ]

    parts = [_part(p, origin, n, u, v) for p in selected]
    data = dict(
        ok=True, title=scene["title"], version=scene["version"], units="mm",
        coordinateSystem="right-handed assembly mm",
        plane=dict(name=name, originMm=origin.tolist(), normal=n.tolist(), u=u.tolist(), v=v.tolist(), offsetMm=offset),
        driver=scene["driver"], joints=physics.describe_mechanism_links(scene)["joints"],
        partCount=len(parts), contourCount=sum(len(p["contours_2d_mm"]) for p in parts),
        warnings=_warnings(parts, {p["id"]: p["mesh"] for p in selected}, origin, n), parts=parts,
    )
    output = Path(output) if output else project / "section.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    physics.write_json(output, data)
    result = dict(data, output=str(output.resolve()))
    if svg_output:
        svg = Path(svg_output)
        svg.parent.mkdir(parents=True, exist_ok=True)
        physics.write_atomic(svg, _svg(data))
        result["svg"] = str(svg.resolve())
    return result
