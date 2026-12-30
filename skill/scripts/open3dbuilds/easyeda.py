"""Circuit boards in, enclosures out: EasyEDA Pro and Std, KiCad and STEP.

Boards are read into one description, pcb_spec.json. The generated design.py builds the case from that file
alone, and export_outline() writes the outline back for EasyEDA.
"""

from __future__ import annotations

import argparse
import datetime
import http.client
import io
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
import time
import zipfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

SCHEMA = "open3dbuilds.pcb_spec/1"
OUTLINE_SCHEMA = "open3dbuilds.easyeda_outline/1"
HOST = "127.0.0.1"
PORTS = range(49620, 49630)
SERVICE = "easyeda-bridge"
def _default_bridge_script() -> Path:
    candidates = (
        Path.home() / ".agents/skills/easyeda-api/scripts/bridge-server.mjs",
        Path.home() / ".codex/skills/easyeda-api/scripts/bridge-server.mjs",
        Path.home() / ".claude/skills/easyeda-api/scripts/bridge-server.mjs",
        Path.home() / ".gemini/config/skills/easyeda-api/scripts/bridge-server.mjs",
    )
    return next((p for p in candidates if p.is_file()), candidates[0])


BRIDGE_SCRIPT = _default_bridge_script()
EXTENSION = "https://jlc-ext.com/item/oshwhub/run-api-gateway"
FALLBACK = "open3dbuilds easyeda import PROJECT --file board.epro"

MIL = 0.0254
STD_UNIT = 0.254
MAX_BYTES = 200 * 1024 * 1024
MAX_MEMBERS = 5000
JOIN = 0.02  # mm between two ends that still count as one corner; editors round to about 0.001
CHORD = 0.02  # mm a curve may deviate from the lines that replace it
THICKNESS = (0.4, 5.0)
BOARD_SIZE = (5.0, 600.0)
HOLE_SIZE = (1.5, 6.5)
NEAR_EDGE = 2.0
SIDES = ("+x", "-x", "+y", "-y", "+z", "-z")
KINDS = ("usb_c", "micro_usb", "header", "jst", "audio", "sd", "button", "switch", "led", "other")
SOURCES = ("easyeda-live", "easyeda-pro", "easyeda-std", "kicad", "step")


# ---------------------------------------------------------------- outlines
# A loop is {"start": [x, y], "segments": [{"type": "line", "to"} | {"type": "arc", "mid", "to"}]}.
# Arcs carry a point instead of an angle, so mirroring or moving the points can never flip their direction.


def _line(to):
    return {"type": "line", "to": [float(to[0]), float(to[1])]}


def _arc(start, end, angle):
    """Sweep in degrees, positive from +x towards +y in the numbers of the file."""
    if abs(angle) < 1e-9 or math.dist(start, end) < 1e-9:
        return _line(end)
    if abs(angle) >= 360:
        raise ValueError(f"An arc sweeps {angle:g}°, but needs less than a full turn")
    bulge = math.tan(math.radians(angle) / 4) / 2
    dx, dy = end[0] - start[0], end[1] - start[1]
    mid = [(start[0] + end[0]) / 2 + dy * bulge, (start[1] + end[1]) / 2 - dx * bulge]
    return {"type": "arc", "mid": mid, "to": [float(end[0]), float(end[1])]}


def _circle(cx, cy, r):
    return {
        "start": [cx + r, cy],
        "segments": [
            {"type": "arc", "mid": [cx, cy + r], "to": [cx - r, cy]},
            {"type": "arc", "mid": [cx, cy - r], "to": [cx + r, cy]},
        ],
    }


def _through(a, b, c):
    """Center and radius of the circle through three points, or None if they are in line."""
    bx, by, cx, cy = b[0] - a[0], b[1] - a[1], c[0] - a[0], c[1] - a[1]
    d = 2 * (bx * cy - by * cx)
    if abs(d) < 1e-9 * max(1e-12, math.hypot(bx, by) * math.hypot(cx, cy)):
        return None
    b2, c2 = bx * bx + by * by, cx * cx + cy * cy
    ux, uy = (cy * b2 - by * c2) / d, (bx * c2 - cx * b2) / d
    return a[0] + ux, a[1] + uy, math.hypot(ux, uy)


def _sweep(a, mid, b, center):
    """Signed angle in radians from a over mid to b."""
    at = [math.atan2(p[1] - center[1], p[0] - center[0]) for p in (a, mid, b)]
    full = (at[2] - at[0]) % math.tau
    return full if (at[1] - at[0]) % math.tau <= full else full - math.tau


def _flatten(loop, chord=CHORD):
    points = [loop["start"]]
    for s in loop["segments"]:
        a = points[-1]
        circle = _through(a, s["mid"], s["to"]) if s["type"] == "arc" else None
        if circle:
            cx, cy, r = circle
            sweep = _sweep(a, s["mid"], s["to"], circle)
            step = 2 * math.acos(max(0.0, 1 - min(chord, r) / r))
            count = max(2, math.ceil(abs(sweep) / max(step, 1e-3)))
            first = math.atan2(a[1] - cy, a[0] - cx)
            points += [
                [cx + r * math.cos(first + sweep * i / count), cy + r * math.sin(first + sweep * i / count)]
                for i in range(1, count)
            ]
        points.append(s["to"])
    return points


def _bounds(points):
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    return [min(xs), min(ys), max(xs), max(ys)]


def _extent(loop):
    """Exact bounding box, including the parts of arcs that reach beyond their ends."""
    points, a = [loop["start"]], loop["start"]
    for s in loop["segments"]:
        circle = _through(a, s["mid"], s["to"]) if s["type"] == "arc" else None
        if circle:
            cx, cy, r = circle
            sweep = _sweep(a, s["mid"], s["to"], circle)
            first = math.atan2(a[1] - cy, a[0] - cx)
            for quarter in range(4):
                turn = (quarter * math.pi / 2 - first) % math.tau
                if (turn < sweep) if sweep > 0 else (turn - math.tau > sweep):
                    points.append([cx + r * (1, 0, -1, 0)[quarter], cy + r * (0, 1, 0, -1)[quarter]])
        points.append(s["to"])
        a = s["to"]
    return _bounds(points)


def _area(loop):
    p = _flatten(loop)
    return sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(p, p[1:] + p[:1])) / 2


def _reverse(loop):
    corners = [loop["start"], *(s["to"] for s in loop["segments"])]
    segments = []
    for s, to in zip(reversed(loop["segments"]), reversed(corners[:-1])):
        segments.append({**s, "to": to})
    return {"start": corners[-1], "segments": segments}


def _moved(loop, move):
    segments = [{k: v if k == "type" else move(v) for k, v in s.items()} for s in loop["segments"]]
    return {"start": move(loop["start"]), "segments": segments}


def _as_circle(loop):
    """(cx, cy, r) if the whole loop is one circle."""
    a, first, turned = loop["start"], None, 0.0
    for s in loop["segments"]:
        circle = _through(a, s["mid"], s["to"]) if s["type"] == "arc" else None
        if not circle or (first and math.dist(first, circle) > 0.005):
            return None
        first = first or circle
        turned += _sweep(a, s["mid"], s["to"], circle)
        a = s["to"]
    return first if first and abs(abs(turned) - math.tau) < 0.01 else None


def _inside(point, polygon):
    x, y = point
    odd = False
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
        if (ay > y) != (by > y) and x < (bx - ax) * (y - ay) / (by - ay) + ax:
            odd = not odd
    return odd


def _bezier(a, b, c, d, chord=CHORD):
    """Points after a, close enough to the curve."""
    second = max(
        math.hypot(a[0] - 2 * b[0] + c[0], a[1] - 2 * b[1] + c[1]),
        math.hypot(b[0] - 2 * c[0] + d[0], b[1] - 2 * c[1] + d[1]),
    )
    count = max(1, math.ceil(math.sqrt(0.75 * second / chord)))
    points = []
    for i in range(1, count + 1):
        t = i / count
        u = 1 - t
        points.append([u**3 * p + 3 * u * u * t * q + 3 * u * t * t * r + t**3 * s for p, q, r, s in zip(a, b, c, d)])
    return points


def _chain(pieces):
    """Join loose lines and arcs to closed loops. Refuses an outline with a gap instead of guessing."""
    loops, open_ = [], []
    for piece in pieces:
        if not piece["segments"]:
            continue
        end = piece["segments"][-1]["to"]
        if math.dist(piece["start"], end) <= JOIN and len(_flatten(piece)) > 2:
            loops.append(piece)
        elif math.dist(piece["start"], end) > 1e-9:
            open_.append(piece)
    cells = {}

    def cell(p):
        return math.floor(p[0] / JOIN), math.floor(p[1] / JOIN)

    def ends(i):
        return open_[i]["start"], open_[i]["segments"][-1]["to"]

    for i in range(len(open_)):
        for p in ends(i):
            cells.setdefault(cell(p), set()).add(i)
    left = set(range(len(open_)))

    def neighbour(p):
        x, y = cell(p)
        near = {i for dx in (-1, 0, 1) for dy in (-1, 0, 1) for i in cells.get((x + dx, y + dy), ()) if i in left}
        found = [(math.dist(p, q), i, turn) for i in near for turn, q in enumerate(ends(i))]
        return min(found, default=(math.inf, None, None))

    for i in range(len(open_)):
        if i not in left:
            continue
        left.discard(i)
        path = {"start": open_[i]["start"], "segments": list(open_[i]["segments"])}
        joined = 1
        while math.dist(path["start"], path["segments"][-1]["to"]) > JOIN:
            gap, k, turn = neighbour(path["segments"][-1]["to"])
            if gap > JOIN:
                break
            left.discard(k)
            path["segments"] += (_reverse(open_[k]) if turn else open_[k])["segments"]
            joined += 1
        end = path["segments"][-1]["to"]
        if math.dist(path["start"], end) > JOIN:
            # Only a single polygon closes itself, that is how EasyEDA defines it.
            if joined > 1 or not open_[i].get("polygon") or len(path["segments"]) < 2:
                raise ValueError(
                    f"The board outline is open: {math.dist(path['start'], end):.2f} mm between "
                    f"({path['start'][0]:.2f}, {path['start'][1]:.2f}) and ({end[0]:.2f}, {end[1]:.2f}). "
                    "Close it in the board editor"
                )
            path["segments"].append(_line(path["start"]))
        loops.append(path)
    closed = []
    for loop in loops:
        *rest, last = loop["segments"]
        closed.append({"start": loop["start"], "segments": [*rest, {**last, "to": list(loop["start"])}]})
    return closed


def _polygon(path, unit):
    """One EasyEDA polygon source array in mm."""
    if not path:
        return None
    if path[0] == "CIRCLE":
        return _circle(*(float(v) * unit for v in path[1:4]))
    if path[0] == "R":
        x, y, w, h = (float(v) * unit for v in path[1:5])
        turn = math.radians(float(path[5])) if len(path) > 5 else 0.0
        # The guide has a direction flag before the radius, the API has not.
        r = float(path[7] if len(path) > 7 else path[6] if len(path) > 6 else 0) * unit
        r = min(r, w / 2, h / 2)
        if r < 1e-6:
            corners = [(x, y), (x, y - h), (x + w, y - h), (x + w, y)]
            loop = {"start": list(corners[0]), "segments": [_line(p) for p in (*corners[1:], corners[0])]}
        else:
            loop = {"start": [x, y - r], "segments": []}
            for line, end in (
                ((x, y - h + r), (x + r, y - h)),
                ((x + w - r, y - h), (x + w, y - h + r)),
                ((x + w, y - r), (x + w - r, y)),
                ((x + r, y), (x, y - r)),
            ):
                loop["segments"] += [_line(line), _arc(line, end, 90)]
        c, s = math.cos(turn), math.sin(turn)
        return _moved(loop, lambda p: [x + (p[0] - x) * c - (p[1] - y) * s, y + (p[0] - x) * s + (p[1] - y) * c])
    values = list(path)
    at = [float(values[0]) * unit, float(values[1]) * unit]
    loop = {"start": at, "segments": [], "polygon": True}
    mode, i = "L", 2
    need = {"L": 2, "ARC": 3, "CARC": 3, "C": 6}
    while i < len(values):
        if isinstance(values[i], str):
            mode = values[i]
            if mode not in need:
                raise ValueError(f"Unknown curve {mode!r} in a polygon")
            i += 1
            continue
        group = [float(v) for v in values[i : i + need[mode]]]
        if len(group) < need[mode]:
            raise ValueError("A polygon ends in the middle of a curve")
        i += need[mode]
        if mode == "L":
            loop["segments"].append(_line([v * unit for v in group]))
        elif mode == "C":
            p = [[group[k] * unit, group[k + 1] * unit] for k in (0, 2, 4)]
            loop["segments"] += [_line(q) for q in _bezier(at, *p)]
        else:
            loop["segments"].append(_arc(at, [group[1] * unit, group[2] * unit], group[0]))
        at = loop["segments"][-1]["to"]
    return loop


def _polygons(path, unit):
    many = path if path and isinstance(path[0], list) else [path]
    return [p for p in (_polygon(q, unit) for q in many) if p]


# ---------------------------------------------------------------- what a component is

PASSIVE = re.compile(r"^(?:R|C|L|FB|RES|CAP|IND|D)[_-]?\d{4}", re.I)
CABLE_INSIDE = re.compile(r"fpc|ffc|u\.?fl|ipex", re.I)

# kind, pattern, plug opening [width, height] or None for the face of the body, shape
KIND_TABLE = [
    ("usb_c", r"usb[-_ ]?(?:type[-_ ]?)?c(?![a-z0-9])|type[-_ ]?c(?![a-z])", [9.0, 3.3], "slot"),
    ("micro_usb", r"micro[-_ ]?usb|usb[-_ ]?(?:b[-_ ]?)?micro", [7.6, 2.7], "rect"),
    ("audio", r"audio|headphone|phone[-_ ]?jack|(?<![a-z])pj-?\d|3\.5 ?mm", [6.0, 6.0], "circle"),
    ("sd", r"micro[-_ ]?sd|sd[-_ ]?card|tf[-_ ]?card|(?<![a-z])tf-\d", [12.0, 1.8], "rect"),
    (
        "jst",
        r"(?<![a-z])jst|picoblade|srss|(?<![a-z0-9])s\d{1,2}b-|molex_(?:pico|micro|nano)|53261",
        None,
        "rect",
    ),
    ("header", r"pin[-_ ]?header|pin[-_ ]?socket|(?<![a-z])hdr|header|pm-?2\.?54", None, "rect"),
    ("switch", r"slide|toggle|msk-?12|ss-?12[df]|spdt|dip[-_ ]?switch|sw_dip|rocker", None, "rect"),
    ("button", r"tact|push[-_ ]?button|sw_push|sw_spst|b3u|ts-?\d{4}|sw-smd_4p|evq|skrp|pts\d{3}", None, "rect"),
    ("led", r"(?<![a-z])led(?![a-z])|ws2812|sk6812|neopixel", [3.0, 3.0], "circle"),
    ("other", r"conn[-_]|connector|receptacle|terminal|(?<![a-z])usb[-_ ]?a|hdmi|rj45|barrel|dc[-_ ]?jack", None, "rect"),
]
KIND_TABLE = [(kind, re.compile(pattern, re.I), size, shape) for kind, pattern, size, shape in KIND_TABLE]
KIND_BY_REF = [
    ("switch", re.compile(r"^(?:SW|S|BTN|KEY)_?\d", re.I)),
    ("other", re.compile(r"^(?:J|CN|CON|P|USB)_?\d", re.I)),
]

# Typical largest heights in mm. The first match counts, so narrow patterns come first.
HEIGHT_TABLE = [
    (r"usb[-_ ]?(?:type[-_ ]?)?c(?![a-z0-9])|type[-_ ]?c(?![a-z])", 3.2),
    (r"micro[-_ ]?usb|usb[-_ ]?(?:b[-_ ]?)?micro", 2.7),
    (r"audio|headphone|phone[-_ ]?jack|(?<![a-z])pj-?\d", 5.0),
    (r"micro[-_ ]?sd|sd[-_ ]?card|tf[-_ ]?card|(?<![a-z])tf-\d", 1.9),
    (r"srss|jst[-_]sh|_sh_", 3.0),
    (r"picoblade|53261", 3.4),
    (r"-ph-|jst[-_]ph|_ph_", 5.5),
    (r"(?<![a-z])jst|(?<![a-z0-9])s\d{1,2}b-", 7.0),
    (r"pin[-_ ]?header|pin[-_ ]?socket|(?<![a-z])hdr|header|pm-?2\.?54", 8.5),
    (r"fpc|ffc", 2.0),
    (r"b3u|ts-?1187|msk-?12", 1.6),
    (r"esp32-(?:c3|s3|c6)?-?mini", 2.4),
    (r"esp32.*wroom|esp-?12|wroom|wrover", 3.3),
    (r"(?<![a-z0-9])[lrc]?0201", 0.35),
    (r"(?:^|[a-z_-])0402", 0.6),
    (r"led.?0603", 0.8),
    (r"(?:^|[a-z_-])0603", 0.95),
    (r"(?:^|[a-z_-])0805", 1.4),
    (r"(?:^|[a-z_-])1206", 1.8),
    (r"(?:^|[a-z_-])1210", 2.6),
    (r"sot-?(?:563|553|666)", 0.6),
    (r"sot-?(?:323|353|363)|sc-?70", 1.1),
    (r"sot-?223", 1.8),
    (r"sot-?(?:23|25|26|89)", 1.45),
    (r"sod-?(?:123|323|523|923)", 1.35),
    (r"do-?214|(?<![a-z])sm[abc](?![a-z])", 2.6),
    (r"[tuvwx]?(?:qfn|dfn|son)(?![a-z])", 1.0),
    (r"[tl]qfp", 1.6),
    (r"t?s?sop|msop|vssop", 1.2),
    (r"soic|(?<![a-z])sop?-?\d", 1.75),
    (r"bga|wlcsp", 1.4),
    (r"osc-smd|crystal.*3215|xtal.*3215", 0.9),
    (r"crystal.*(?:3225|2520|2016)", 0.9),
    (r"hc-?49", 4.5),
    (r"fiducial|test[-_ ]?p(?:oint|ad)|^tp\d", 0.1),
]
HEIGHT_TABLE = [(re.compile(pattern, re.I), height) for pattern, height in HEIGHT_TABLE]
HEIGHT_IN_NAME = [
    re.compile(r"[-_]H(\d{1,2}\.\d{1,2})(?![\d.])"),
    re.compile(r"_Elec_\d+(?:\.\d+)?x(\d+(?:\.\d+)?)", re.I),
]
COIL = re.compile(r"(?:SWPA|MWSA|NR)\d{2}(\d{2})", re.I)  # 3015 is 3.0 × 3.0 × 1.5 mm


def _table_height(package, label):
    for pattern in HEIGHT_IN_NAME:
        if m := pattern.search(package):
            return float(m[1])
    if m := COIL.search(package):
        return int(m[1]) / 10
    # The package decides. A label such as "USB hub" says little about the size of its chip.
    for text in (package, label):
        for pattern, height in HEIGHT_TABLE:
            if text and pattern.search(text):
                return height
    return None


def _kind(part):
    text = f"{part['package']} {part['label']}"
    if PASSIVE.match(part["package"]) and not re.match(r"led", part["package"], re.I):
        return None
    if CABLE_INSIDE.search(text):
        return None
    for source in (part["package"], part["label"]):
        for kind, pattern, _, _ in KIND_TABLE:
            if source and pattern.search(source):
                return kind
    return next((kind for kind, pattern in KIND_BY_REF if pattern.match(part["ref"])), None)


def _connector(part, outline, thickness):
    """How a plug, finger or light reaches this component, or None."""
    kind = _kind(part)
    if not kind:
        return None
    x0, y0, x1, y1 = part["bbox"]
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    gaps = []
    for axis, value, faces in ((0, cy, (x0, x1)), (1, cx, (y0, y1))):
        hits = []
        for a, b in zip(outline, outline[1:] + outline[:1]):
            u, v = a[1 - axis], b[1 - axis]
            if (u > value) != (v > value):
                hits.append(a[axis] + (b[axis] - a[axis]) * (value - u) / (v - u))
        if hits:
            gaps.append((faces[0] - min(hits), "-" + "xy"[axis]))
            gaps.append((max(hits) - faces[1], "+" + "xy"[axis]))
    gap, side = min(gaps, default=(math.inf, None))
    sign = 1 if part["side"] == "top" else -1
    level = thickness if sign > 0 else 0.0
    height = part["height"]
    size, shape = next((size, shape) for name, _, size, shape in KIND_TABLE if name == kind)
    if gap <= NEAR_EDGE:
        width = y1 - y0 if side[1] == "x" else x1 - x0
        opening = list(size or (width, height))
        middle = height / 2
        if gap < 0 and kind not in ("usb_c", "micro_usb", "led") and (width > opening[0] or height > opening[1]):
            # The body itself has to pass the wall, not only the plug. USB shells fit their opening, only
            # their solder tabs are wider.
            opening = [max(width, opening[0]), max(height, opening[1])]
            shape = "rect" if shape == "circle" else shape
        center = level + sign * middle
    elif kind in ("button", "switch"):
        side = "+z" if sign > 0 else "-z"
        gap = 0.0
        opening, shape = ([4.0, 4.0], "circle") if kind == "button" else ([x1 - x0, y1 - y0], "rect")
        center = level + sign * height
    else:
        return None
    return {
        "ref": part["ref"],
        "kind": kind,
        "side": side,
        "center": [cx, cy],
        "zCenter": center,
        "opening": opening,
        "shape": shape,
        "overhang": -gap,
    }


# ---------------------------------------------------------------- pcb_spec.json


def _tidy(value):
    if isinstance(value, float):
        value = round(value, 5)  # EasyEDA stores 0.0001 mil, finer digits are noise
        return 0.0 if value == 0 else value
    if isinstance(value, dict):
        # A rounded arc midpoint changes both end tangents, even for an exact EasyEDA sweep.
        return {k: list(v) if k == "mid" and value.get("type") == "arc" else _tidy(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_tidy(v) for v in value]
    return value


def _restore_tangent_arcs(loop):
    """Recover circular fillets from line directions after KiCad or older specs rounded their midpoints."""
    segments = loop["segments"]
    for i, arc in enumerate(segments):
        before, after = segments[i - 1], segments[(i + 1) % len(segments)]
        if arc["type"] != "arc" or before["type"] != "line" or after["type"] != "line":
            continue
        p, a, b, q = segments[i - 2]["to"], before["to"], arc["to"], after["to"]
        if min(math.dist(p, a), math.dist(a, b), math.dist(b, q)) < 1e-6:
            continue
        # For a tangent circle the chord bisects the two directed tangents.
        incoming = math.atan2(a[1] - p[1], a[0] - p[0])
        chord = math.atan2(b[1] - a[1], b[0] - a[0])
        outgoing = math.atan2(q[1] - b[1], q[0] - b[0])
        half = math.remainder(chord - incoming, math.tau)
        if abs(half) >= math.pi / 2 or abs(math.remainder(outgoing - chord - half, math.tau)) > 1e-9:
            continue
        exact = _arc(a, b, math.degrees(2 * half))
        # Preserve intentional non-tangent arcs, major arcs and arbitrary points on a circle.
        if "mid" in exact and math.dist(arc["mid"], exact["mid"]) <= 1e-5:
            arc["mid"] = exact["mid"]


def validate_spec(spec: dict) -> dict:
    """The spec with defaults filled in and loops closed, or a ValueError that names the JSON path."""

    def fail(path, why):
        raise ValueError(f"{path}: {why}")

    def get(owner, key, path, default=...):
        if not isinstance(owner, dict):
            fail(path, "expected an object")
        if key not in owner:
            if default is ...:
                fail(f"{path}.{key}".lstrip("."), "missing")
            return default
        return owner[key]

    def number(value, path, low=-1e6, high=1e6):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            fail(path, "expected a finite number")
        if not low <= value <= high:
            fail(path, f"{value:g} is outside {low:g} to {high:g}")
        return float(value)

    def numbers(value, count, path, **limits):
        if not isinstance(value, (list, tuple)) or len(value) != count:
            fail(path, f"expected {count} numbers")
        return [number(v, f"{path}[{i}]", **limits) for i, v in enumerate(value)]

    def choice(value, allowed, path):
        if value not in allowed:
            fail(path, f"{value!r} is not one of {', '.join(map(str, allowed))}")
        return value

    def items(value, path):
        if not isinstance(value, list):
            fail(path, "expected a list")
        return [(v, f"{path}[{i}]") for i, v in enumerate(value)]

    def text(value, path, empty=True):
        if not isinstance(value, str) or not (empty or value.strip()):
            fail(path, "expected text")
        return value

    def loop(value, path):
        start = numbers(get(value, "start", path), 2, f"{path}.start")
        segments = []
        for s, where in items(get(value, "segments", path), f"{path}.segments"):
            kind = choice(get(s, "type", where), ("line", "arc"), f"{where}.type")
            segment = {"type": kind}
            if kind == "arc":
                segment["mid"] = numbers(get(s, "mid", where), 2, f"{where}.mid")
            segment["to"] = numbers(get(s, "to", where), 2, f"{where}.to")
            segments.append(segment)
        if segments and math.dist(start, segments[-1]["to"]) > 1e-6:
            segments.append(_line(start))
        result = {"start": start, "segments": segments}
        if len(segments) < 2 or abs(_area(result)) < 1e-6:
            fail(path, "does not enclose an area")
        return result

    if not isinstance(spec, dict):
        fail("spec", "expected an object")
    choice(get(spec, "schema", ""), (SCHEMA,), "schema")
    source = get(spec, "source", "")
    result = dict(spec)
    result["source"] = {
        **(source if isinstance(source, dict) else fail("source", "expected an object")),
        "kind": choice(get(source, "kind", "source"), SOURCES, "source.kind"),
        "origin": numbers(get(source, "origin", "source"), 2, "source.origin"),
        "ySign": choice(get(source, "ySign", "source"), (1, -1), "source.ySign"),
    }
    board = get(spec, "board", "")
    outline = loop(get(board, "outline", "board"), "board.outline")
    x0, y0, x1, y1 = _extent(outline)
    result["board"] = {
        **board,
        "thickness": number(get(board, "thickness", "board"), "board.thickness", 0.05, 20),
        "thicknessSource": choice(
            get(board, "thicknessSource", "board", "user"), ("file", "user", "default"), "board.thicknessSource"
        ),
        "size": [x1 - x0, y1 - y0],
        "outline": outline,
        "cutouts": [loop(v, p) for v, p in items(get(board, "cutouts", "board", []), "board.cutouts")],
    }
    result["mountingHoles"], used = [], set()
    for i, (hole, path) in enumerate(items(get(spec, "mountingHoles", "", []), "mountingHoles"), 1):
        name = text(get(hole, "id", path, f"H{i}"), f"{path}.id", empty=False)
        if name in used:
            fail(f"{path}.id", f"{name} appears twice")
        used.add(name)
        result["mountingHoles"].append(
            {
                **hole,
                "id": name,
                **{k: number(get(hole, k, path), f"{path}.{k}") for k in "xy"},
                "d": number(get(hole, "d", path), f"{path}.d", 0.1, 100),
                "plated": bool(get(hole, "plated", path, False)),
            }
        )
    connectors = items(get(spec, "connectors", "", []), "connectors")
    plugs = {c.get("ref") for c, _ in connectors if isinstance(c, dict)}
    result["components"], used = [], set()
    for part, path in items(get(spec, "components", "", []), "components"):
        ref = text(get(part, "ref", path), f"{path}.ref", empty=False)
        if ref in used:
            fail(f"{path}.ref", f"{ref} appears twice")
        used.add(ref)
        box = numbers(get(part, "bbox", path), 4, f"{path}.bbox")
        if box[2] <= box[0] or box[3] <= box[1]:
            fail(f"{path}.bbox", "expected [x0, y0, x1, y1] with x0 < x1 and y0 < y1")
        height = number(get(part, "height", path), f"{path}.height", 0.01, 500)
        result["components"].append(
            {
                **part,
                "ref": ref,
                "label": text(get(part, "label", path, ""), f"{path}.label"),
                "package": text(get(part, "package", path, ""), f"{path}.package"),
                "side": choice(get(part, "side", path, "top"), ("top", "bottom"), f"{path}.side"),
                "bbox": box,
                "height": height,
                "heightSource": choice(
                    get(part, "heightSource", path, "user"),
                    ("user", "step", "package", "default"),
                    f"{path}.heightSource",
                ),
                "keepout": bool(get(part, "keepout", path, height >= 2.0 or ref in plugs)),
            }
        )
    result["connectors"], used = [], set()
    for plug, path in connectors:
        ref = text(get(plug, "ref", path), f"{path}.ref", empty=False)
        if ref in used:
            fail(f"{path}.ref", f"{ref} appears twice")
        used.add(ref)
        result["connectors"].append(
            {
                **plug,
                "ref": ref,
                "kind": choice(get(plug, "kind", path, "other"), KINDS, f"{path}.kind"),
                "side": choice(get(plug, "side", path), SIDES, f"{path}.side"),
                "center": numbers(get(plug, "center", path), 2, f"{path}.center"),
                "zCenter": number(get(plug, "zCenter", path), f"{path}.zCenter"),
                "opening": numbers(get(plug, "opening", path), 2, f"{path}.opening", low=0.1, high=600),
                "shape": choice(get(plug, "shape", path, "rect"), ("rect", "slot", "circle"), f"{path}.shape"),
                "overhang": number(get(plug, "overhang", path, 0.0), f"{path}.overhang"),
            }
        )
    result["warnings"] = [text(v, p) for v, p in items(get(spec, "warnings", "", []), "warnings")]
    result = _tidy(result)
    for path in [result["board"]["outline"], *result["board"]["cutouts"]]:
        _restore_tangent_arcs(path)
    return result


def _spec_paths(project):
    return project / "pcb_spec.json", project / "inputs" / "pcb_spec.json"


def _load_spec(project):
    """The copy that was edited last counts, because a person may correct either one."""
    found = [p for p in _spec_paths(project) if p.is_file()]
    if not found:
        return None
    newest = max(found, key=lambda p: p.stat().st_mtime_ns)
    try:
        return validate_spec(json.loads(newest.read_text(encoding="utf-8")))
    except ValueError as exc:
        raise ValueError(f"{newest}: {exc}") from exc


def _write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.")
    try:
        with os.fdopen(handle, "w", encoding="utf-8") as stream:
            stream.write(text)
        os.chmod(temporary, 0o644)
        os.replace(temporary, path)
    except BaseException:
        Path(temporary).unlink(missing_ok=True)
        raise


def _write_spec(project, spec):
    text = json.dumps(spec, ensure_ascii=False, indent=1, allow_nan=False) + "\n"
    for path in _spec_paths(project):
        _write(path, text)


def _user_heights(project):
    try:
        old = _load_spec(project)
    except ValueError as exc:
        raise ValueError(f"{exc}. Repair or delete that file, so that no height you set gets lost") from exc
    return {p["ref"]: p["height"] for p in (old or {}).get("components", []) if p["heightSource"] == "user"}


def _describe(raw, *, thickness, heights):
    """One board in mm and in the numbers of its file → pcb_spec.json."""
    warnings = list(raw.get("warnings", []))
    loops = _chain(raw["pieces"])
    if not loops:
        raise ValueError("No board outline found. Draw one on the outline layer and save the board again")
    outer = max(loops, key=lambda q: abs(_area(q)))
    x0, y0, x1, y1 = _extent(outer)
    size = [x1 - x0, y1 - y0]
    if not all(BOARD_SIZE[0] <= v <= BOARD_SIZE[1] for v in size):
        raise ValueError(
            f"Units: the outline measures {size[0]:.4g} × {size[1]:.4g} mm, outside "
            f"{BOARD_SIZE[0]:g}–{BOARD_SIZE[1]:g} mm. The file does not use the units expected for {raw['kind']}"
        )
    border = _flatten(outer)
    inner = [q for q in loops if q is not outer]
    for q in inner:
        if not _inside(q["start"], border):
            raise ValueError(
                f"Several separate outlines: one more at ({q['start'][0]:.2f}, {q['start'][1]:.2f}) mm, outside "
                "the largest one. Keep a single board per file"
            )
    holes, cutouts = list(raw["holes"]), []
    for q in inner + _chain(raw.get("slots", [])):
        circle = _as_circle(q)
        if circle and HOLE_SIZE[0] <= 2 * circle[2] <= HOLE_SIZE[1]:
            holes.append({"x": circle[0], "y": circle[1], "d": 2 * circle[2], "plated": False})
        else:
            cutouts.append(q)

    origin, sign = [(x0 + x1) / 2, (y0 + y1) / 2], raw["ySign"]

    def place(p):
        return [p[0] - origin[0], sign * (p[1] - origin[1])]

    def oriented(q):
        q = _moved({"start": q["start"], "segments": q["segments"]}, place)
        return q if _area(q) > 0 else _reverse(q)

    outline = oriented(outer)
    if thickness is not None:
        thick, origin_of_it = float(thickness), "user"
    elif raw.get("thickness") and THICKNESS[0] <= raw["thickness"] <= THICKNESS[1]:
        thick, origin_of_it = raw["thickness"], "file"
    else:
        thick, origin_of_it = 1.6, "default"
        known = raw.get("thickness")
        warnings.append(
            (f"The layers in the file add up to {known:.2f} mm" if known else "The file has no board thickness")
            + ", 1.6 mm assumed. Set the real one with --thickness"
        )

    found, taken = [], set()
    for hole in holes:
        x, y = place((hole["x"], hole["y"]))
        if any(math.dist((x, y), (h["x"], h["y"])) < 0.05 for h in found):
            continue
        name = hole.get("id") or ""
        if not re.fullmatch(r"H\w*\d+", name) or name in taken:
            name = ""
        taken.add(name)
        found.append({"id": name, "x": x, "y": y, "d": hole["d"], "plated": bool(hole.get("plated"))})
        if hole.get("owner"):
            warnings.append(
                f"A {hole['d']:.2f} mm hole at ({x:.1f}, {y:.1f}) belongs to {hole['owner']}. "
                "Delete it from mountingHoles if no screw goes there"
            )
    free = (f"H{i}" for i in range(1, 10**6) if f"H{i}" not in taken)
    for hole in found:
        hole["id"] = hole["id"] or next(free)

    parts, connectors, seen = [], [], set()
    lost = dict(heights)
    border = _flatten(outline)
    for part in raw["components"]:
        ref = base = re.sub(r"\s+", " ", part["ref"]).strip(" ?*") or "X"
        count = 1
        while ref in seen:
            count += 1
            ref = f"{base}_{count}"
        seen.add(ref)
        a, b = place(part["box"][:2]), place(part["box"][2:])
        box = _bounds([a, b])
        for i in (0, 1):  # a point has no body to keep clear of
            if box[i + 2] - box[i] < 0.1:
                middle = (box[i] + box[i + 2]) / 2
                box[i], box[i + 2] = middle - 0.05, middle + 0.05
        entry = {k: part[k] for k in ("label", "package", "side")}
        entry = {"ref": ref, **entry, "bbox": box}
        lost.pop(ref, None)
        guess = _table_height(part["package"], part["label"])
        if ref in heights:
            entry.update(height=heights[ref], heightSource="user")
        elif part.get("height"):
            entry.update(height=part["height"], heightSource="step")
        elif guess:
            entry.update(height=guess, heightSource="package")
        else:
            entry.update(height=2.0, heightSource="default")
            warnings.append(f"{ref}: height unknown, 2.0 mm assumed")
        plug = _connector(entry, border, thick)
        entry["keepout"] = entry["height"] >= 2.0 or bool(plug)
        parts.append(entry)
        if plug:
            connectors.append(plug)
    warnings += [f"{ref}: no longer on the board, its height of {h:g} mm was dropped" for ref, h in lost.items()]
    return validate_spec(
        {
            "schema": SCHEMA,
            "source": {
                "kind": raw["kind"],
                "file": raw.get("file"),
                "board": raw["board"],
                "time": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
                "origin": origin,
                "ySign": sign,
            },
            "board": {
                "thickness": thick,
                "thicknessSource": origin_of_it,
                "size": size,
                "outline": outline,
                "cutouts": [oriented(q) for q in cutouts],
            },
            "mountingHoles": found,
            "components": parts,
            "connectors": connectors,
            "warnings": warnings,
        }
    )


def _store(project, raw, thickness=None):
    if thickness is not None and not (math.isfinite(thickness) and 0.1 <= thickness <= 10):
        raise ValueError(f"A board thickness of {thickness:g} mm is outside 0.1–10 mm")
    spec = _describe(raw, thickness=thickness, heights=_user_heights(project))
    _write_spec(project, spec)
    return {
        "ok": True,
        "spec": str(_spec_paths(project)[0]),
        "board": {"size": spec["board"]["size"], "thickness": spec["board"]["thickness"]},
        "counts": {
            "holes": len(spec["mountingHoles"]),
            "components": len(spec["components"]),
            "connectors": len(spec["connectors"]),
        },
        "warnings": spec["warnings"],
    }


# ---------------------------------------------------------------- EasyEDA Pro files

# Where the fields sit in the arrays of a Pro v2 file.
V2_FIELDS = {
    "LAYER": {"layerType": 2},
    "LAYER_PHYS": {"thickness": 3},
    "LINE": {"layerId": 4, "startX": 5, "startY": 6, "endX": 7, "endY": 8},
    "ARC": {"layerId": 4, "startX": 5, "startY": 6, "endX": 7, "endY": 8, "angle": 9},
    "POLY": {"layerId": 4, "path": 6},
    "FILL": {"layerId": 4, "path": 7},
    "PAD": {
        "layerId": 4,
        "num": 5,
        "centerX": 6,
        "centerY": 7,
        "padAngle": 8,
        "hole": 9,
        "defaultPad": 10,
        "plated": 15,
    },
    "COMPONENT": {"layerId": 3, "x": 4, "y": 5, "angle": 6, "attrs": 7},
}
V2_FIELDS["CARC"] = V2_FIELDS["ARC"]
LAYERS = {2: "BOTTOM", 3: "TOP_SILK", 4: "BOT_SILK", 11: "OUTLINE", 12: "MULTI", 48: "COMPONENT_SHAPE"}
MOUNTING = re.compile(r"mounting[-_ ]?hole|^H\d+$", re.I)


def _v2_rows(text):
    """["TYPE", …] lines → (type, id, fields)."""
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        try:
            row = json.loads(line)
        except ValueError as exc:
            raise ValueError(f"Line {number} of the EasyEDA document is damaged: {exc}") from exc
        if not isinstance(row, list) or not row:
            continue
        kind = row[0]
        key = row[1] if len(row) > 1 else None
        if kind == "ATTR":
            # Editors write layer and position before the key, the examples of the guide do not.
            at = 7 if len(row) > 8 and isinstance(row[7], str) and not isinstance(row[5], str) else 5
            fields = {"parentId": row[3], "key": row[at], "value": row[at + 1]} if len(row) > at + 1 else {}
        elif kind in ("DOCTYPE", "HEAD"):
            fields = {"value": key}
        else:
            fields = {k: row[i] for k, i in V2_FIELDS.get(kind, {}).items() if i < len(row)}
        yield kind, key if not isinstance(key, (dict, list)) else kind, fields


def _v3_rows(text):
    """{head}||{body}| records → (type, id, ticket, fields); fields is None for a deletion."""
    decoder, at, end = json.JSONDecoder(), 0, len(text)

    def skip(i, signs):
        while i < end and text[i] in signs:
            i += 1
        return i

    while (at := skip(at, " \t\r\n|﻿")) < end:
        try:
            head, at = decoder.raw_decode(text, at)
            at = skip(at, " \t\r\n")
            if text[at : at + 2] != "||":
                raise ValueError("expected || after the head of a record")
            at = skip(at + 2, " \t\r\n")
            body = None
            if at < end and text[at] != "|":
                body, at = decoder.raw_decode(text, at)
        except ValueError as exc:
            line = text.count("\n", 0, at) + 1
            raise ValueError(f"Line {line} of the EasyEDA document is damaged: {exc}") from exc
        if isinstance(head, dict) and "type" in head:
            key = head.get("id")
            yield head["type"], key if not isinstance(key, (dict, list)) else str(key), head.get("ticket") or 0, body or None


def _v3_documents(text, documents):
    current = documents.setdefault(("", ""), {})
    for kind, key, ticket, fields in _v3_rows(text):
        if kind == "DOCHEAD":
            fields = fields or {}
            current = documents.setdefault((fields.get("docType", ""), str(fields.get("uuid", ""))), {})
        elif (kind, key) not in current or ticket >= current[kind, key][0]:
            current[kind, key] = ticket, fields


def _v3_live(rows):
    return [(kind, key, fields) for (kind, key), (_, fields) in rows.items() if isinstance(fields, dict)]


def _layer_number(key):
    """1, "1" or the string '["LAYER",1]' that the editor writes."""
    if isinstance(key, str) and key.startswith("["):
        try:
            key = json.loads(key)[-1]
        except ValueError:
            return None
    try:
        return int(key)
    except (TypeError, ValueError):
        return None


def _layer_types(rows):
    named = {_layer_number(key): f.get("layerType") for kind, key, f in rows if kind == "LAYER"}
    return named if "OUTLINE" in named.values() else {**named, **LAYERS}


def _stack(rows):
    total = sum(float(f.get("thickness") or 0) for kind, _, f in rows if kind == "LAYER_PHYS")
    return total * MIL or None


def _hole(hole):
    """(width, height) in mil, or None. Surface pads carry a hole of width 0."""
    if isinstance(hole, dict):
        hole = [hole.get("holeType"), hole.get("width"), hole.get("height")]
    if not isinstance(hole, list) or len(hole) < 2:
        return None
    w = float(hole[1] or 0)
    h = float(hole[2] or 0) if len(hole) > 2 else w
    return (w, h or w) if w > 0 else None


def _pad_points(f):
    pad = f.get("defaultPad") or {}
    if isinstance(pad, list):
        kind = pad[0] if pad else ""
        path = pad[1] if len(pad) > 1 and isinstance(pad[1], list) else None
        w, h = (0, 0) if path or len(pad) < 3 else (pad[1], pad[1] if kind == "NGON" else pad[2])
    else:
        path, w, h = pad.get("path"), pad.get("width", 0), pad.get("height", pad.get("width", 0))
    center = float(f["centerX"]), float(f["centerY"])
    if path:
        points = [p for q in _polygons(path, 1.0) for p in _flatten(q, 1.0)]
        x0, y0, x1, y1 = _bounds(points)
        # Editor 3.2.149 saves the path where the pad lies. The guide describes it relative to the pad.
        if math.hypot(*center) > 1 and x0 - 1 <= center[0] <= x1 + 1 and y0 - 1 <= center[1] <= y1 + 1:
            return points
    else:
        drill = _hole(f.get("hole")) or (0, 0)
        w, h = float(w or drill[0]) / 2, float(h or drill[1]) / 2
        points = [(-w, -h), (w, -h), (w, h), (-w, h)]
    return [_turn(p, float(f.get("padAngle") or 0), center) for p in points]


def _turn(p, degrees, shift=(0, 0)):
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return [p[0] * c - p[1] * s + shift[0], p[0] * s + p[1] * c + shift[1]]


def _strokes(kind, f, unit):
    if kind == "LINE":
        a, b = (float(f["startX"]) * unit, float(f["startY"]) * unit), (float(f["endX"]) * unit, float(f["endY"]) * unit)
        return [{"start": list(a), "segments": [_line(b)]}]
    if kind in ("ARC", "CARC"):
        a, b = (float(f["startX"]) * unit, float(f["startY"]) * unit), (float(f["endX"]) * unit, float(f["endY"]) * unit)
        return [{"start": list(a), "segments": [_arc(a, b, float(f["angle"]))]}]
    return _polygons(f.get("path"), unit)


def _pro_footprint(rows):
    """Points, holes and slots of a footprint in mil."""
    layers = _layer_types(rows)
    shapes = {"COMPONENT_SHAPE": [], "SILK": []}
    pads, holes, slots = [], [], []
    for kind, _, f in rows:
        if kind == "PAD":
            pads += _pad_points(f)
            size = _hole(f.get("hole"))
            if size:
                holes.append((float(f["centerX"]), float(f["centerY"]), *size, bool(f.get("plated", True)), str(f.get("num", ""))))
        elif kind in ("POLY", "LINE", "ARC", "CARC", "FILL"):
            layer = str(layers.get(_layer_number(f.get("layerId"))))
            if kind == "FILL" and layer == "MULTI":
                slots += _strokes(kind, f, 1.0)
            elif layer == "COMPONENT_SHAPE" or layer.endswith("_SILK"):
                group = shapes["SILK" if layer.endswith("_SILK") else layer]
                group += [p for q in _strokes(kind, f, 1.0) for p in _flatten(q, 1.0)]
    return {"points": pads + (shapes["COMPONENT_SHAPE"] or shapes["SILK"]), "holes": holes, "slots": slots}


def _pro_board(rows, footprints, devices, name):
    """rows: (type, id, fields) of the PCB. footprints: uuid → (title, rows). devices: uuid → attributes."""
    layers = _layer_types(rows)
    pieces, slots, holes, components, warnings = [], [], [], [], []
    attributes, ready = {}, {}
    for kind, _, f in rows:
        if kind == "ATTR" and f.get("parentId") and f.get("key"):
            attributes.setdefault(f["parentId"], {})[f["key"]] = f.get("value")
    for kind, key, f in rows:
        layer = layers.get(_layer_number(f.get("layerId")))
        if kind in ("LINE", "ARC", "CARC", "POLY") and layer == "OUTLINE":
            pieces += _strokes(kind, f, MIL)
        elif kind == "FILL" and layer in ("OUTLINE", "MULTI"):
            slots += _strokes(kind, f, MIL)
        elif kind == "PAD":
            size = _hole(f.get("hole"))
            named = bool(MOUNTING.search(str(f.get("num") or "")))
            if size and _screw_hole(size[0] * MIL, size[1] * MIL, bool(f.get("plated", True)), named):
                holes.append(
                    {
                        "id": str(f.get("num") or ""),
                        "x": float(f["centerX"]) * MIL,
                        "y": float(f["centerY"]) * MIL,
                        "d": size[0] * MIL,
                        "plated": bool(f.get("plated", True)),
                    }
                )
        elif kind == "COMPONENT":
            info = {**(f.get("attrs") or {}), **attributes.get(key, {})}
            device = devices.get(info.get("Device"), {})
            # The editor calls the uuid of the footprint FootprintName.
            wanted = [info.get("FootprintName"), info.get("Footprint"), device.get("Footprint")]
            uuid = next((u for u in wanted if u in footprints), None)
            title, fp_rows = footprints.get(uuid, (str(next((u for u in wanted if u), "")), []))
            if uuid not in ready:
                ready[uuid] = _pro_footprint(fp_rows)
            footprint = ready[uuid]
            at = [float(f.get(k, f.get(other)) or 0) for k, other in (("x", "positionX"), ("y", "positionY"))]
            bottom = layer == "BOTTOM"

            def put(p, at=at, angle=float(f.get("angle") or 0), bottom=bottom):
                return [v * MIL for v in _turn((p[0], -p[1] if bottom else p[1]), angle, at)]

            part = {
                "ref": str(info.get("Designator") or ""),
                "label": str(info.get("Name") or device.get("Name") or ""),
                "package": title,
                "side": "bottom" if bottom else "top",
            }
            if not footprint["points"]:
                warnings.append(f"{part['ref'] or key}: its footprint is missing in the file, size unknown")
            drilled = [((x, y), w, h, plated, num) for x, y, w, h, plated, num in footprint["holes"]]
            for q in footprint["slots"]:
                circle = _as_circle(q)
                if circle:
                    drilled.append((circle[:2], 2 * circle[2], 2 * circle[2], False, ""))
                else:
                    slots.append(_moved(q, put))
            if _add_holes(part, [(put(c), w * MIL, h * MIL, p, n) for c, w, h, p, n in drilled], holes):
                continue
            components.append({**part, "box": _bounds([put(p) for p in footprint["points"]] or [put((0, 0))])})
    return {
        "kind": "easyeda-pro",
        "board": name,
        "ySign": 1,
        "thickness": _stack(rows),
        "pieces": pieces,
        "slots": slots,
        "holes": holes,
        "components": components,
        "warnings": warnings,
    }


def _screw_hole(w, h, plated, named):
    if abs(w - h) > 0.01 or w < HOLE_SIZE[0] - 1e-6:
        return False
    return named or (not plated and w <= HOLE_SIZE[1] + 1e-6)


def _add_holes(part, drilled, holes):
    """Collect the screw holes of a footprint. True if the footprint is nothing but a mounting hole."""
    title = bool(re.search(r"mounting[-_ ]?hole", f"{part['package']} {part['label']}", re.I) or MOUNTING.search(part["package"]))
    alone = title or (bool(re.match(r"^H\d+$", part["ref"], re.I)) and len(drilled) == 1)
    found = [
        {"id": part["ref"] if alone else "", "x": c[0], "y": c[1], "d": w, "plated": plated, "owner": None if alone else part["ref"]}
        for c, w, h, plated, num in drilled
        if _screw_hole(w, h, plated, alone or bool(MOUNTING.search(num)))
    ]
    holes += found
    return alone and bool(found)


def _pro_boards(texts):
    """All boards of a Pro project: [(name, uuid, function that reads it)]."""
    v2, v3, project = {}, {}, {}
    for name, text in texts:
        head = text[:4096].lstrip("﻿ \t\r\n")
        if head.startswith('["'):
            v2[Path(name).stem] = text
        elif re.match(r'\{\s*"', head) and re.search(r"\}\s*\|\|", text[:65536]):
            _v3_documents(text, v3)
        elif Path(name).name == "project.json":
            try:
                project = json.loads(text)
            except ValueError as exc:
                raise ValueError(f"project.json is damaged: {exc}") from exc
    boards = []

    def listed(key):
        value = project.get(key) if isinstance(project, dict) else None
        return value if isinstance(value, dict) else {}

    def title_of(key, uuid):
        value = listed(key).get(uuid)
        if isinstance(value, dict):
            value = value.get("display_title") or value.get("title") or value.get("name")
        return value if isinstance(value, str) else ""

    documents = {}
    for uuid, text in v2.items():
        rows = list(_v2_rows(text))
        kind = next((f["value"] for k, _, f in rows if k == "DOCTYPE"), None)
        head = next((f["value"] for k, _, f in rows if k == "HEAD" and isinstance(f["value"], dict)), {})
        documents[uuid] = str(kind).upper(), str(head.get("title") or ""), rows
    prints = {u: (title_of("footprints", u) or title or u, rows) for u, (k, title, rows) in documents.items() if k == "FOOTPRINT"}
    parts = {}
    for uuid, device in listed("devices").items():
        if isinstance(device, dict):
            parts[uuid] = {"Name": device.get("title"), **(device.get("attributes") or {})}
    for uuid, (kind, title, rows) in documents.items():
        if kind == "PCB":
            name = title_of("pcbs", uuid) or title or uuid
            boards.append((name, uuid, lambda rows=rows, name=name: _pro_board(rows, prints, parts, name)))

    prints3, parts3, titles = {}, {}, {}
    for (kind, uuid), rows in v3.items():
        meta = rows.get(("META", "META"), (0, None))[1] or next(
            (f for (k, _), (_, f) in rows.items() if k == "META" and isinstance(f, dict)), {}
        )
        titles[kind, uuid] = str(meta.get("title") or "")
        if kind == "FOOTPRINT":
            prints3[uuid] = titles[kind, uuid] or uuid, _v3_live(rows)
        elif kind == "DEVICE":
            parts3[uuid] = {"Name": titles[kind, uuid], **(meta.get("attributes") or {})}
    for (kind, uuid), rows in v3.items():
        if kind == "PCB":
            name = titles[kind, uuid] or uuid
            boards.append(
                (name, uuid, lambda rows=rows, name=name: _pro_board(_v3_live(rows), prints3, parts3, name))
            )
    return boards


# ---------------------------------------------------------------- EasyEDA Std


def _svg_path(text, unit):
    """The M, L, H, V, A, C and Z commands that EasyEDA Std writes."""
    tokens = re.findall(r"[A-Za-z]|[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?", text)
    loops, loop, at, mode, i = [], None, [0.0, 0.0], None, 0
    need = {"M": 2, "L": 2, "H": 1, "V": 1, "A": 7, "C": 6}
    while i < len(tokens):
        if tokens[i].isalpha():
            mode = tokens[i]
            i += 1
            if mode in "Zz":
                if loop and loop["segments"] and math.dist(at, loop["start"]) > 1e-9:
                    loop["segments"].append(_line(loop["start"]))
                    at = loop["start"]
                continue
        count = need.get((mode or "?").upper())
        if not count or i + count > len(tokens):
            raise ValueError(f"Unknown drawing command {mode!r} in the board file")
        v = [float(t) for t in tokens[i : i + count]]
        i += count
        relative, command = mode.islower(), mode.upper()
        base = at if relative else [0.0, 0.0]
        if command in "HV":
            end = [base[0] + v[0] * unit, at[1]] if command == "H" else [at[0], base[1] + v[0] * unit]
        else:
            end = [base[0] + v[-2] * unit, base[1] + v[-1] * unit]
        if command == "M":
            loop = {"start": end, "segments": []}
            loops.append(loop)
            mode = "l" if relative else "L"
        elif loop is None:
            raise ValueError("A drawing in the board file does not begin with M")
        elif command == "A":
            loop["segments"] += _svg_arc(at, end, v[0] * unit, v[1] * unit, v[3] != 0, v[4] != 0)
        elif command == "C":
            points = [[base[0] + v[k] * unit, base[1] + v[k + 1] * unit] for k in (0, 2)]
            loop["segments"] += [_line(p) for p in _bezier(at, *points, end)]
        else:
            loop["segments"].append(_line(end))
        at = end
    return [q for q in loops if q["segments"]]


def _svg_arc(a, b, rx, ry, large, positive):
    if abs(rx - ry) > 1e-6 * max(rx, ry, 1e-9):
        raise ValueError("Elliptic arcs in a board outline are not supported")
    chord = math.dist(a, b)
    if chord < 1e-9 or rx <= 0:
        return [_line(b)] if chord else []
    angle = 2 * math.degrees(math.asin(min(1.0, chord / 2 / rx)))
    if large:
        angle = 360 - angle
    return [_arc(a, b, angle if positive else -angle)]


def _std_shape(f, unit):
    """[(layer, loop)] of one drawing element."""
    kind = f[0]
    if kind == "TRACK":
        v = [float(t) * unit for t in f[4].replace(",", " ").split()]
        p = [[v[i], v[i + 1]] for i in range(0, len(v) - 1, 2)]
        return [(f[2], {"start": p[0], "segments": [_line(q) for q in p[1:]]})] if len(p) > 1 else []
    if kind == "ARC":
        return [(f[2], q) for q in _svg_path(f[4], unit)]
    if kind == "CIRCLE":
        return [(f[5], _circle(*(float(t) * unit for t in f[1:4])))]
    if kind == "RECT":
        x, y, w, h = (float(t) * unit for t in f[1:5])
        corners = [[x, y], [x + w, y], [x + w, y + h], [x, y + h]]
        return [(f[5], {"start": corners[0], "segments": [_line(p) for p in (*corners[1:], corners[0])]})]
    return []


def _std_board(data, name):
    unit = STD_UNIT
    pieces, slots, holes, components = [], [], [], []

    def drill(f):
        if f[0] == "HOLE":  # the file stores the radius
            return (float(f[1]) * unit, float(f[2]) * unit), 2 * float(f[3]) * unit, 2 * float(f[3]) * unit, False, ""
        w = 2 * float(f[9] or 0) * unit
        h = float((f[13] if len(f) > 13 else 0) or 0) * unit or w
        plated = not (len(f) > 15 and f[15] == "N")
        return (float(f[2]) * unit, float(f[3]) * unit), w, h, plated, f[8]

    for shape in data.get("shape") or []:
        head, *inner = str(shape).split("#@$")
        f = head.split("~")
        if f[0] == "LIB":
            pairs = f[3].split("`")
            info = dict(zip(pairs[::2], pairs[1::2]))
            points, drilled, layers, texts = [], [], set(), {}
            for item in inner:
                g = item.split("~")
                if g[0] == "PAD":
                    w, h = float(g[4]) * unit / 2, float(g[5]) * unit / 2
                    center = float(g[2]) * unit, float(g[3]) * unit
                    corners = ((-w, -h), (w, -h), (w, h), (-w, h))
                    points += [_turn(p, -float(g[11] or 0), center) for p in corners]
                    layers.add(g[6])
                    if float(g[9] or 0) > 0:
                        drilled.append(drill(g))
                elif g[0] == "HOLE":
                    drilled.append(drill(g))
                elif g[0] == "TEXT" and len(g) > 10:
                    texts[g[1]] = g[10]
                elif g[0] == "SOLIDREGION" and _std_cutout(g):
                    slots += _svg_path(g[3], unit)
                else:
                    for layer, q in _std_shape(g, unit):
                        if layer == "10":
                            pieces.append(q)
                        elif layer in ("3", "4"):
                            points += _flatten(q)
            side = f[7] if len(f) > 7 and f[7] in ("1", "2") else "2" if "2" in layers and "1" not in layers else "1"
            part = {
                "ref": texts.get("P", ""),
                "label": texts.get("N") or info.get("Value") or "",
                "package": info.get("package", ""),
                "side": "bottom" if side == "2" else "top",
            }
            if not _add_holes(part, drilled, holes) and points:
                components.append({**part, "box": _bounds(points)})
        elif f[0] in ("HOLE", "PAD"):
            center, w, h, plated, num = drill(f)
            if _screw_hole(w, h, plated, bool(MOUNTING.search(num))):
                holes.append({"id": num, "x": center[0], "y": center[1], "d": w, "plated": plated})
        elif f[0] == "SOLIDREGION" and _std_cutout(f):
            slots += _svg_path(f[3], unit)
        else:
            pieces += [q for layer, q in _std_shape(f, unit) if layer == "10"]
    return {
        "kind": "easyeda-std",
        "board": name,
        "ySign": -1,
        "thickness": None,
        "pieces": pieces,
        "slots": slots,
        "holes": holes,
        "components": components,
    }


def _std_cutout(f):
    return len(f) > 4 and (f[1] == "11" or f[4] == "npth")


def _std_boards(text, name):
    try:
        data = json.loads(text)
    except ValueError as exc:
        raise ValueError(f"{name} is damaged JSON: {exc}") from exc
    if isinstance(data, dict) and "head" not in data and "dataStr" in data:
        inner = data["dataStr"]
        data = json.loads(inner) if isinstance(inner, str) else inner
    head = data.get("head") if isinstance(data, dict) else None
    if not isinstance(head, dict) or "docType" not in head:
        return None
    if str(head["docType"]) != "3":
        return []
    title = str(data.get("title") or head.get("title") or Path(name).stem)
    return [(title, str(head.get("uuid") or title), lambda: _std_board(data, title))]


# ---------------------------------------------------------------- KiCad


def _s_expression(text):
    stack = [[]]
    for quoted, bracket, word in re.findall(r'("(?:[^"\\]|\\.)*")|([()])|([^\s()"]+)', text):
        if bracket == "(":
            stack.append([])
        elif bracket:
            if len(stack) < 2:
                raise ValueError("The KiCad board has a closing bracket too many")
            done = stack.pop()
            stack[-1].append(done)
        else:
            stack[-1].append(re.sub(r"\\(.)", r"\1", quoted[1:-1]) if quoted else word)
    if len(stack) != 1 or not stack[0]:
        raise ValueError("The KiCad board ends in the middle. Save it again")
    return stack[0][0]


def _all(node, *names):
    return [n for n in node if isinstance(n, list) and n and n[0] in names]


def _one(node, name):
    return next(iter(_all(node, name)), None)


def _xy(node, name):
    found = _one(node, name)
    return [float(found[1]), float(found[2])] if found else None


def _kicad_shape(node):
    """Loose or closed paths of a gr_* or fp_* element, in its own coordinates."""
    kind = node[0].split("_")[1]
    start, mid, end = (_xy(node, k) for k in ("start", "mid", "end"))
    if kind == "line":
        return [{"start": start, "segments": [_line(end)]}]
    if kind == "arc":
        if mid:
            return [{"start": start, "segments": [{"type": "arc", "mid": mid, "to": end}]}]
        # Until KiCad 5: start is the center, end the first point.
        angle = float(_one(node, "angle")[1])
        first = [end[0] - start[0], end[1] - start[1]]
        mid, last = (_turn(first, angle * k, start) for k in (0.5, 1))
        return [{"start": end, "segments": [{"type": "arc", "mid": mid, "to": last}]}]
    if kind == "circle":
        center = _xy(node, "center")
        return [_circle(*center, math.dist(center, end))]
    if kind == "rect":
        x0, y0, x1, y1 = _bounds([start, end])
        radius = _one(node, "radius")
        return [_polygon(["R", x0, y1, x1 - x0, y1 - y0, 0, float(radius[1]) if radius else 0], 1.0)]
    points = _one(node, "pts") or []
    if kind == "curve":
        p = [[float(q[1]), float(q[2])] for q in _all(points, "xy")]
        return [{"start": p[0], "segments": [_line(q) for q in _bezier(*p)]}]
    if kind == "poly":
        path = None
        for q in points[1:]:
            if q[0] == "arc":
                a, m, b = (_xy(q, k) for k in ("start", "mid", "end"))
                path = path or {"start": a, "segments": [], "polygon": True}
                if path["segments"] or math.dist(path["start"], a) > 1e-6:
                    path["segments"].append(_line(a))
                path["segments"].append({"type": "arc", "mid": m, "to": b})
            elif path:
                path["segments"].append(_line((float(q[1]), float(q[2]))))
            else:
                path = {"start": [float(q[1]), float(q[2])], "segments": [], "polygon": True}
        return [path] if path else []
    return []


def _on(node, name):
    return any(name in layer[1:] for layer in _all(node, "layer", "layers"))


def _kicad_board(text, name):
    root = _s_expression(text)
    pieces, holes, components = [], [], []
    drawn = ("line", "arc", "circle", "rect", "poly", "curve")
    for node in _all(root, *(f"gr_{k}" for k in drawn)):
        if _on(node, "Edge.Cuts"):
            pieces += _kicad_shape(node)
    for item in _all(root, "footprint", "module"):
        at = [float(v) for v in _one(item, "at")[1:] if re.fullmatch(r"[-+.\deE]+", v)]
        angle = at[2] if len(at) > 2 else 0.0

        def put(p, at=at, angle=angle):  # y points down, so turning left means a negative angle
            return _turn(p, -angle, at[:2])

        text_of = {}
        for node in _all(item, "property"):
            text_of[node[1]] = node[2]
        for node in _all(item, "fp_text"):
            text_of.setdefault({"reference": "Reference", "value": "Value"}.get(node[1], ""), node[2])
        pads, body, yard, drilled = [], [], [], []
        for node in _all(item, *(f"fp_{k}" for k in drawn)):
            shapes = None
            for layer, group in (("Edge.Cuts", pieces), ("F.Fab", body), ("B.Fab", body), ("F.CrtYd", yard), ("B.CrtYd", yard)):
                if _on(node, layer):
                    shapes = shapes or [_moved(q, put) for q in _kicad_shape(node)]
                    group += shapes if group is pieces else [p for q in shapes for p in _flatten(q)]
        for node in _all(item, "pad"):
            where = [float(v) for v in _one(node, "at")[1:] if re.fullmatch(r"[-+.\deE]+", v)]
            center = put(where)
            w, h = (float(v) / 2 for v in _one(node, "size")[1:3])
            corners = ((-w, -h), (w, -h), (w, h), (-w, h))
            pads += [_turn(p, -(where[2] if len(where) > 2 else 0), center) for p in corners]
            hole = _one(node, "drill")
            size = [float(v) for v in (hole or [])[1:] if isinstance(v, str) and re.fullmatch(r"[\d.]+", v)]
            if size:
                drilled.append((center, size[0], size[-1], node[2] != "np_thru_hole", node[1]))
        layer = _one(item, "layer")
        part = {
            "ref": text_of.get("Reference", ""),
            "label": text_of.get("Value", ""),
            "package": item[1].rpartition(":")[2] if isinstance(item[1], str) else "",
            "side": "bottom" if layer and layer[1] == "B.Cu" else "top",
        }
        if _add_holes(part, drilled, holes):
            continue
        points = body or yard or pads
        if pads or body:  # a logo is only a drawing
            components.append({**part, "box": _bounds(points)})
    general = _one(root, "general")
    thickness = _one(general, "thickness") if general else None
    return {
        "kind": "kicad",
        "board": name,
        "ySign": -1,
        "thickness": float(thickness[1]) if thickness else None,
        "pieces": pieces,
        "holes": holes,
        "components": components,
    }


# ---------------------------------------------------------------- CAD solids


def _edge(edge):
    """A cadquery edge as a path, or a whole circle."""
    kind = edge.geomType()
    if kind == "CIRCLE" and edge.IsClosed():
        c = edge.arcCenter()
        return _circle(c.x, c.y, edge.radius())
    start, end = (edge.positionAt(t).toTuple()[:2] for t in (0, 1))
    if kind == "LINE":
        return {"start": list(start), "segments": [_line(end)]}
    if kind == "CIRCLE":
        mid = edge.positionAt(0.5).toTuple()[:2]
        return {"start": list(start), "segments": [{"type": "arc", "mid": list(mid), "to": list(end)}]}

    def split(t0, p0, t1, p1, depth=0):
        t = (t0 + t1) / 2
        p = edge.positionAt(t).toTuple()[:2]
        off = math.dist(p, ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2))
        if depth > 12 or (depth > 2 and off <= CHORD):
            return [p1]
        return split(t0, p0, t, p, depth + 1) + split(t, p, t1, p1, depth + 1)

    return {"start": list(start), "segments": [_line(p) for p in split(0.0, start, 1.0, end)]}


def _face_loops(face):
    """Outer loop and inner loops of a horizontal face."""
    outer = _chain([_edge(e) for e in face.outerWire().Edges()])
    if len(outer) != 1:
        raise ValueError("The outline of the board crosses itself")
    return outer[0], [loop for wire in face.innerWires() for loop in _chain([_edge(e) for e in wire.Edges()])]


def _step_board(path, name):
    import cadquery as cq

    named = []
    try:
        for shape, label, place, _ in cq.Assembly.importStep(str(path)):
            named.append((label.rpartition("/")[2], [s.moved(place) for s in shape.Solids()]))
    except Exception:  # files without an assembly structure
        named = []
    if not any(solids for _, solids in named):
        shapes = cq.importers.importStep(str(path)).vals()
        named = [("", [s]) for shape in shapes for s in shape.Solids()]
    best = None
    for index, (_, solids) in enumerate(named):
        for solid in solids:
            box = solid.BoundingBox()
            if not THICKNESS[0] - 1e-6 <= box.zlen <= THICKNESS[1] + 1e-6:
                continue
            for face in solid.Faces():
                if face.geomType() == "PLANE" and face.normalAt().z > 0.999 and abs(face.Center().z - box.zmax) < 1e-4:
                    if best is None or face.Area() > best[0]:
                        best = face.Area(), index, solid, face, box
    if best is None:
        raise ValueError(
            f"No flat board of {THICKNESS[0]:g}–{THICKNESS[1]:g} mm in the XY plane found in {path.name}"
        )
    _, chosen, board, face, box = best
    outer, inner = _face_loops(face)
    holes, slots = [], []
    for loop in inner:
        circle = _as_circle(loop)
        if circle is None or 2 * circle[2] > HOLE_SIZE[1]:
            slots.append(loop)
        elif 2 * circle[2] >= HOLE_SIZE[0]:
            holes.append({"x": circle[0], "y": circle[1], "d": 2 * circle[2], "plated": False})
    components = []
    for index, (label, solids) in enumerate(named):
        solids = [s for s in solids if not (index == chosen and s.isSame(board))]
        if not solids:
            continue
        boxes = [s.BoundingBox() for s in solids]
        above = max(b.zmax for b in boxes) - box.zmax
        below = box.zmin - min(b.zmin for b in boxes)
        height = max(above, below)
        if height < 0.05:  # copper, silkscreen, or a body that lies inside the board
            continue
        generic = not label or re.match(r"^(?:=>|solid|compound|part|component|open cascade)", label, re.I)
        components.append(
            {
                "ref": f"S{len(components) + 1}" if generic else label,
                "label": "" if generic else label,
                "package": "",
                "side": "top" if above >= below else "bottom",
                "height": height,
                "box": _bounds([p for b in boxes for p in ((b.xmin, b.ymin), (b.xmax, b.ymax))]),
            }
        )
    return {
        "kind": "step",
        "board": name,
        "ySign": 1,
        "thickness": box.zlen,
        "pieces": [outer],
        "slots": slots,
        "holes": holes,
        "components": components,
    }


# ---------------------------------------------------------------- import


def _members(archive):
    """Text members of a ZIP, read in memory. The sizes in its directory are not trusted."""
    listed = archive.infolist()
    if len(listed) > MAX_MEMBERS:
        raise ValueError(f"The archive has {len(listed)} members, more than {MAX_MEMBERS}")
    if sum(i.file_size for i in listed) > MAX_BYTES:
        raise ValueError(f"The archive unpacks to more than {MAX_BYTES // 2**20} MB")
    left = MAX_BYTES
    for item in listed:
        if item.is_dir():
            continue
        if item.flag_bits & 1:
            raise ValueError("The archive is protected with a password. Save it without one")
        with archive.open(item) as stream:
            head = stream.read(4096)
            left -= len(head)
            if head.lstrip(b"\xef\xbb\xbf \t\r\n")[:1] not in (b"[", b"{"):
                continue
            rest = stream.read(left + 1)
        left -= len(rest)
        if left < 0:
            raise ValueError(f"The archive unpacks to more than {MAX_BYTES // 2**20} MB")
        try:
            yield item.filename, (head + rest).decode("utf-8-sig")
        except UnicodeDecodeError:
            continue


def _boards(path):
    """[(name, uuid, function that reads it)] by content. The extension only helps a person."""
    if path.stat().st_size > MAX_BYTES:
        raise ValueError(f"{path.name} is larger than {MAX_BYTES // 2**20} MB")
    data = path.read_bytes()
    if data[:4] in (b"PK\x03\x04", b"PK\x05\x06"):
        try:
            with zipfile.ZipFile(io.BytesIO(data)) as archive:
                texts = list(_members(archive))
        except (zipfile.BadZipFile, NotImplementedError, RuntimeError, EOFError) as exc:
            raise ValueError(f"{path.name} is a damaged archive: {exc}") from exc
        found = _pro_boards(texts)
        for name, text in texts:
            if '"docType"' in text and "||" not in text[:65536] and text.lstrip().startswith("{"):
                found += _std_boards(text, name) or []
        if not found:
            raise ValueError(f"{path.name} contains no EasyEDA board that this version understands")
        return found
    try:
        text = data.decode("utf-8-sig")
    except UnicodeDecodeError as exc:
        raise ValueError(f"{path.name} is no board file: neither an archive nor text") from exc
    head = text[:4096].lstrip()
    if head.startswith("ISO-10303-21"):
        return [(path.stem, path.stem, lambda: _step_board(path, path.stem))]
    if head.startswith("(kicad_pcb"):
        return [(path.stem, path.stem, lambda: _kicad_board(text, path.stem))]
    if head.startswith("{"):
        found = _std_boards(text, path.name) if "||" not in head else _pro_boards([(path.name, text)])
        if found:
            return found
        if found == []:
            raise ValueError(f"{path.name} is an EasyEDA document, but not a board. Export the PCB")
    elif head.startswith('["'):
        found = _pro_boards([(path.name, text)])
        if found:
            return found
    raise ValueError(
        f"{path.name}: unknown layout. Known are EasyEDA Pro .epro and .epro2, EasyEDA Std JSON, "
        ".kicad_pcb and STEP"
    )


def import_pcb(project, file, *, board=None, thickness=None) -> dict:
    project, path = Path(project).resolve(), Path(file).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f"No such file: {path}")
    found = _boards(path)
    names = ", ".join(name for name, _, _ in found)
    if board is not None:
        found = [b for b in found if board in b[:2]]
        if not found:
            raise ValueError(f"No board named {board!r}. This file has: {names}")
    if len(found) > 1:
        ids = ", ".join(f"{name} ({uuid})" for name, uuid, _ in found)
        raise ValueError(f"The file has several boards. Choose one with --board: {ids}")
    try:
        raw = found[0][2]()
    except (KeyError, IndexError, TypeError, AttributeError) as exc:
        raise ValueError(f"{path.name} has an unknown layout ({type(exc).__name__}: {exc})") from exc
    return _store(project, {**raw, "file": path.name}, thickness)


# ---------------------------------------------------------------- live bridge


class BridgeError(ValueError):
    """The bridge or the editor did not answer as expected."""

    def __init__(self, message, connected=True):
        super().__init__(message)
        self.connected = connected


def _request(port, method, path, body=None, timeout=1.0):
    # http.client instead of urllib: a proxy in the environment must not see this.
    link = http.client.HTTPConnection(HOST, port, timeout=timeout)
    try:
        data = None if body is None else json.dumps(body).encode()
        link.request(method, path, data, {"Content-Type": "application/json"} if data else {})
        reply = link.getresponse()
        return reply.status, json.loads(reply.read() or b"null")
    finally:
        link.close()


def find_bridge(timeout=0.4) -> dict | None:
    def ask(port):
        try:
            status, health = _request(port, "GET", "/health", timeout=timeout)
        except (OSError, ValueError, http.client.HTTPException):
            return None
        good = status == 200 and isinstance(health, dict) and health.get("service") == SERVICE
        return {"port": port, "health": health} if good else None

    with ThreadPoolExecutor(len(PORTS)) as pool:  # one hanging port must not cost the time of all
        return next((found for found in pool.map(ask, PORTS) if found), None)


def start_bridge() -> dict:
    running = find_bridge()
    if running:
        return running
    if not BRIDGE_SCRIPT.is_file():
        raise ValueError(f"The bridge of the easyeda-api skill is missing: {BRIDGE_SCRIPT}")
    node = shutil.which("node") or shutil.which("node", path="/opt/homebrew/bin:/usr/local/bin")
    if not node:
        raise ValueError("The bridge needs Node.js 18 or newer")
    deadline = time.monotonic() + 6
    with tempfile.TemporaryFile() as log:
        process = subprocess.Popen(
            [node, str(BRIDGE_SCRIPT)],
            cwd=BRIDGE_SCRIPT.parent,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=log,
            start_new_session=True,
        )
        while time.monotonic() < deadline:
            found = find_bridge(0.3)
            if found:
                return found
            if process.poll():
                log.seek(0)
                why = log.read(4000).decode("utf-8", "replace").strip().splitlines()
                raise ValueError(f"The bridge stopped at once: {next((w for w in why if 'Error' in w), 'no message')}")
            time.sleep(0.1)
        process.terminate()
    raise ValueError("The bridge did not answer within 6 seconds")


def execute(port: int, code: str, window: str | None = None, timeout=35.0):
    body = {"code": code, **({"windowId": window} if window else {})}
    try:
        status, reply = _request(port, "POST", "/execute", body, timeout)
    except TimeoutError as exc:
        raise BridgeError(f"EasyEDA did not answer within {timeout:g} seconds") from exc
    except (OSError, ValueError, http.client.HTTPException) as exc:
        raise BridgeError(f"The bridge broke off: {exc}", connected=False) from exc
    if status == 200 and isinstance(reply, dict) and reply.get("success"):
        return reply.get("result")
    why = reply.get("error") if isinstance(reply, dict) else None
    raise BridgeError(str(why or f"The bridge answered with status {status}"), connected=status != 503)


def status() -> dict:
    script = str(BRIDGE_SCRIPT) if BRIDGE_SCRIPT.is_file() else None
    result = {"ok": True, "state": "offline", "bridge": {"port": None, "script": script}, "windows": [], "activeWindowId": None}
    found = find_bridge()
    if not found:
        result["hint"] = (
            "The bridge is not running. Use pull --start-bridge, or import a saved board file."
            if script
            else "The easyeda-api skill with the bridge is not installed. Import a saved board file instead."
        )
        return result
    result["bridge"]["port"] = found["port"]
    try:
        _, listed = _request(found["port"], "GET", "/eda-windows", timeout=1.0)
        result["windows"] = [w for w in listed["windows"] if w.get("connected", True)]
        result["activeWindowId"] = listed.get("activeWindowId")
    except (OSError, ValueError, KeyError, TypeError, AttributeError, http.client.HTTPException):
        pass
    if result["windows"]:
        result["state"] = "connected"
        result["hint"] = "Open the board in EasyEDA Pro, then pull."
    else:
        result["state"] = "bridge_only"
        result["hint"] = f"No EasyEDA Pro window is connected. Open EasyEDA Pro with the extension {EXTENSION}"
    return result


def _refusal(state, error, hint, **more):
    return {"ok": False, "state": state, "error": error, "hint": hint, "fallback": FALLBACK, **more}


def _window(window, start):
    """(port, window id, None) or (None, None, answer)."""
    if start:
        until = time.monotonic() + 4.5
        try:
            start_bridge()
        except ValueError as exc:
            return None, None, _refusal("offline", str(exc), "Import a saved board file instead.")
        now = status()
        while now["state"] == "bridge_only" and time.monotonic() < until:  # the extension looks for the bridge
            time.sleep(0.3)
            now = status()
    else:
        now = status()
    if now["state"] != "connected":
        error = "The EasyEDA bridge is not running" if now["state"] == "offline" else "No EasyEDA window is connected"
        return None, None, _refusal(now["state"], error, now["hint"])
    ids = [w.get("windowId") for w in now["windows"]]
    if (window is None and len(ids) > 1) or (window is not None and window not in ids):
        error = f"No EasyEDA window {window}" if window else f"{len(ids)} EasyEDA windows are connected"
        return None, None, _refusal("connected", error, "Choose one with --window ID.", windows=now["windows"])
    return now["bridge"]["port"], window or ids[0], None


NEED_BOARD = (
    "const doc = await eda.dmt_SelectControl.getCurrentDocumentInfo(); "
    "if (!doc || doc.documentType !== EDMT_EditorDocumentType.PCB) { "
    'return { ok: false, error: "No PCB document is active in EasyEDA" }; } '
)

PULL_SCRIPT = NEED_BOARD + " ".join(
    """
const layer = EPCB_LayerId.BOARD_OUTLINE;
const info = await eda.dmt_Pcb.getCurrentPcbInfo();
const polylines = await eda.pcb_PrimitivePolyline.getAll(undefined, layer) || [];
const lines = await eda.pcb_PrimitiveLine.getAll(undefined, layer) || [];
const arcs = await eda.pcb_PrimitiveArc.getAll(undefined, layer) || [];
const pads = await eda.pcb_PrimitivePad.getAll() || [];
const components = await eda.pcb_PrimitiveComponent.getAll() || [];
const pad = (p) => ({ num: p.getState_PadNumber(), x: p.getState_X(), y: p.getState_Y(),
  hole: p.getState_Hole(), plated: p.getState_Metallization() });
const parts = await Promise.all(components.map(async (c) => {
  const footprint = c.getState_Footprint() || {};
  const part = { ref: c.getState_Designator() || "", label: c.getState_Name() || "", package: footprint.name || "",
    side: c.getState_Layer() === EPCB_LayerId.BOTTOM ? "bottom" : "top",
    box: await eda.pcb_Primitive.getPrimitivesBBox([c.getState_PrimitiveId()]), pads: [] };
  if (/mounting[-_ ]?hole/i.test(part.package + " " + part.label) || /^H[0-9]+$/i.test(part.ref)) {
    part.pads = (await c.getAllPins() || []).map(pad);
  }
  return part;
}));
const source = await eda.sys_FileManager.getDocumentSource() || "";
return { ok: true, name: info ? info.name : "",
  polylines: polylines.map((p) => p.getState_Polygon().getSource()),
  lines: lines.map((p) => [p.getState_StartX(), p.getState_StartY(), p.getState_EndX(), p.getState_EndY()]),
  arcs: arcs.map((p) => [p.getState_StartX(), p.getState_StartY(), p.getState_EndX(), p.getState_EndY(), p.getState_ArcAngle()]),
  pads: pads.map(pad), components: parts,
  stack: source.split("\\n").filter((row) => row.includes("LAYER_PHYS")) };
""".split()
)


def _live_board(answer):
    ends = ("startX", "startY", "endX", "endY", "angle")
    pieces = [q for path in answer["polylines"] for q in _polygons(path, MIL)]
    pieces += [q for row in answer["lines"] for q in _strokes("LINE", dict(zip(ends, row)), MIL)]
    pieces += [q for row in answer["arcs"] for q in _strokes("ARC", dict(zip(ends, row)), MIL)]
    holes, components, warnings = [], [], []

    def drilled(pads):
        for p in pads:
            size = _hole(p["hole"])
            if size:
                yield (p["x"] * MIL, p["y"] * MIL), size[0] * MIL, size[1] * MIL, bool(p["plated"]), str(p["num"] or "")

    for center, w, h, plated, num in drilled(answer["pads"]):
        if _screw_hole(w, h, plated, bool(MOUNTING.search(num))):
            holes.append({"id": num, "x": center[0], "y": center[1], "d": w, "plated": plated})
    for c in answer["components"]:
        part = {k: str(c[k] or "") for k in ("ref", "label", "package", "side")}
        if _add_holes(part, list(drilled(c["pads"])), holes):
            continue
        box = c["box"]
        if not box:
            warnings.append(f"{part['ref']}: EasyEDA gave no size, left out")
            continue
        components.append({**part, "box": [box[k] * MIL for k in ("minX", "minY", "maxX", "maxY")]})
    text = "\n".join(answer["stack"])
    if text.lstrip().startswith("{"):
        documents = {}
        _v3_documents(text, documents)
        rows = [row for part in documents.values() for row in _v3_live(part)]
    else:
        rows = list(_v2_rows(text))
    return {
        "kind": "easyeda-live",
        "file": None,
        "board": str(answer["name"] or "PCB"),
        "ySign": 1,
        "thickness": _stack(rows),
        "pieces": pieces,
        "holes": holes,
        "components": components,
        "warnings": warnings,
    }


def pull(project, *, window=None, start=False, scaffold=False) -> dict:
    project = Path(project).resolve()
    port, chosen, refusal = _window(window, start)
    if refusal:
        return refusal
    try:
        answer = execute(port, PULL_SCRIPT, chosen)
    except BridgeError as exc:
        state = "connected" if exc.connected else "bridge_only"
        return _refusal(state, str(exc), "Open the board in EasyEDA Pro and try again, or import a saved file.")
    if not isinstance(answer, dict) or not answer.get("ok"):
        why = answer.get("error") if isinstance(answer, dict) else None
        return _refusal("connected", why or "EasyEDA returned nothing", "Open the PCB in EasyEDA Pro and make it the active tab.")
    try:
        raw = _live_board(answer)
    except (KeyError, IndexError, TypeError) as exc:
        raise ValueError(f"EasyEDA answered in an unknown form ({type(exc).__name__}: {exc})") from exc
    result = _store(project, raw)
    return _with_enclosure(project, result) if scaffold else result


# ---------------------------------------------------------------- enclosure

DESIGN = '''"""Two-part case for a circuit board, scaffolded by "open3dbuilds easyeda enclosure". Change it freely.

Everything about the board comes from inputs/pcb_spec.json, so a new import of the board changes the case too.
Design coordinates are those of the spec, moved up by wall + standoff: z = 0 is the underside of the case.
"""

import json
import math
import re

import cadquery as cq

LID = "@@LID@@"  # auto, screw or snap
LAP = 2.0  # mm that the halves overlap; less than the lowest side opening is high, so the board drops in from above
SEAM = 0.5  # mm below the top of the board
BOSS_WALL = 1.2  # mm of plastic around a screw, three lines of a 0.4 mm nozzle
SCREWS = (5, 4, 3, 2.5, 2, 1.6, 1.4)
LENGTHS = (4, 5, 6, 8, 10, 12, 14, 16, 18, 20, 25, 30, 35, 40, 45, 50)
DRAWN = 150  # components; beyond that only the tall ones are shown


# Outline of the board


def edges_of(loop, z=0.0):
    edges, a = [], loop["start"]
    for s in loop["segments"]:
        b = s["to"]
        if math.dist(a, b) > 1e-6:
            start, end = cq.Vector(*a, z), cq.Vector(*b, z)
            arc = s["type"] == "arc"
            edges.append(
                cq.Edge.makeThreePointArc(start, cq.Vector(*s["mid"], z), end) if arc else cq.Edge.makeLine(start, end)
            )
        a = b
    return edges


def wire(loop, z=0.0):
    return cq.Wire.assembleEdges(edges_of(loop, z))


def flat(edges):
    """Edges in their order as points, at most 0.5 mm apart."""
    points = []
    for edge in edges:
        steps = max(1, math.ceil(edge.Length() / 0.5))
        points += [edge.positionAt(i / steps).toTuple()[:2] for i in range(steps)]
    return points


def distance(p, points):
    best = math.inf
    for a, b in zip(points, points[1:] + points[:1]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy or 1)))
        best = min(best, math.dist(p, (a[0] + t * dx, a[1] + t * dy)))
    return best


def inside(p, points):
    odd = False
    for a, b in zip(points, points[1:] + points[:1]):
        if (a[1] > p[1]) != (b[1] > p[1]) and p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]:
            odd = not odd
    return odd


def with_overhang(outline, boxes):
    """The board plus the parts that hang over its edge, as edges in order against the clock."""
    body = prism(wire(outline), 0, 1)
    for x0, y0, x1, y1 in boxes:
        body = body.union(cq.Workplane("XY", origin=((x0 + x1) / 2, (y0 + y1) / 2, 0)).rect(x1 - x0, y1 - y0).extrude(1))
    face = body.faces("<Z").val()
    left, at = list(face.outerWire().Edges()), None
    ordered = [left.pop(0)]
    while left:
        at = ordered[-1].endPoint().toTuple()
        near = min(left, key=lambda e: min(math.dist(at, e.startPoint().toTuple()), math.dist(at, e.endPoint().toTuple())))
        left.remove(near)
        ordered.append(near if math.dist(at, near.startPoint().toTuple()) < 1e-3 else backwards(near))
    points = flat(ordered)
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1]))
    return ordered if area > 0 else [backwards(e) for e in reversed(ordered)]


def backwards(edge):
    start, middle, end = (edge.positionAt(t) for t in (0, 0.5, 1))
    if edge.geomType() == "LINE":
        return cq.Edge.makeLine(end, start)
    return cq.Edge.makeThreePointArc(end, middle, start)


def grown(edges, points, by):
    """The outline, larger by a margin on every side."""
    base = cq.Wire.assembleEdges(edges)
    area = cq.Face.makeFromWires(base).Area()
    target = area + base.Length() * by + math.pi * by * by
    try:
        found = base.offset2D(by, "arc")
        if len(found) == 1 and abs(cq.Face.makeFromWires(found[0]).Area() / target - 1) < 0.02:
            return found[0]
    except Exception:  # the CAD kernel refuses some outlines, polygons always work
        pass
    from shapely.geometry import Polygon

    ring = Polygon(points).buffer(by, quad_segs=16).simplify(0.01).exterior.coords
    return cq.Wire.makePolygon([cq.Vector(*p, 0) for p in ring[:-1]], close=True)


def prism(profile, low, high):
    solid = cq.Solid.extrudeLinear(profile, [], cq.Vector(0, 0, high - low))
    return cq.Workplane(obj=solid.moved(cq.Location(cq.Vector(0, 0, low))))


def rod(x, y, r, low, high):
    return cq.Workplane("XY", origin=(x, y, low)).circle(r).extrude(high - low)


def softened(body, face, size):
    try:
        return body.faces(face).edges().chamfer(size)
    except Exception:  # an outline with very short edges keeps its sharp corner
        return body


def whole(body, name, footprint=None):
    """One solid. Drops slivers that an opening may leave, but nothing that matters."""
    solids = sorted(body.val().Solids(), key=lambda s: -s.Volume())
    if any(not s.isValid() or not s.Volume() > 0 for s in solids):
        raise ValueError(f"{name}: invalid solid or non-positive volume")
    if not solids or sum(s.Volume() for s in solids[1:]) > 0.01 * solids[0].Volume():
        raise ValueError(f"{name} falls into {len(solids)} pieces, two openings are too close to each other")
    if footprint is not None:
        box = solids[0].BoundingBox()
        if (box.xmin > footprint.xmin + 1e-5 or box.xmax < footprint.xmax - 1e-5
                or box.ymin > footprint.ymin + 1e-5 or box.ymax < footprint.ymax - 1e-5):
            raise ValueError(f"{name}: shell does not cover the board footprint")
    return body if len(solids) == 1 else cq.Workplane(obj=solids[0])


# The board and what is on it


def name_parts(refs):
    """Component names as part ids, unique without regard to case."""
    ids, used = {}, set()
    for ref in refs:
        base = tag = re.sub(r"[^A-Za-z0-9_-]", "_", ref)[:48]
        count = 1
        while tag.lower() in used:
            count += 1
            tag = f"{base}_{count}"
        used.add(tag.lower())
        ids[ref] = tag
    return ids


def to_box(p, box):
    return math.hypot(max(box[0] - p[0], 0, p[0] - box[2]), max(box[1] - p[1], 0, p[1] - box[3]))


def body_of(part, plug, under, over):
    x0, y0, x1, y1 = part["bbox"]
    h = part["height"]
    low = over if part["side"] == "top" else under - h
    side = plug["side"] if plug else ""
    if plug and side[1] in "xy" and plug["overhang"] > 0:  # only the shell passes the wall, not the solder tabs
        if side[1] == "x":
            spare = max(0, y1 - y0 - plug["opening"][0]) / 2
            y0, y1 = y0 + spare, y1 - spare
        else:
            spare = max(0, x1 - x0 - plug["opening"][0]) / 2
            x0, x1 = x0 + spare, x1 - spare
    wide = y1 - y0 if side[1:] == "x" else x1 - x0
    if plug and plug["shape"] == "slot" and side[1] in "xy" and wide > h * 1.05:
        start, middle, deep = (x0, (y0 + y1) / 2, x1 - x0) if side[1] == "x" else (y0, (x0 + x1) / 2, y1 - y0)
        return along(side[1], start, middle, low + h / 2, wide, h, "slot", deep)
    return cq.Workplane("XY", origin=((x0 + x1) / 2, (y0 + y1) / 2, low)).rect(x1 - x0, y1 - y0).extrude(h)


def along(axis, start, middle, z, wide, high, shape, length):
    """A bar of the given cross section along x or y. A negative length runs backwards."""
    origin = (start, middle, z) if axis == "x" else (middle, start, z)
    # The profile's own x axis is horizontal and its y axis points up.
    normal, right = ((1, 0, 0), (0, 1, 0)) if axis == "x" else ((0, -1, 0), (1, 0, 0))
    plane = cq.Workplane(cq.Plane(origin=origin, xDir=right, normal=normal))
    if shape == "circle" or (shape == "slot" and abs(wide - high) < 0.01):
        profile = plane.circle(max(wide, high) / 2)
    elif shape == "slot":
        profile = plane.slot2D(wide, high) if wide > high else plane.slot2D(high, wide, 90)
    else:
        profile = plane.rect(wide, high)
    return profile.extrude(length if axis == "x" else -length)


def opening_of(plug, points, around, reach, clearance, under, low, high):
    """The tool that cuts the way out for one connector."""
    w, h = (v + 2 * clearance for v in plug["opening"])
    x, y = plug["center"]
    side, shape = plug["side"], plug["shape"]
    if side[1] == "z":
        plane = cq.Workplane("XY", origin=(x, y, high if side == "+z" else low - 1))
        if shape == "slot" and abs(w - h) > 0.01:
            profile = plane.slot2D(max(w, h), min(w, h), 0 if w > h else 90)
        else:
            profile = plane.rect(w, h) if shape == "rect" else plane.circle(max(w, h) / 2)
        return profile.extrude(reach)
    axis = "xy".index(side[1])
    sign = 1 if side[0] == "+" else -1
    middle = (x, y)[1 - axis]
    near = [p[axis] * sign for p in points if abs(p[1 - axis] - middle) <= max(w / 2, 0.6)]
    near = [v for v in near if v > (x, y)[axis] * sign] or [max(p[axis] * sign for p in points)]
    far = max(p[axis] * sign for p in around) + reach
    start = min(near) - 0.2
    return along(side[1], start * sign, middle, under + plug["zCenter"], w, h, shape, (far - start) * sign)


def screw_for(d):
    return next((m for m in SCREWS if m <= d - 0.1 + 1e-9), round(d - 0.2, 2))


def build(d):
    spec = json.loads(d.input("pcb_spec.json").read_text("utf-8"))
    board, parts, plugs = spec["board"], spec["components"], {c["ref"]: c for c in spec["connectors"]}
    outline, thick = board["outline"], board["thickness"]
    points = flat(edges_of(outline))
    d.title = f"Case for {spec['source'].get('board') or 'a circuit board'}"
    d.summary = f"Two-part case for a {board['size'][0]:.1f} × {board['size'][1]:.1f} × {thick:g} mm circuit board."

    tallest = max((p["height"] for p in parts if p["side"] == "top"), default=0)
    deepest = max((p["height"] for p in parts if p["side"] == "bottom"), default=0)
    lift = max(3.0, math.ceil((deepest + 1) * 10) / 10)
    wall = d.param("wall", 2.0, 1.2, 4, label="Wall thickness", step=0.2)
    clearance = d.param("clearance", 0.5, 0.2, 1.5, label="Gap around the board and connectors")
    lid_gap = d.param("lid_gap", 0.2, 0.1, 0.5, label="Gap between the halves, per side", step=0.05)
    standoff = d.param("standoff", lift, min(lift, max(2.0, round(deepest + 0.5, 1))), lift + 10, label="Room below the board")
    headroom = d.param("headroom", 1.0, 0.5, 10, label="Room above the tallest part")

    under = wall + standoff  # underside of the board
    over = under + thick
    seam = over - SEAM
    # The rim of the lower half needs its own height even above a board with only flat parts.
    ceiling = over + max(tallest + max(headroom, clearance), LAP - SEAM + 0.8)
    top = ceiling + wall

    # A part without a connector that hangs over the edge, such as an antenna, needs a bay in the case.
    over_edge = []
    for p in parts:
        x0, y0, x1, y1 = p["bbox"]
        out = [q for q in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)) if not inside(q, points)]
        if p["ref"] not in plugs and max((distance(q, points) for q in out), default=0) > 0.15:
            over_edge.append(p)
    border = with_overhang(outline, [p["bbox"] for p in over_edge]) if over_edge else edges_of(outline)
    around = flat(border) if over_edge else points
    half = (wall - lid_gap) / 2  # each half of the lap joint
    inner = grown(border, around, clearance)
    rim = grown(border, around, clearance + half)
    skirt = grown(border, around, clearance + half + lid_gap)
    outer = grown(border, around, clearance + wall)

    def free(p, side):
        """Distance to the nearest component on one side. Connectors count twice, their pins go through."""
        near = [to_box(p, q["bbox"]) for q in parts if q["side"] == side or q["ref"] in plugs]
        return min(near, default=1e3)

    bosses, thin = [], []
    for hole in spec["mountingHoles"]:
        p, size = (hole["x"], hole["y"]), screw_for(hole["d"])
        blocked = min((to_box(p, q["bbox"]) for q in parts if q["side"] == "bottom"), default=1e3)
        ring = min(max(1.6, 0.5 * size), blocked - 0.2 - 0.425 * size)
        if ring >= BOSS_WALL:
            above = min((to_box(p, q["bbox"]) for q in parts if q["side"] == "top"), default=1e3)
            post = min(size / 2 + 0.2 + 1.6, above - 0.3, distance(p, points) + clearance - lid_gap)
            bosses.append({"at": p, "size": size, "ring": ring, "post": post})
        else:
            thin.append(hole["id"])
    screwed = LID != "snap" and len(bosses) >= 2

    def rests(side, inset, r, count=4):
        """Free places near the corners, a little inside the edge."""
        found = []
        for i, p in enumerate(points):
            a, b = points[i - 2], points[(i + 2) % len(points)]
            n = math.dist(a, b) or 1
            q = (p[0] - (b[1] - a[1]) / n * inset, p[1] + (b[0] - a[0]) / n * inset)
            clear = inside(q, points) and distance(q, points) > inset * 0.95 and free(q, side) > r + 0.3
            if clear and all(math.dist(q, (h["x"], h["y"])) > r + h["d"] / 2 + 0.3 for h in spec["mountingHoles"]):
                found.append(q)
        chosen = [b["at"] for b in bosses]
        start = len(chosen)
        for x, y in ((-1, -1), (1, 1), (1, -1), (-1, 1)):
            corner = (x * board["size"][0] / 2, y * board["size"][1] / 2)
            near = [q for q in found if all(math.dist(q, c) > 3 * r for c in chosen)]
            near = [q for q in near if math.dist(q, corner) < min(board["size"]) / 2]
            if near:
                chosen.append(min(near, key=lambda q: math.dist(q, corner)))
        while len(chosen) < count - 1:
            near = [q for q in found if all(math.dist(q, c) > 3 * r for c in chosen)]
            if not near:
                break
            chosen.append(max(near, key=lambda q: min((math.dist(q, c) for c in chosen), default=0)))
        return chosen[start:]

    # Lower half: a tray whose rim goes into the lid
    lower = softened(prism(outer, 0, seam), "<Z", 0.4)
    lower = lower.union(prism(rim, wall, seam + LAP)).cut(prism(inner, wall, seam + LAP + 1))
    hull = prism(outer, 0, top)
    for b in bosses:
        r = 0.425 * b["size"] + b["ring"]
        lower = lower.union(rod(*b["at"], r, wall / 2, under).intersect(hull))
        lower = lower.cut(rod(*b["at"], 0.425 * b["size"], 0.8, under + 1))
    ledges = rests("bottom", 0.8, 2.0) if len(bosses) < 2 else []
    for p in ledges:
        lower = lower.union(rod(*p, 2.0, wall / 2, under).intersect(hull))

    # Lid: a cap whose skirt goes around the rim
    lid = softened(prism(outer, seam, top), ">Z", 0.6)
    lid = lid.cut(prism(skirt, seam - 1, seam + LAP + lid_gap)).cut(prism(inner, seam - 1, ceiling))
    if screwed:
        for b in bosses:
            if b["post"] >= b["size"] / 2 + 0.2 + 0.8:
                lid = lid.union(rod(*b["at"], b["post"], over + lid_gap, top - wall / 2))
            lid = lid.cut(rod(*b["at"], b["size"] / 2 + 0.2, over, top + 1))
    else:
        for p in rests("top", 2.2, 1.6):
            r = min(1.6, 2.2 + clearance - lid_gap - 0.2)
            lid = lid.union(rod(*p, r, over + lid_gap, top - wall / 2))

    # Openings, cut through both halves where they cross the seam
    ids = name_parts([p["ref"] for p in parts] + [r for r in plugs if r not in {p["ref"] for p in parts}])
    shell = hull.cut(prism(inner, wall, ceiling))
    cuts = {}
    for ref, plug in plugs.items():
        tool = opening_of(plug, points, around, clearance + wall + 5, clearance, under, 0, ceiling - 0.5)
        lower, lid = lower.cut(tool), lid.cut(tool)
        pieces = shell.intersect(tool).val().Solids()
        if pieces:
            cuts[ref] = max(pieces, key=lambda s: s.Volume())

    snaps = []
    if not screwed:
        grip = min(0.35, 0.4 * half)
        for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            best = None
            for i, p in enumerate(around):
                for long, bend in ((8, 0.05), (5, 0.05), (3, 0.12), (2, 0.12)):  # short beads also hold on a round board
                    # Points are at most 0.5 mm apart, so this many on each side span the bead.
                    a, b = around[i - long], around[(i + long) % len(around)]
                    n = math.dist(a, b) or 1
                    out = ((b[1] - a[1]) / n, -(b[0] - a[0]) / n)
                    run = [around[(i + j) % len(around)] for j in range(-long, long + 1)]
                    bent = max(abs((q[0] - p[0]) * out[0] + (q[1] - p[1]) * out[1]) for q in run)
                    if out[0] * sx + out[1] * sy > 0.95 and bent < bend and n > long * 0.8:
                        break
                else:
                    continue
                q = (p[0] + out[0] * clearance, p[1] + out[1] * clearance)
                taken = 1e3
                for ref, solid in cuts.items():
                    box = solid.BoundingBox()
                    taken = min(taken, to_box(q, (box.xmin, box.ymin, box.xmax, box.ymax)))
                if taken < long / 2 + 1:
                    continue
                off = abs(p[0] * sy) + abs(p[1] * sx)
                if best is None or (-long, off) < best[0]:
                    best = (-long, off), p, out, long
            if best:
                snaps.append(best[1:])
        for p, out, long in snaps:
            face = clearance + half
            plane = cq.Plane(
                origin=(p[0] + out[0] * face, p[1] + out[1] * face, seam + LAP / 2),
                xDir=(*out, 0),
                normal=(-out[1], out[0], 0),
            )

            def ridge(tip, length, plane=plane):
                high = min(tip + 0.2, LAP / 2 - 0.1)
                shape = cq.Workplane(plane).polyline([(-0.2, -high), (tip, 0), (-0.2, high)]).close()
                return shape.extrude(length / 2, both=True)

            lower = lower.union(ridge(lid_gap + grip, long - 1))
            lid = lid.cut(ridge(lid_gap + grip + 0.1, long - 0.4))

    pcb = prism(wire(outline), under, over)
    footprint = pcb.val().BoundingBox()
    lower, lid = whole(lower, "shell_bottom", footprint), whole(lid, "shell_top", footprint)
    d.part("shell_bottom", lower, label="Lower half", color="#d8d2c4", explode=(0, 0, -20))
    d.part("shell_top", lid, label="Lid", color="#d8d2c4", explode=(0, 0, 45), print_rot=(180, 0, 0))

    # The board, for reference only
    for loop in board["cutouts"]:
        pcb = pcb.cut(prism(wire(loop), under - 1, over + 1))
    for hole in spec["mountingHoles"]:
        pcb = pcb.cut(rod(hole["x"], hole["y"], hole["d"] / 2, under - 1, over + 1))
    d.part("pcb", whole(pcb, "pcb"), label="Circuit board", color="#2f6b4f", process="reference")
    near_lid = []
    for p in parts:
        plug = plugs.get(p["ref"])
        if len(parts) > DRAWN and not p["keepout"]:
            continue
        key = ("port_" if plug else "comp_") + ids[p["ref"]]
        label = f"{p['ref']} {p['label']}".strip()
        color = "#b9bec4" if plug else "#3b3f45"
        d.part(key, body_of(p, plug, under, over), label=label, color=color, process="reference")
        if p["keepout"]:
            near_lid.append((key, p["ref"]))
    for ref, solid in cuts.items():
        d.part(f"cut_{ids[ref]}", solid, label=f"Opening for {ref}", color="#d97757", process="reference")

    # What has to hold
    if bosses:
        d.check("Plastic around each screw", min(b["ring"] for b in bosses), minimum=BOSS_WALL)
    if len(bosses) < 2:
        d.check("Places that carry the board", len(bosses) + len(ledges), minimum=3, unit="")
    if not screwed:
        d.check("Snap points of the lid", len(snaps), minimum=2, unit="")
    d.check("Room above the tallest part", ceiling - over - tallest, minimum=clearance)
    d.check("Gap between the halves, per side", lid_gap, minimum=0.1)
    d.clearance("shell_top", "pcb", min(lid_gap, 0.1), label="Lid above the board")
    for key, ref in near_lid:
        d.clearance(key, "shell_top", min(clearance, 0.15), label=f"{ref} to the lid")

    volume = lower.val().Volume()
    d.stress(
        "shell_bottom",
        fixed="-z",
        loaded="+z",
        force=(0, 0, -50),
        young=2300,
        size=max(3, (volume / 2200) ** (1 / 3)),
        label="50 N pressed on the rim of the lower half",
    )

    d.print_setup("shell_bottom", walls=3, infill=20, layer=0.2)
    d.print_setup("shell_top", walls=3, infill=20, layer=0.2)
    d.step("Print both halves as placed on the plate, without supports.", "shell_bottom", "shell_top")
    d.step("Lay the board into the lower half, connectors first.", "shell_bottom", "pcb")
    sizes = sorted({b["size"] for b in bosses})
    for size in sizes:
        count = sum(b["size"] == size for b in bosses)
        shortest = (top - under if screwed else thick) + 1.5 * size
        longest = (top if screwed else over) - 0.8 - 0.5
        fits = [n for n in LENGTHS if shortest <= n <= longest]
        length = f"{fits[-1]} mm" if fits else f"{shortest:.0f} to {longest:.0f} mm"
        d.supplies.append(f"{count} × screw for plastic, {size:g} mm thick, {length} long, flat underside of the head")
    if screwed:
        d.step("Put the lid on and drive the screws through lid and board into the bosses.", "shell_top", "shell_bottom")
    else:
        if bosses:
            d.step("Screw the board onto the bosses.", "pcb", "shell_bottom")
        d.step("Press the lid on until it clicks on all sides.", "shell_top", "shell_bottom")

    d.notes += spec["warnings"]
    d.notes.append("Component heights are typical values unless the spec says otherwise. Measure the tall ones.")
    if thin:
        d.notes.append(f"No boss at {', '.join(thin)}: components on the underside are too close.")
    if over_edge:
        d.notes.append(f"The case has a bay for {', '.join(p['ref'] for p in over_edge)}, which hangs over the board edge.")
'''


def scaffold_enclosure(project, *, lid="auto", force=False) -> dict:
    project = Path(project).resolve()
    if lid not in ("auto", "screw", "snap"):
        raise ValueError(f"lid is auto, screw or snap, not {lid!r}")
    spec = _load_spec(project)
    if spec is None:
        raise ValueError(f"No pcb_spec.json in {project}. Run easyeda import or easyeda pull first")
    count = len(spec["mountingHoles"])
    if lid == "screw" and count < 2:
        raise ValueError(f"A screwed lid needs at least 2 mounting holes, this board has {count}. Use --lid snap")
    target, backup = project / "design.py", None
    if target.exists() or target.is_symlink():
        if not force:
            raise ValueError(f"{target} exists. --force replaces it and keeps a copy")
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        backup = target.with_name(f"design.py.bak-{stamp}")
        if backup.exists():
            raise ValueError(f"{backup} exists. Try again in a second")
        shutil.copy2(target, backup)
    _write_spec(project, spec)
    _write(target, DESIGN.replace("@@LID@@", lid))
    used = lid if lid != "auto" else "screw" if count >= 2 else "snap"
    return {
        "ok": True,
        "design": str(target),
        "lid": used,
        **({"backup": str(backup)} if backup else {}),
        "warnings": spec["warnings"],
    }


def _with_enclosure(project, result):
    if (project / "design.py").exists():
        note = "design.py exists and stays as it is. easyeda enclosure --force replaces it"
        return {**result, "warnings": [*result["warnings"], note]}
    return {**result, "design": scaffold_enclosure(project)["design"]}


# ---------------------------------------------------------------- outline back to EasyEDA


def _section(project, part):
    """Loops of a design part, cut at half its height, or None if the default part is not there."""
    if not (project / "design.py").is_file():
        if part:
            raise ValueError(f"No design.py in {project}, so there is no part {part}")
        return None
    import runpy

    import cadquery as cq

    from .design import Design
    from .pipeline import saved_settings

    d = Design(project, saved_settings(project), preview=True)
    runpy.run_path(str(project / "design.py"))["build"](d)
    d.apply_sketches()
    key = part or "pcb"
    if key not in d.parts:
        if part:
            raise ValueError(f"No part {part}. This design has {', '.join(d.parts)}")
        return None
    solid = d.parts[key].shape
    if not isinstance(solid, cq.Shape):
        raise ValueError(f"{key} is a mesh. Only CAD solids have an exact outline")
    box = solid.BoundingBox()
    z = (box.zmin + box.zmax) / 2
    faces = solid.intersect(cq.Face.makePlane(None, None, (0, 0, z), (0, 0, 1))).Faces()
    if len(faces) != 1:
        raise ValueError(f"{key} has {len(faces)} separate areas at half its height, expected one")
    return _face_loops(faces[0])


def _outline_script(document, replace):
    shapes = [*document["outline"], *document["cutouts"], *document["holes"]]
    return NEED_BOARD + " ".join(
        """
const replace = @@REPLACE@@;
const shapes = @@SHAPES@@;
const layer = EPCB_LayerId.BOARD_OUTLINE;
const kinds = [eda.pcb_PrimitivePolyline, eda.pcb_PrimitiveLine, eda.pcb_PrimitiveArc];
const old = await Promise.all(kinds.map(async (kind) => await kind.getAllPrimitiveId(undefined, layer) || []));
const existing = old.reduce((sum, ids) => sum + ids.length, 0);
if (existing && !replace) {
  return { ok: false, existing, error: "The board already has an outline, nothing was changed" };
}
const polygons = shapes.map((shape) => eda.pcb_MathPolygon.createPolygon(shape));
if (polygons.some((polygon) => !polygon)) {
  return { ok: false, existing, error: "EasyEDA rejected a polygon, nothing was changed" };
}
const created = [];
let problem = "";
for (const polygon of polygons) {
  try {
    const line = await eda.pcb_PrimitivePolyline.create("", layer, polygon, 10, false);
    if (!line) { problem = "EasyEDA did not create a line"; break; }
    created.push(line.getState_PrimitiveId());
  } catch (error) { problem = String(error && error.message || error); break; }
}
if (problem) {
  if (created.length) { await eda.pcb_PrimitivePolyline.delete(created); }
  return { ok: false, existing, error: problem + ", the old outline is untouched" };
}
for (let i = 0; i < kinds.length; i += 1) {
  if (old[i].length && !await kinds[i].delete(old[i])) {
    return { ok: false, existing, created: created.length, error: "The new outline is drawn, but the old one could not be deleted" };
  }
}
return { ok: true, existing, created: created.length };
""".replace("@@REPLACE@@", "true" if replace else "false").split()
    ).replace("@@SHAPES@@", json.dumps(shapes, separators=(",", ":"), allow_nan=False))


def _write_dxf(path, loops, holes):
    import ezdxf

    drawing = ezdxf.new("R2010", setup=False)
    drawing.header["$INSUNITS"] = 4
    drawing.header["$MEASUREMENT"] = 1
    drawing.layers.add("BoardOutline", color=7)
    drawing.layers.add("MountingHoles", color=1)
    space = drawing.modelspace()
    for loop in loops:
        a = loop["start"]
        for s in loop["segments"]:
            circle = _through(a, s["mid"], s["to"]) if s["type"] == "arc" else None
            if circle:
                # DXF arcs always run towards +y, so a clockwise one swaps its ends.
                ends = (a, s["to"]) if _sweep(a, s["mid"], s["to"], circle) > 0 else (s["to"], a)
                angles = [math.degrees(math.atan2(p[1] - circle[1], p[0] - circle[0])) for p in ends]
                space.add_arc(circle[:2], circle[2], *angles, dxfattribs={"layer": "BoardOutline"})
            elif math.dist(a, s["to"]) > 1e-9:
                space.add_line(a, s["to"], dxfattribs={"layer": "BoardOutline"})
            a = s["to"]
    for x, y, r in holes:
        space.add_circle((x, y), r, dxfattribs={"layer": "MountingHoles"})
    stream = io.StringIO()
    drawing.write(stream)
    _write(path, stream.getvalue())


def _source_array(loop):
    """A loop in mm → EasyEDA polygon source in mil."""

    def mil(p):
        return [round(v / MIL, 5) for v in p]

    path, a, mode = mil(loop["start"]), loop["start"], None
    for s in loop["segments"]:
        circle = _through(a, s["mid"], s["to"]) if s["type"] == "arc" else None
        if circle:
            path += ["ARC", round(math.degrees(_sweep(a, s["mid"], s["to"], circle)), 7), *mil(s["to"])]
            mode = "ARC"
        else:
            path += [*([] if mode == "L" else ["L"]), *mil(s["to"])]
            mode = "L"
        a = s["to"]
    return path


def export_outline(project, *, part=None, out_dir=None, push=False, replace=False, window=None) -> dict:
    project = Path(project).resolve()
    if replace and not push:
        raise ValueError("--replace only makes sense together with --push")
    spec = _load_spec(project)
    found = _section(project, part)
    holes = []
    if found:
        outer, inner = found
    elif spec:
        outer, inner = spec["board"]["outline"], spec["board"]["cutouts"]
        holes = [(h["x"], h["y"], h["d"] / 2) for h in spec["mountingHoles"]]
    else:
        raise ValueError(f"Neither a part pcb nor pcb_spec.json in {project}")
    cutouts = []
    for loop in inner:
        circle = _as_circle(loop) if found else None
        if circle and HOLE_SIZE[0] - 1e-6 <= 2 * circle[2] <= HOLE_SIZE[1] + 1e-6:
            holes.append(circle)
        else:
            cutouts.append(loop)
    origin, sign = (spec["source"]["origin"], spec["source"]["ySign"]) if spec else ([0.0, 0.0], 1)

    def source(p):
        return [p[0] + origin[0], sign * p[1] + origin[1]]

    def upright(p):  # EasyEDA Pro has y up; numbers of a file with y down would arrive mirrored there
        return [p[0] + origin[0], p[1] + sign * origin[1]]

    x0, y0, x1, y1 = _extent(outer)
    document = {
        "schema": OUTLINE_SCHEMA,
        "unit": "mil",
        "layer": 11,
        "outline": [_source_array(_moved(outer, upright))],
        "cutouts": [_source_array(_moved(q, upright)) for q in cutouts],
        "holes": [["CIRCLE", *(round(v / MIL, 5) for v in (*upright((x, y)), r))] for x, y, r in holes],
    }
    folder = Path(out_dir).expanduser().resolve() if out_dir else project / "easyeda"
    files = {
        "dxf": folder / "board_outline.dxf",
        "json": folder / "easyeda_outline.json",
        "script": folder / "easyeda_push.js",
    }
    _write_dxf(files["dxf"], [_moved(q, source) for q in (outer, *cutouts)], [(*source((x, y)), r) for x, y, r in holes])
    _write(files["json"], json.dumps(document, indent=1, allow_nan=False) + "\n")
    _write(files["script"], _outline_script(document, False) + "\n")
    result = {
        "ok": True,
        "files": {k: str(v) for k, v in files.items()},
        "size": _tidy([x1 - x0, y1 - y0]),
        "holes": len(holes),
        "pushed": False,
    }
    if sign < 0:
        result["warnings"] = [
            "board_outline.dxf uses the numbers of the original file, where y points down. A program with y up shows "
            "it mirrored. easyeda_outline.json and easyeda_push.js are the right way up for EasyEDA Pro"
        ]
    if not push:
        return result
    port, chosen, refusal = _window(window, False)
    if refusal:
        return {**result, **refusal}
    try:
        answer = execute(port, _outline_script(document, replace), chosen)
    except BridgeError as exc:
        state = "connected" if exc.connected else "bridge_only"
        return {**result, **_refusal(state, str(exc), "Look at the board in EasyEDA before you try again.")}
    if not isinstance(answer, dict) or not answer.get("ok"):
        why = answer.get("error") if isinstance(answer, dict) else None
        hint = "Nothing is saved in EasyEDA. --replace swaps an existing outline, only if the person asks for it."
        return {**result, "ok": False, "state": "connected", "error": why or "EasyEDA returned nothing", "hint": hint}
    return {**result, "pushed": True}


# ---------------------------------------------------------------- command line


def main(argv: list[str]) -> dict | None:
    parser = argparse.ArgumentParser(prog="t3build easyeda", description="Circuit boards and their enclosures")
    commands = parser.add_subparsers(dest="command", required=True)
    p = commands.add_parser("status", help="Is EasyEDA Pro connected? Starts nothing")
    p.add_argument("project", nargs="?", type=Path)
    p = commands.add_parser("pull", help="Read the board that is open in EasyEDA Pro")
    p.add_argument("project", type=Path)
    p.add_argument("--window", metavar="ID")
    p.add_argument("--start-bridge", action="store_true")
    p.add_argument("--enclosure", action="store_true", help="Also write design.py")
    p = commands.add_parser("import", help="Read a saved board: .epro, .epro2, EasyEDA Std JSON, .kicad_pcb, STEP")
    p.add_argument("project", type=Path)
    p.add_argument("--file", type=Path, required=True)
    p.add_argument("--board", metavar="NAME")
    p.add_argument("--thickness", type=float, metavar="MM")
    p.add_argument("--enclosure", action="store_true", help="Also write design.py")
    p = commands.add_parser("enclosure", help="Write design.py with a two-part case")
    p.add_argument("project", type=Path)
    p.add_argument("--lid", choices=("auto", "screw", "snap"), default="auto")
    p.add_argument("--force", action="store_true", help="Replace design.py and keep a copy")
    p = commands.add_parser("export-outline", help="Write the board outline as DXF, JSON and script for EasyEDA")
    p.add_argument("project", type=Path)
    p.add_argument("--part", metavar="ID")
    p.add_argument("--out", type=Path, metavar="DIR")
    p.add_argument("--push", action="store_true", help="Draw it into the open board. Never saves")
    p.add_argument("--replace", action="store_true", help="With --push: remove the outline that is there")
    p.add_argument("--window", metavar="ID")
    args = parser.parse_args(argv)
    try:
        if args.command == "status":
            return status()
        if args.command == "pull":
            return pull(args.project, window=args.window, start=args.start_bridge, scaffold=args.enclosure)
        if args.command == "import":
            result = import_pcb(args.project, args.file, board=args.board, thickness=args.thickness)
            return _with_enclosure(args.project.resolve(), result) if args.enclosure else result
        if args.command == "enclosure":
            return scaffold_enclosure(args.project, lid=args.lid, force=args.force)
        return export_outline(
            args.project, part=args.part, out_dir=args.out, push=args.push, replace=args.replace, window=args.window
        )
    except Exception as exc:
        raise SystemExit(f"{type(exc).__name__}: {exc}") from exc
