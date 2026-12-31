"""EasyEDA bridge: board files, live bridge, scaffolded case and outline export.

Run with the engine Python:  python tests/test_easyeda.py

One lopsided board is written in every format. It has an arc bulging out, a notch bending in, holes off the
center and a turned component, so a reader that mirrors or turns anything gives a different spec.

No real Pro v2 and no real EasyEDA Std file was available: `pro_v2()` and `std()` are written by hand after the
format guide. Real files are used for Pro v3 and KiCad (`RealBoardTest`, skipped where they are missing; they are only
read). EasyEDA Pro itself never takes part: a local HTTP server plays the bridge, Node with a stub plays the editor.
Everything is written to temporary folders.
"""

import ast
import contextlib
import hashlib
import io
import json
import math
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import textwrap
import threading
import time
import unittest
import zipfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest import mock

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

from engine import main as answer  # noqa: E402
from open3dbuilds import easyeda  # noqa: E402

KICAD = Path(os.environ.get("OPEN3DBUILDS_TEST_KICAD") or "__unset_kicad_fixture__")
PRO_V3 = Path(os.environ.get("OPEN3DBUILDS_TEST_EPRO2") or "__unset_epro2_fixture__")
NODE = shutil.which("node")
MIL = 0.0254

# ---------------------------------------------------------------- the lopsided board, 60 × 40 mm around (100, 50), y up

SPEC_OUTLINE = [
    ("start", (-30, -20)),
    ("line", (30, -20)),
    ("line", (30, 10)),
    ("arc", (20 + 10 * math.sqrt(0.5), 10 + 10 * math.sqrt(0.5)), (20, 20)),
    ("line", (-30, 20)),
    ("line", (-30, 4)),
    ("arc", (-26, 0), (-30, -4)),
    ("line", (-30, -20)),
]
SPEC_HOLES = [(-20, -12, 3.2), (12, 14, 2.7)]
SPEC_BOXES = {"J1": [22.6, -9.5, 30, -0.5], "R1": [-10.25, 11.5, -9.75, 12.5]}
PINS = {"J1": (9.0, 7.4, 0.0), "R1": (1.0, 0.5, 2.0)}  # width, depth, offset along the footprint's own x
PLACES = {"J1": (126.3, 45, 90), "R1": (90, 60, 90)}
PACKAGES = {"J1": "USB-C_SMD-16P", "R1": "R0402"}


def m(v):
    return round(v / MIL, 6)


def outline_path():
    """The board as one EasyEDA polygon source array in mil."""
    return [
        *(m(70), m(30), "L", m(130), m(30), m(130), m(60), "ARC", 90, m(120), m(70), "L", m(70), m(70), m(70), m(54)),
        *("ARC", -180, m(70), m(46), "L", m(70), m(30)),
    ]


def record(kind, key, ticket, body):
    head = json.dumps({"type": kind, "ticket": ticket, "id": key})
    return f"{head}||{json.dumps(body) if body != '' else ''}|"


def v3_pcb(path=None, uuid="pcb1", title="Main", extra=(), stack=(1.4, 60.0, 1.4)):
    rows = ['{"type":"DOCHEAD"}||' + json.dumps({"docType": "PCB", "uuid": uuid}) + "|"]
    rows.append(record("META", "META", 1, {"title": title}))
    rows.append(record("LAYER", '["LAYER",11]', 2, {"layerType": "OUTLINE"}))
    rows.append(record("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM"}))
    rows += [record("LAYER_PHYS", f'["LAYER_PHYS",{i}]', 3, {"thickness": t}) for i, t in enumerate(stack)]
    for i, q in enumerate(path or [outline_path()]):
        rows.append(record("POLY", f"o{i}", 4, {"layerId": 11, "path": q}))
    return "\n".join([*rows, *extra])


def v3_parts(places=PLACES, layer=1):
    rows, prints = [], []
    for i, (ref, (x, y, angle)) in enumerate(places.items()):
        body = {"layerId": layer, "x": m(x), "y": m(y), "angle": angle, "attrs": {}}
        rows.append(record("COMPONENT", f"c{i}", 10, body))
        for key, value in (("Designator", ref), ("Name", ref + " part"), ("FootprintName", f"fp-{ref}")):
            rows.append(record("ATTR", f"a{i}{key}", 11, {"parentId": f"c{i}", "key": key, "value": value}))
        w, h, dx = PINS[ref]
        pad = {"layerId": 1, "num": "1", "centerX": m(dx), "centerY": 0, "padAngle": 0, "plated": True}
        pad |= {"hole": {"holeType": "ROUND", "width": 0, "height": 0}}
        pad |= {"defaultPad": {"padType": "RECT", "width": m(w), "height": m(h)}}
        prints.append('{"type":"DOCHEAD"}||' + json.dumps({"docType": "FOOTPRINT", "uuid": f"fp-{ref}"}) + "|")
        prints += [record("META", "META", 1, {"title": PACKAGES[ref]}), record("PAD", "p1", 2, pad)]
    return rows, prints


def v3_hole(key, x, y, d, ticket=20, plated=False):
    hole = {"holeType": "ROUND", "width": m(d), "height": m(d)}
    body = {"layerId": 12, "num": "", "centerX": m(x), "centerY": m(y), "hole": hole, "plated": plated}
    return record("PAD", key, ticket, body)


def pack(path, members):
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as archive:
        for name, text in members.items():
            archive.writestr(name, text)
    return path


def pro_v3(folder, name="board.epro2", **options):
    rows, prints = v3_parts()
    holes = [v3_hole("h1", 80, 38, 3.2), v3_hole("h2", 112, 64, 2.7)]
    pcb = v3_pcb(extra=[*rows, *holes], **options)
    return pack(folder / name, {"project2.json": "{}", "x/abc.epru": "\n".join([*prints, pcb]), "logo.bin": b"\0\1"})


def pro_v2(folder):
    """Written by hand after the format guide, no real file was available."""
    rows = [["DOCTYPE", "PCB", "1.8"], ["HEAD", {"title": "Main"}]]
    rows += [["LAYER", 11, "OUTLINE", "Board Outline"], ["LAYER_PHYS", 1, "Core", 60.0, 4.5]]
    # Loose lines and arcs in mixed order and direction, as a person draws them.
    rows += [
        ["LINE", "e1", 0, "", 11, m(70), m(30), m(130), m(30), 10],
        ["LINE", "e2", 0, "", 11, m(130), m(60), m(130), m(30), 10],
        ["ARC", "e3", 0, "", 11, m(120), m(70), m(130), m(60), -90, 10],
        ["LINE", "e4", 0, "", 11, m(70), m(70), m(120), m(70), 10],
        ["ARC", "e5", 0, "", 11, m(70), m(54), m(70), m(46), -180, 10],
        ["LINE", "e6", 0, "", 11, m(70), m(70), m(70), m(54), 10],
        ["LINE", "e7", 0, "", 11, m(70), m(46), m(70), m(30), 10],
    ]
    for i, (x, y, d) in enumerate(((80, 38, 3.2), (112, 64, 2.7))):
        hole = ["ROUND", m(d), m(d)]
        rows.append(["PAD", f"h{i}", 0, "", 12, "", m(x), m(y), 0, hole, ["ELLIPSE", 0, 0], [], 0, 0, 0, 0])
    members, project = {}, {"pcbs": {"p1": "Main"}, "footprints": {}, "devices": {}}
    for i, (ref, (x, y, angle)) in enumerate(PLACES.items()):
        rows.append(["COMPONENT", f"c{i}", 0, 1, m(x), m(y), angle, {}, 0])
        rows.append(["ATTR", f"a{i}", 0, f"c{i}", 3, None, None, "Designator", ref, 0, 1])
        rows.append(["ATTR", f"b{i}", 0, f"c{i}", 3, None, None, "Device", f"d-{ref}", 0, 0])
        w, h, dx = PINS[ref]
        pad = ["PAD", "p1", 0, "", 1, "1", m(dx), 0, 0, None, ["RECT", m(w), m(h), 0], [], 0, 0, 0, 1]
        members[f"FOOTPRINT/fp-{ref}.efoo"] = "\n".join(map(json.dumps, [["DOCTYPE", "FOOTPRINT", "1.8"], pad]))
        project["footprints"][f"fp-{ref}"] = {"title": PACKAGES[ref]}
        project["devices"][f"d-{ref}"] = {"title": ref + " part", "attributes": {"Footprint": f"fp-{ref}"}}
    members |= {"PCB/p1.epcb": "\n".join(map(json.dumps, rows)), "project.json": json.dumps(project)}
    return pack(folder / "board.epro", members)


def s(v):
    return f"{v / 0.254:.6f}"


def std(folder):
    """Written by hand after the format guide, no real file was available. y points down."""
    shapes = [
        f"TRACK~1~10~~{s(70)} {s(-30)} {s(130)} {s(-30)} {s(130)} {s(-60)}~g1~0",
        f"ARC~1~10~~M{s(130)},{s(-60)} A{s(10)},{s(10)} 0 0 0 {s(120)},{s(-70)}~~g2~0",
        f"TRACK~1~10~~{s(120)} {s(-70)} {s(70)} {s(-70)} {s(70)} {s(-54)}~g3~0",
        f"ARC~1~10~~M {s(70)} {s(-54)} A {s(4)} {s(4)} 0 1 1 {s(70)} {s(-46)}~~g4~0",
        f"TRACK~1~10~~{s(70)} {s(-46)} {s(70)} {s(-30)}~g5~0",
        f"HOLE~{s(80)}~{s(-38)}~{s(1.6)}~g6~0",
        f"HOLE~{s(112)}~{s(-64)}~{s(1.35)}~g7~0",
    ]
    for ref, (x, y, angle) in PLACES.items():
        w, h, dx = PINS[ref]
        turn = math.radians(angle)
        cx, cy = x + dx * math.cos(turn), -(y + dx * math.sin(turn))
        pad = f"PAD~RECT~{s(cx)}~{s(cy)}~{s(w)}~{s(h)}~1~~1~0~~{angle}~p1~0~~Y~0"
        text = f"TEXT~P~{s(x)}~{s(-y)}~0.8~0~0~3~~4.5~{ref}~~~t1"
        shapes.append(f"LIB~{s(x)}~{s(-y)}~package`{PACKAGES[ref]}`~{angle}~~l{ref}~1#@${text}#@${pad}")
    file = folder / "board.json"
    file.write_text(json.dumps({"head": {"docType": "3", "uuid": "u1"}, "title": "Main", "shape": shapes}))
    return file


def kicad(folder, holes=True, edges=None):
    """y points down, angles still turn to the left."""
    r = 10 * math.sqrt(0.5)
    edges = edges or [
        "(gr_line (start 70 -30) (end 130 -30) (layer Edge.Cuts))",
        "(gr_line (start 130 -60) (end 130 -30) (layer Edge.Cuts))",
        f'(gr_arc (start 130 -60) (mid {120 + r} {-60 - r}) (end 120 -70) (layer "Edge.Cuts"))',
        "(gr_line (start 120 -70) (end 70 -70) (layer Edge.Cuts))",
        "(gr_line (start 70 -70) (end 70 -54) (layer Edge.Cuts))",
        "(gr_arc (start 70 -54) (mid 74 -50) (end 70 -46) (layer Edge.Cuts))",
        "(gr_line (start 70 -46) (end 70 -30) (layer Edge.Cuts))",
    ]
    items = []
    for i, (x, y, d) in enumerate(((80, 38, 3.2), (112, 64, 2.7)) if holes else (), 1):
        items.append(
            f'(footprint "MountingHole:MountingHole_{d}mm" (layer "F.Cu") (at {x} {-y}) (property "Reference" "H{i}")'
            f' (pad "" np_thru_hole circle (at 0 0) (size {d} {d}) (drill {d}) (layers *.Cu)))'
        )
    for ref, (x, y, angle) in PLACES.items():
        w, h, dx = PINS[ref]
        items.append(
            f'(footprint "lib:{PACKAGES[ref]}" (layer "F.Cu") (at {x} {-y} {angle}) (property "Reference" "{ref}")'
            f' (property "Value" "{ref} \\"part\\"") (pad 1 smd rect (at {dx} 0 {angle}) (size {w} {h}) (layers F.Cu)))'
        )
    file = folder / "board.kicad_pcb"
    file.write_text("(kicad_pcb (version 20240108) (general (thickness 1.6))\n" + "\n".join([*edges, *items]) + ")")
    return file


def rounded_kicad(folder, r, holes):
    """65 × 56 mm Raspberry Pi HAT outline, with KiCad's six decimal places."""
    k = r * (1 - math.sqrt(0.5))
    corners = [
        ((0, r), (k, k), (r, 0)),
        ((65 - r, 0), (65 - k, k), (65, r)),
        ((65, 56 - r), (65 - k, 56 - k), (65 - r, 56)),
        ((r, 56), (k, 56 - k), (0, 56 - r)),
    ]

    def xy(point):
        return f"{100 + point[0]:.6f} {60 + point[1]:.6f}"

    items = []
    for i, (a, mid, b) in enumerate(corners):
        end = corners[(i + 1) % 4][0]
        items.append(f"(gr_arc (start {xy(a)}) (mid {xy(mid)}) (end {xy(b)}) (layer Edge.Cuts))")
        items.append(f"(gr_line (start {xy(b)}) (end {xy(end)}) (layer Edge.Cuts))")
    if holes:
        for i, point in enumerate(((3.5, 3.5), (61.5, 3.5), (61.5, 52.5), (3.5, 52.5)), 1):
            items.append(
                f'(footprint "MountingHole" (layer F.Cu) (at {xy(point)}) (property "Reference" "H{i}")'
                ' (pad "" np_thru_hole circle (at 0 0) (size 2.7 2.7) (drill 2.7) (layers *.Cu)))'
            )
    file = folder / "rounded.kicad_pcb"
    file.write_text("(kicad_pcb (general (thickness 1.6))\n" + "\n".join(items) + ")")
    return file


def step(folder):
    import cadquery as cq

    r = 10 * math.sqrt(0.5)
    board = cq.Workplane("XY", origin=(0, 0, 3)).moveTo(70, 30).lineTo(130, 30).lineTo(130, 60)
    board = board.threePointArc((120 + r, 60 + r), (120, 70)).lineTo(70, 70).lineTo(70, 54)
    board = board.threePointArc((74, 50), (70, 46)).close().extrude(1.6)
    for x, y, d in ((80, 38, 3.2), (112, 64, 2.7), (100, 50, 0.6)):
        board = board.cut(cq.Workplane("XY", origin=(x, y, 0)).circle(d / 2).extrude(10))
    model = cq.Assembly().add(board, name="PCB")
    for (ref, box), height in zip(SPEC_BOXES.items(), (3.26, 0.55)):
        size = box[2] - box[0], box[3] - box[1], height
        at = 100 + (box[0] + box[2]) / 2, 50 + (box[1] + box[3]) / 2, 4.6
        model.add(cq.Workplane("XY", origin=at).box(*size, centered=(True, True, False)), name=ref)
    model.export(str(folder / "board.step"))
    return folder / "board.step"


# ---------------------------------------------------------------- helpers


def corners(loop):
    return [loop["start"], *(p for q in loop["segments"] for p in ([q["mid"]] if "mid" in q else []) + [q["to"]])]


def polygon(loop):
    from shapely.geometry import Polygon

    return Polygon(easyeda._flatten(loop, 0.002))


def lopsided():
    loop = {"start": list(SPEC_OUTLINE[0][1]), "segments": []}
    for kind, *points in SPEC_OUTLINE[1:]:
        loop["segments"].append({"type": kind, **({"mid": list(points[0])} if kind == "arc" else {}), "to": list(points[-1])})
    return loop


def run(*argv):
    return answer(["easyeda", *map(str, argv)])


def read(project):
    return json.loads((project / "pcb_spec.json").read_text("utf-8"))


def digest(path):
    return hashlib.sha1(path.read_bytes()).hexdigest()


def engine(*argv, timeout=900):
    env = {**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}
    done = subprocess.run(
        [sys.executable, str(SCRIPTS / "engine.py"), *map(str, argv)], capture_output=True, text=True, timeout=timeout, env=env
    )
    if done.returncode:
        raise AssertionError(f"engine {argv[0]} failed:\n{done.stdout[-3000:]}\n{done.stderr[-3000:]}")
    return json.loads(done.stdout[done.stdout.index("{") :])


class Case(unittest.TestCase):
    def setUp(self):
        holder = tempfile.TemporaryDirectory(prefix="easyeda-test-")
        self.addCleanup(holder.cleanup)
        self.tmp = Path(holder.name).resolve()
        self.project = self.tmp / "case"

    def assertPoints(self, a, b, delta, note=""):
        self.assertEqual(len(a), len(b), note)
        for p, q in zip(a, b):
            self.assertLessEqual(math.dist(p, q), delta, f"{note} {p} {q}")

    def refuses(self, pattern, *argv):
        with self.assertRaisesRegex(SystemExit, pattern):
            run(*argv)


# ---------------------------------------------------------------- reading files


class FormatTest(Case):
    def check(self, file, kind, sign, origin, thickness=1.6, plug_kind="usb_c"):
        before = digest(file)
        answer = run("import", self.project, "--file", file)
        self.assertEqual(digest(file), before)
        spec = read(self.project)
        self.assertEqual(set(answer), {"ok", "spec", "board", "counts", "warnings"})
        self.assertEqual(answer["counts"], {"holes": 2, "components": 2, "connectors": 1})
        self.assertEqual((spec["schema"], spec["source"]["kind"]), ("open3dbuilds.pcb_spec/1", kind))
        self.assertEqual((spec["source"]["file"], spec["source"]["ySign"]), (file.name, sign))
        self.assertPoints([spec["source"]["origin"]], [origin], 0.001)
        self.assertPoints([spec["board"]["size"]], [(60, 40)], 0.001)
        self.assertAlmostEqual(spec["board"]["thickness"], thickness, 2)

        found, wanted = polygon(spec["board"]["outline"]), polygon(lopsided())
        self.assertLess(found.symmetric_difference(wanted).area, 0.05)
        self.assertLess(found.exterior.hausdorff_distance(wanted.exterior), 0.01)
        arcs = [q for q in spec["board"]["outline"]["segments"] if q["type"] == "arc"]
        self.assertPoints(sorted(q["mid"] for q in arcs), sorted(q[1] for q in SPEC_OUTLINE if q[0] == "arc"), 0.001)

        holes = sorted((h["x"], h["y"], h["d"]) for h in spec["mountingHoles"])
        self.assertPoints(holes, SPEC_HOLES, 0.001)
        self.assertEqual(sorted(h["id"] for h in spec["mountingHoles"]), ["H1", "H2"])
        parts = {p["ref"]: p for p in spec["components"]}
        for ref, box in SPEC_BOXES.items():
            self.assertPoints([parts[ref]["bbox"]], [box], 0.002, ref)
            self.assertEqual(parts[ref]["side"], "top")
        plug = spec["connectors"][0]
        self.assertEqual((plug["ref"], plug["kind"], plug["side"]), ("J1", plug_kind, "+x"))
        self.assertPoints([plug["center"]], [(26.3, -5)], 0.002)
        self.assertEqual((self.project / "inputs/pcb_spec.json").read_bytes(), (self.project / "pcb_spec.json").read_bytes())
        return spec

    def test_pro_v3(self):
        spec = self.check(pro_v3(self.tmp), "easyeda-pro", 1, (100, 50), 62.8 * MIL)
        self.assertEqual(spec["board"]["thicknessSource"], "file")
        self.assertEqual(spec["components"][0]["label"], "J1 part")

    def test_pro_v2_written_by_hand(self):
        self.check(pro_v2(self.tmp), "easyeda-pro", 1, (100, 50), 60 * MIL)

    def test_std_written_by_hand(self):
        spec = self.check(std(self.tmp), "easyeda-std", -1, (100, -50))
        self.assertEqual(spec["board"]["thicknessSource"], "default")
        self.assertIn("--thickness", spec["warnings"][0])

    def test_kicad(self):
        spec = self.check(kicad(self.tmp), "kicad", -1, (100, -50))
        self.assertEqual({p["ref"]: p["label"] for p in spec["components"]}["J1"], 'J1 "part"')

    def test_step(self):
        spec = self.check(step(self.tmp), "step", 1, (100, 50), plug_kind="other")  # solids have a name, but no package
        parts = {p["ref"]: p for p in spec["components"]}
        self.assertEqual({p["heightSource"] for p in parts.values()}, {"step"})
        self.assertAlmostEqual(parts["J1"]["height"], 3.26, 4)

    def test_extension_does_not_matter(self):
        file = pro_v3(self.tmp).rename(self.tmp / "board.zip")
        self.check(file, "easyeda-pro", 1, (100, 50), 62.8 * MIL)

    def test_loose_pro_document(self):
        file = self.tmp / "board.epcb"
        with zipfile.ZipFile(pro_v2(self.tmp)) as archive:
            file.write_bytes(archive.read("PCB/p1.epcb"))
        self.assertEqual(run("import", self.project, "--file", file)["counts"]["holes"], 2)

    def test_kicad_bottom_right_angle_and_cutout(self):
        text = kicad(self.tmp).read_text()[:-1] + (
            "(gr_circle (center 100 -50) (end 104 -50) (layer Edge.Cuts))"  # 8 mm, too large for a screw
            "(gr_circle (center 90 -40) (end 91.5 -40) (layer Edge.Cuts))"
            '(footprint "lib:JST_PH_S2B" (layer "B.Cu") (at 100 -34) (property "Reference" "J9")'
            " (pad 1 smd rect (at 0 0) (size 8 6) (layers B.Cu))))"
        )
        file = self.tmp / "more.kicad_pcb"
        file.write_text(text)
        run("import", self.project, "--file", file)
        spec = read(self.project)
        self.assertEqual(len(spec["board"]["cutouts"]), 1)
        self.assertAlmostEqual(polygon(spec["board"]["cutouts"][0]).area, math.pi * 16, 1)
        self.assertIn([-10, -10, 3], [[round(h[k], 3) for k in "xyd"] for h in spec["mountingHoles"]])
        plug = next(c for c in spec["connectors"] if c["ref"] == "J9")
        self.assertEqual((plug["kind"], plug["side"]), ("jst", "-y"))
        self.assertLess(plug["zCenter"], 0)


class ProV3Test(Case):
    def load(self, *extra, **options):
        file = pack(self.tmp / "x.epro2", {"a.epru": v3_pcb(extra=extra, **options)})
        run("import", self.project, "--file", file)
        return read(self.project)

    def test_last_ticket_wins_and_empty_deletes(self):
        spec = self.load(
            v3_hole("a", 80, 38, 3.2, ticket=30),
            v3_hole("a", 90, 38, 3.2, ticket=20),  # older, although it comes later
            v3_hole("b", 112, 60, 3.2, ticket=30),
            record("PAD", "b", 31, ""),
        )
        self.assertEqual([(h["x"], h["y"]) for h in spec["mountingHoles"]], [(-20, -12)])

    def test_hole_rules(self):
        slot = {"holeType": "SLOT", "width": m(2), "height": m(4)}
        body = {"layerId": 12, "num": "", "centerX": m(100), "centerY": m(60), "hole": slot, "plated": False}
        spec = self.load(
            v3_hole("a", 80, 38, 1.0),
            v3_hole("b", 85, 38, 3.2, plated=True),
            v3_hole("c", 90, 38, 7.0),
            v3_hole("d", 95, 38, 1.5),
            v3_hole("e", 100, 38, 6.5),
            record("PAD", "f", 20, body),
        )
        self.assertEqual([round(h["d"], 3) for h in spec["mountingHoles"]], [1.5, 6.5])

    def test_plated_mounting_hole_by_name(self):
        pad = json.loads(v3_hole("a", 80, 38, 3.2, plated=True).split("||")[1][:-1]) | {"num": "H7"}
        spec = self.load(record("PAD", "a", 20, pad))
        self.assertEqual(spec["mountingHoles"][0] | {"d": 3.2}, {"id": "H7", "x": -20, "y": -12, "d": 3.2, "plated": True})

    def test_bottom_component_is_mirrored(self):
        rows, prints = v3_parts({"R1": (90, 60, 0)}, layer=2)
        pcb = v3_pcb(extra=rows)
        offset = prints[-1].replace('"centerY": 0', f'"centerY": {m(3)}')
        file = pack(self.tmp / "x.epro2", {"a.epru": "\n".join([*prints[:-1], offset, pcb])})
        run("import", self.project, "--file", file)
        part = read(self.project)["components"][0]
        self.assertEqual(part["side"], "bottom")
        self.assertPoints([part["bbox"]], [[-8.5, 6.75, -7.5, 7.25]], 0.001)  # x + 2, y - 3 around (-10, 10)

    def test_several_boards(self):
        one, two = v3_pcb(uuid="p1", title="Main"), v3_pcb(uuid="p2", title="Side")
        file = pack(self.tmp / "x.epro2", {"a.epru": one + "\n" + two})
        self.refuses(r"ValueError: .*--board: Main \(p1\), Side \(p2\)", "import", self.project, "--file", file)
        for board in ("Side", "p2"):
            run("import", self.project, "--file", file, "--board", board)
            self.assertEqual(read(self.project)["source"]["board"], "Side")
        self.refuses("No board named 'Nope'.*Main, Side", "import", self.project, "--file", file, "--board", "Nope")

    def test_core_missing_in_stack(self):
        spec = self.load(stack=(1.4, 0.7, 1.4))
        self.assertEqual((spec["board"]["thickness"], spec["board"]["thicknessSource"]), (1.6, "default"))
        self.assertIn("0.09 mm", spec["warnings"][0])
        self.assertEqual(self.load(stack=(300,))["board"]["thicknessSource"], "default")

    def test_circle_and_rounded_rectangle(self):
        spec = self.load(path=[["CIRCLE", 1000, 1000, m(20)]])
        self.assertPoints([spec["board"]["size"]], [(40, 40)], 0.001)
        self.assertEqual([q["type"] for q in spec["board"]["outline"]["segments"]], ["arc", "arc"])
        spec = self.load(path=[["R", 0, m(30), m(50), m(30), 0, m(5)]])
        self.assertPoints([spec["board"]["size"]], [(50, 30)], 0.001)
        self.assertAlmostEqual(polygon(spec["board"]["outline"]).area, 1500 - (4 - math.pi) * 25, 1)

    def test_bezier_stays_within_the_chord_error(self):
        spec = self.load(path=[[0, 0, "L", m(40), 0, m(40), m(20), "C", m(30), m(40), m(10), m(40), 0, m(20), "L", 0, 0]])
        points = [p for p in corners(spec["board"]["outline"])]
        x0, y0 = spec["source"]["origin"]
        for i in range(201):
            t, u = i / 200, 1 - i / 200
            x = 40 * u**3 + 90 * u * u * t + 30 * u * t * t
            y = 20 * u**3 + 120 * u * u * t + 120 * u * t * t + 20 * t**3
            from shapely.geometry import LinearRing, Point

            self.assertLess(LinearRing(points).distance(Point(x - x0, y - y0)), 0.0201)


class RefusalTest(Case):
    def file(self, name, data):
        path = self.tmp / name
        path.write_bytes(data if isinstance(data, bytes) else data.encode())
        return path

    def test_unknown_files(self):
        for name, data, why in (
            ("a.epro", b"\xff\xfe\x00\x01", "no board file"),
            ("a.txt", "hello", "unknown layout"),
            ("a.json", '{"a": 1}', "unknown layout"),
            ("s.json", '{"head": {"docType": "1"}, "shape": []}', "not a board"),
            ("b.epro", b"PK\x03\x04broken", "damaged archive"),
            ("c.kicad_pcb", "(kicad_pcb (general", "ends in the middle"),
            ("d.json", '{"head": {"docType": 3}, "shape": ["TRACK~1"]}', "unknown layout"),
        ):
            with self.subTest(name):
                self.refuses(f"ValueError: .*{why}", "import", self.project, "--file", self.file(name, data))
        self.refuses("No such file", "import", self.project, "--file", self.tmp / "none.epro")
        self.assertFalse(self.project.exists())

    def test_open_outline(self):
        path = outline_path()
        file = kicad(self.tmp, edges=[
            "(gr_line (start 0 0) (end 40 0) (layer Edge.Cuts))",
            "(gr_line (start 40 0) (end 40 30) (layer Edge.Cuts))",
            "(gr_line (start 40 30) (end 0 30) (layer Edge.Cuts))",
        ])
        self.refuses(r"ValueError: The board outline is open: 30\.00 mm", "import", self.project, "--file", file)
        file = pack(self.tmp / "n.epro2", {"a.epru": v3_pcb(path=[path]).replace('"layerId": 11', '"layerId": 1')})
        self.refuses("No board outline found", "import", self.project, "--file", file)

    def test_two_outlines(self):
        file = pack(self.tmp / "n.epro2", {"a.epru": v3_pcb(path=[outline_path(), ["CIRCLE", 0, 0, m(10)]])})
        self.refuses("Several separate outlines", "import", self.project, "--file", file)

    def test_units(self):
        small = [v / 39.37 if isinstance(v, float) and abs(v) > 300 else v for v in outline_path()]
        for path in (small, ["R", 0, 0, m(700), m(40), 0]):
            file = pack(self.tmp / "u.epro2", {"a.epru": v3_pcb(path=[path])})
            self.refuses("ValueError: Units: the outline measures", "import", self.project, "--file", file)

    def test_zip_limits(self):
        file = pro_v3(self.tmp)
        with mock.patch.object(easyeda, "MAX_MEMBERS", 2):
            self.refuses("3 members, more than 2", "import", self.project, "--file", file)
        bomb = pack(self.tmp / "bomb.epro2", {"a.epru": "{" + " " * 3_000_000})
        with mock.patch.object(easyeda, "MAX_BYTES", 2**20):
            self.refuses("unpacks to more than 1 MB", "import", self.project, "--file", bomb)
            # The directory of the archive may lie about the size.
            honest = zipfile.ZipFile.infolist

            def lying(archive):
                items = honest(archive)
                for item in items:
                    item.file_size = 10
                return items

            with mock.patch.object(zipfile.ZipFile, "infolist", lying):
                self.refuses("ValueError", "import", self.project, "--file", bomb)
        self.assertEqual((easyeda.MAX_BYTES, easyeda.MAX_MEMBERS), (200 * 2**20, 5000))

    def test_archive_paths_are_never_used(self):
        rows = v3_pcb()
        file = pack(self.tmp / "evil.epro2", {"../../evil.epru": rows, "/abs/evil2.txt": "x"})
        run("import", self.project, "--file", file)
        written = {str(p.relative_to(self.tmp)) for p in self.tmp.rglob("*") if p.is_file()}
        self.assertEqual(written, {"evil.epro2", "case/pcb_spec.json", "case/inputs/pcb_spec.json"})
        self.assertFalse((self.tmp.parent / "evil.epru").exists())

    def test_thickness_flag(self):
        file = kicad(self.tmp)
        run("import", self.project, "--file", file, "--thickness", 0.8)
        board = read(self.project)["board"]
        self.assertEqual((board["thickness"], board["thicknessSource"]), (0.8, "user"))
        for wrong in ("0", "50", "nan"):
            self.refuses("thickness", "import", self.project, "--file", file, "--thickness", wrong)


class SpecTest(Case):
    def spec(self):
        run("import", self.project, "--file", kicad(self.tmp))
        return read(self.project)

    def test_valid_spec_is_a_fixed_point(self):
        spec = self.spec()
        self.assertEqual(easyeda.validate_spec(spec), spec)

    def test_errors_name_the_json_path(self):
        good = json.dumps(self.spec())
        for path, change in (
            ("schema", lambda q: q.update(schema="x/2")),
            ("source.ySign", lambda q: q["source"].update(ySign=0)),
            ("board.thickness", lambda q: q["board"].update(thickness=float("nan"))),
            ("board.outline.segments[2].mid", lambda q: q["board"]["outline"]["segments"][2].update(mid=[1])),
            ("board.outline.segments[3].to", lambda q: q["board"]["outline"]["segments"][3].pop("to")),
            ("mountingHoles[1].d", lambda q: q["mountingHoles"][1].update(d="3")),
            ("mountingHoles[1].id", lambda q: q["mountingHoles"][1].update(id="H1")),
            ("components[0].bbox", lambda q: q["components"][0].update(bbox=[1, 1, 0, 0])),
            ("components[1].height", lambda q: q["components"][1].update(height=True)),
            ("connectors[0].side", lambda q: q["connectors"][0].update(side="left")),
        ):
            with self.subTest(path):
                spec = json.loads(good)
                change(spec)
                with self.assertRaises(ValueError) as caught:
                    easyeda.validate_spec(spec)
                self.assertTrue(str(caught.exception).startswith(path + ":"), str(caught.exception))
        with self.assertRaisesRegex(ValueError, "spec:"):
            easyeda.validate_spec([])

    def test_open_loop_is_closed(self):
        spec = self.spec()
        spec["board"]["outline"] = {"start": [0, 0], "segments": [{"type": "line", "to": p} for p in ([9, 0], [9, 9])]}
        outline = easyeda.validate_spec(spec)["board"]["outline"]
        self.assertEqual(outline["segments"][-1]["to"], outline["start"])

    def test_user_height_survives_a_new_import(self):
        spec = self.spec()
        self.assertEqual({p["ref"]: p["heightSource"] for p in spec["components"]}, {"J1": "package", "R1": "package"})
        spec["components"][0].update(height=4.4, heightSource="user")
        time.sleep(0.01)
        (self.project / "inputs/pcb_spec.json").write_text(json.dumps(spec))  # either copy may be edited
        run("import", self.project, "--file", pro_v3(self.tmp))
        parts = {p["ref"]: (p["height"], p["heightSource"]) for p in read(self.project)["components"]}
        self.assertEqual(parts["J1"], (4.4, "user"))
        self.assertEqual(parts["R1"][1], "package")

    def test_dropped_user_height_is_reported(self):
        spec = self.spec()
        spec["components"][0].update(ref="U9", height=7.0, heightSource="user")
        time.sleep(0.01)
        (self.project / "pcb_spec.json").write_text(json.dumps(spec))
        self.assertIn("U9", "".join(run("import", self.project, "--file", kicad(self.tmp))["warnings"]))

    def test_damaged_spec_is_not_overwritten(self):
        self.spec()
        time.sleep(0.01)
        (self.project / "pcb_spec.json").write_text("{")
        self.refuses("Repair or delete", "import", self.project, "--file", kicad(self.tmp))
        self.assertEqual((self.project / "pcb_spec.json").read_text(), "{")

    def test_unknown_height_warns(self):
        text = kicad(self.tmp).read_text().replace("R0402", "Strange").replace('"R1"', '"U7"').replace('R1 \\"part\\"', "x")
        file = self.tmp / "u.kicad_pcb"
        file.write_text(text)
        self.assertIn("U7: height unknown, 2.0 mm assumed", run("import", self.project, "--file", file)["warnings"])

    def test_button_and_antenna_rules(self):
        border = [[-30, -20], [30, -20], [30, 20], [-30, 20]]

        def plug(ref, package, box, side="top"):
            part = {"ref": ref, "label": "", "package": package, "side": side, "bbox": box, "height": 3.0}
            return easyeda._connector(part, border, 1.6)

        self.assertEqual(plug("SW1", "TS-1187A", [-3, -3, 3, 3])["side"], "+z")
        self.assertEqual(plug("SW1", "TS-1187A", [-3, -3, 3, 3], "bottom")["side"], "-z")
        self.assertEqual(plug("SW1", "TS-1187A", [-29, -3, -23, 3])["side"], "-x")
        self.assertIsNone(plug("J1", "USB-C", [18, -3, 27.9, 3]))
        self.assertEqual(plug("J1", "USB-C", [18, -3, 28.1, 3])["side"], "+x")
        self.assertIsNone(plug("U1", "QFN-56", [23, -3, 29, 3]))


# ---------------------------------------------------------------- the case


class EnclosureTest(Case):
    def spec(self, change=None):
        run("import", self.project, "--file", kicad(self.tmp))
        spec = read(self.project)
        if change:
            change(spec)
            for path in (self.project / "pcb_spec.json", self.project / "inputs/pcb_spec.json"):
                path.write_text(json.dumps(spec))
        return spec

    def design(self, **values):
        import runpy

        from open3dbuilds.design import Design

        d = Design(self.project, values, preview=True)
        runpy.run_path(str(self.project / "design.py"))["build"](d)
        return d

    def part(self, d, key):
        return d.parts[key].shape

    def test_refuses_to_overwrite(self):
        self.spec()
        answer = run("enclosure", self.project)
        self.assertEqual((answer["ok"], answer["lid"]), (True, "screw"))
        (self.project / "design.py").write_text("# mine\n")
        self.refuses("--force", "enclosure", self.project)
        self.assertEqual((self.project / "design.py").read_text(), "# mine\n")
        backup = Path(run("enclosure", self.project, "--force")["backup"])
        self.assertRegex(backup.name, r"^design\.py\.bak-\d{8}-\d{6}$")
        self.assertEqual(backup.read_text(), "# mine\n")

    def test_import_with_enclosure_keeps_a_design(self):
        file = kicad(self.tmp)
        self.assertIn("design", run("import", self.project, "--file", file, "--enclosure"))
        (self.project / "design.py").write_text("# mine\n")
        answer = run("import", self.project, "--file", file, "--enclosure")
        self.assertNotIn("design", answer)
        self.assertIn("design.py exists", answer["warnings"][-1])
        self.assertEqual((self.project / "design.py").read_text(), "# mine\n")

    def test_needs_a_spec_and_holes(self):
        self.refuses("No pcb_spec.json", "enclosure", self.project)
        self.spec(lambda q: q["mountingHoles"].pop())
        self.refuses("at least 2 mounting holes", "enclosure", self.project, "--lid", "screw")
        self.assertEqual(run("enclosure", self.project)["lid"], "snap")

    def test_parts_parameters_and_positions(self):
        def change(spec):
            spec["components"][1]["ref"] = "R 1/a"

        self.spec(change)
        run("enclosure", self.project)
        source = (self.project / "design.py").read_text()
        self.assertNotIn("open3dbuilds.", source.replace("open3dbuilds easyeda", ""))
        self.assertEqual({n.names[0].name for n in ast.walk(ast.parse(source)) if isinstance(n, ast.Import)},
                         {"json", "math", "re", "cadquery"})
        d = self.design()
        self.assertEqual(set(d.parts), {"shell_bottom", "shell_top", "pcb", "port_J1", "comp_R_1_a", "cut_J1"})
        roles = {k: p.process for k, p in d.parts.items()}
        self.assertEqual({k for k, v in roles.items() if v == "print"}, {"shell_bottom", "shell_top"})
        self.assertEqual({v for k, v in roles.items() if not k.startswith("shell")}, {"reference"})
        limits = {k: (p["value"], p["min"], p["max"]) for k, p in d.params.items()}
        self.assertEqual(limits["wall"], (2.0, 1.2, 4))
        self.assertEqual(limits["clearance"], (0.5, 0.2, 1.5))
        self.assertEqual(limits["lid_gap"], (0.2, 0.1, 0.5))
        self.assertEqual(limits["standoff"][0], 3.0)
        self.assertEqual(limits["headroom"], (1.0, 0.5, 10))
        box = self.part(d, "pcb").BoundingBox()
        self.assertAlmostEqual(box.zmin, 5.0, 5)  # wall + standoff
        self.assertAlmostEqual(box.zmax, 6.6, 5)

        import cadquery as cq

        def solid_at(key, x, y, z):
            return any(q.isInside(cq.Vector(x, y, z), 1e-4) for q in self.part(d, key).Solids())

        for x, y, hole in SPEC_HOLES:  # a boss under every hole, and not under its mirror image
            self.assertFalse(solid_at("pcb", x, y, 6))
            self.assertTrue(solid_at("pcb", x, -y, 6))
            radius = 0.425 * min(easyeda_screw(hole), hole) + 0.5
            self.assertTrue(solid_at("shell_bottom", x + radius, y, 4))
            self.assertFalse(solid_at("shell_bottom", x + radius, -y, 4))
        self.assertTrue(solid_at("cut_J1", 32.1, -5, 6.6 + 1.6))  # the way out of the USB plug
        self.assertFalse(solid_at("shell_top", 32.1, -5, 6.6 + 1.6))
        self.assertTrue(solid_at("shell_top", 32.1, 5, 6.6 + 1.6))
        self.assertTrue(any("screw" in q for q in d.supplies))
        self.assertGreaterEqual(len(d.steps), 3)
        for key in ("shell_bottom", "shell_top"):
            self.assertEqual(len(self.part(d, key).Solids()), 1)
            self.assertTrue(self.part(d, key).isValid())
        self.assertAlmostEqual(self.part(d, "cut_J1").intersect(self.part(d, "shell_top")).Volume(), 0, 4)

    def through_engine(self, lid="auto", limits=True):
        run("enclosure", self.project, "--lid", lid, "--force")
        report = engine("try", self.project, *(["--limits"] if limits else []))
        self.assertTrue(report["ok"], report)
        self.assertEqual(report["checks"]["failed"], [], report)
        if limits:
            self.assertEqual(report["limits"]["failed"], [], report)
        return report

    def test_lopsided_board_screw_and_snap(self):
        self.spec()
        for lid in ("screw", "snap"):
            with self.subTest(lid):
                self.through_engine(lid)

    def test_rounded_kicad_shells(self):
        from open3dbuilds import pipeline

        for r in (1, 1.5, 2, 2.5, 3, 3.5, 4, 5, 6):
            for lid in ("screw", "snap"):
                with self.subTest(radius=r, lid=lid):
                    self.project = self.tmp / f"r{r}-{lid}"
                    run("import", self.project, "--file", rounded_kicad(self.tmp, r, lid == "screw"))
                    self.assertEqual(run("enclosure", self.project)["lid"], lid)
                    board = read(self.project)["board"]
                    self.assertEqual(board["size"], [65, 56])
                    for s in board["outline"]["segments"]:
                        if s["type"] == "arc":
                            self.assertAlmostEqual(abs(s["mid"][0]), 32.5 - r + r / math.sqrt(2), places=12)
                    # Full build checks CAD validity, mesh winding and volume, fit and manufacturing exports.
                    report = pipeline.build(self.project)
                    parts = {part["id"]: part for part in report["parts"]}
                    for key in ("shell_bottom", "shell_top"):
                        part = parts[key]
                        self.assertTrue(part["cad"])
                        self.assertTrue(part["watertight"])
                        self.assertGreater(part["volume"], 0)
                        self.assertGreater(part["size"][0], 65)
                        self.assertGreater(part["size"][1], 56)

    def test_whole_refuses_stubs_and_reversed_solids(self):
        import cadquery as cq
        import runpy

        self.spec()
        run("enclosure", self.project)
        whole = runpy.run_path(str(self.project / "design.py"))["whole"]
        footprint = cq.Workplane("XY").box(65, 56, 1.6).val().BoundingBox()
        for body in (cq.Workplane("XY").box(5, 5, 5), cq.Workplane("XY").box(70, 60, 5).translate((10, 0, 0))):
            with self.assertRaisesRegex(ValueError, "footprint"):
                whole(body, "shell_bottom", footprint)
        reversed_box = cq.Workplane("XY").box(70, 60, 5)
        reversed_box.val().wrapped.Reverse()
        with self.assertRaisesRegex(ValueError, "volume"):
            whole(reversed_box, "shell_top", footprint)

    def test_legacy_rounding_and_deliberate_non_tangent_midpoint(self):
        run("import", self.project, "--file", rounded_kicad(self.tmp, 3, False))
        spec = read(self.project)
        arcs = [s for s in spec["board"]["outline"]["segments"] if s["type"] == "arc"]
        exact = arcs[0]["mid"]
        arcs[0]["mid"] = [round(x, 5) for x in exact]
        arcs[1]["mid"][0] += 0.0123456789
        easyeda._write_spec(self.project, spec)
        run("enclosure", self.project)
        saved = [s for s in read(self.project)["board"]["outline"]["segments"] if s["type"] == "arc"]
        self.assertEqual(saved[0]["mid"], exact)
        self.assertEqual(saved[1]["mid"], arcs[1]["mid"])

    def test_parts_below_cutout_and_every_side(self):
        def change(spec):
            def part(ref, side, box, height):
                spec["components"].append({"ref": ref, "side": side, "bbox": box, "height": height, "heightSource": "user"})

            part("J2", "bottom", [-6, -20.5, 6, -12], 5.0)
            part("SW1", "top", [-3, -3, 3, 3], 3.0)
            part("SW2", "bottom", [2, 4, 8, 10], 3.0)
            part("U1", "bottom", [-16, -4, -8, 4], 2.5)
            spec["connectors"] += [
                {"ref": "J2", "kind": "jst", "side": "-y", "center": [0, -16], "zCenter": -2.5, "opening": [12, 5]},
                {"ref": "SW1", "kind": "button", "side": "+z", "center": [0, 0], "zCenter": 4.6, "opening": [4, 4], "shape": "circle"},
                {"ref": "SW2", "kind": "button", "side": "-z", "center": [5, 7], "zCenter": -3, "opening": [4, 4], "shape": "circle"},
            ]
            spec["board"]["cutouts"] = [easyeda._circle(15.0, 5.0, 4.0)]

        self.spec(change)
        self.through_engine()
        d = self.design()
        self.assertEqual({k for k in d.parts if k.startswith("cut_")}, {"cut_J1", "cut_J2", "cut_SW1", "cut_SW2"})
        self.assertEqual(d.params["standoff"]["value"], 6.0)
        box = self.part(d, "cut_J2").BoundingBox()
        self.assertLess(box.ymax, -20.4)

    def test_round_board_without_holes(self):
        file = pack(self.tmp / "r.epro2", {"a.epru": v3_pcb(path=[["CIRCLE", 1000, 1000, m(20)]])})
        run("import", self.project, "--file", file)
        self.through_engine()


def easyeda_screw(d):
    return next(q for q in (5, 4, 3, 2.5, 2, 1.6, 1.4) if q <= d - 0.1 + 1e-9)


# ---------------------------------------------------------------- outline back


def kicad_edges(dxf):
    """The DXF as KiCad drawing elements, number for number."""
    import ezdxf

    rows = []
    for e in ezdxf.readfile(dxf).modelspace():
        if e.dxftype() == "LINE":
            (x0, y0, _), (x1, y1, _) = e.dxf.start, e.dxf.end
            rows.append(f"(gr_line (start {x0!r} {y0!r}) (end {x1!r} {y1!r}) (layer Edge.Cuts))")
        elif e.dxftype() == "ARC":
            a0, a1 = math.radians(e.dxf.start_angle), math.radians(e.dxf.end_angle)
            half = ((a1 - a0) % math.tau) / 2
            p = [(e.dxf.center.x + e.dxf.radius * math.cos(a), e.dxf.center.y + e.dxf.radius * math.sin(a)) for a in (a0, a0 + half, a1)]
            points = " ".join(f"({name} {x!r} {y!r})" for name, (x, y) in zip(("start", "mid", "end"), p))
            rows.append(f"(gr_arc {points} (layer Edge.Cuts))")
        else:
            x, y, r = e.dxf.center.x, e.dxf.center.y, e.dxf.radius
            rows.append(f"(gr_circle (center {x!r} {y!r}) (end {x + r!r} {y!r}) (layer Edge.Cuts))")
    return rows


class ExportTest(Case):
    def same(self, before, after, delta=0.01):
        """No corner, arc or hole moved."""
        a, b = (sorted(corners(q["board"]["outline"])[1:]) for q in (before, after))
        self.assertPoints([min(b, key=lambda q: math.dist(p, q)) for p in a], a, delta)
        self.assertPoints([min(a, key=lambda q: math.dist(p, q)) for p in b], b, delta)
        self.assertLess(polygon(before["board"]["outline"]).exterior.hausdorff_distance(polygon(after["board"]["outline"]).exterior), delta)
        holes = [sorted((h["x"], h["y"], h["d"]) for h in q["mountingHoles"]) for q in (before, after)]
        self.assertPoints(*holes, delta)

    def round_trip(self, before):
        """Export, then read both files again: the DXF as KiCad drawing, the JSON as EasyEDA Pro document."""
        answer = run("export-outline", self.project)
        self.assertEqual((answer["ok"], answer["pushed"], answer["holes"]), (True, False, len(before["mountingHoles"])))
        self.assertPoints([answer["size"]], [before["board"]["size"]], 0.001)
        document = json.loads(Path(answer["files"]["json"]).read_text())
        self.assertEqual((document["schema"], document["unit"], document["layer"]), ("open3dbuilds.easyeda_outline/1", "mil", 11))
        again = self.tmp / "again"
        paths = [*document["outline"], *document["cutouts"], *document["holes"]]
        run("import", again, "--file", pack(self.tmp / "again.epro2", {"a.epru": v3_pcb(path=paths)}))
        self.same(before, read(again))
        x, y = before["source"]["origin"]
        self.assertPoints([read(again)["source"]["origin"]], [(x, y * before["source"]["ySign"])], 0.01)

        dxf = self.tmp / "dxf"
        dxf.mkdir()
        run("import", dxf, "--file", kicad(dxf, holes=False, edges=kicad_edges(answer["files"]["dxf"])))
        after = read(dxf)
        self.assertPoints([after["source"]["origin"]], [before["source"]["origin"]], 0.01)
        if before["source"]["ySign"] < 0:
            self.same(before, after)
        return answer

    def test_round_trip_from_spec(self):
        for name, make in (("kicad", kicad), ("v3", pro_v3)):
            with self.subTest(name):
                self.project, self.tmp = self.tmp / name / "case", self.tmp / name
                self.tmp.mkdir()
                run("import", self.project, "--file", make(self.tmp))
                self.round_trip(read(self.project))
                self.tmp = self.tmp.parent

    def test_round_trip_through_the_design(self):
        run("import", self.project, "--file", kicad(self.tmp), "--enclosure")
        answer = self.round_trip(read(self.project))
        self.assertIn("y points down", answer["warnings"][0])

    def test_dxf_layers_units_and_source_coordinates(self):
        import ezdxf

        run("import", self.project, "--file", kicad(self.tmp))
        out = self.tmp / "out"
        drawing = ezdxf.readfile(run("export-outline", self.project, "--out", out)["files"]["dxf"])
        self.assertEqual(sorted(p.name for p in out.iterdir()), ["board_outline.dxf", "easyeda_outline.json", "easyeda_push.js"])
        self.assertEqual(drawing.header["$INSUNITS"], 4)
        found = {}
        for e in drawing.modelspace():
            found.setdefault(e.dxf.layer, []).append(e.dxftype())
        self.assertEqual({k: sorted(set(v)) for k, v in found.items()}, {"BoardOutline": ["ARC", "LINE"], "MountingHoles": ["CIRCLE"]})
        holes = sorted((e.dxf.center.x, e.dxf.center.y, e.dxf.radius) for e in drawing.modelspace().query("CIRCLE"))
        self.assertPoints(holes, [(80, -38, 1.6), (112, -64, 1.35)], 0.001)
        self.assertFalse(drawing.audit().has_errors)

    def test_other_part_and_errors(self):
        self.refuses("Neither a part pcb nor", "export-outline", self.project)
        run("import", self.project, "--file", kicad(self.tmp), "--enclosure")
        self.assertPoints([run("export-outline", self.project, "--part", "port_J1")["size"]], [(7.4, 9)], 0.01)
        self.refuses("shell_bottom has 3 separate areas", "export-outline", self.project, "--part", "shell_bottom")
        self.refuses("No part lid", "export-outline", self.project, "--part", "lid")
        self.refuses("--replace only", "export-outline", self.project, "--replace")

    def test_changed_board_reaches_the_file(self):
        run("import", self.project, "--file", pro_v3(self.tmp), "--enclosure")
        design = self.project / "design.py"
        design.write_text(design.read_text().replace('    pcb = prism(wire(outline), under, over)\n', textwrap.indent(textwrap.dedent("""
            pcb = prism(wire(outline), under, over)
            pcb = pcb.cut(cq.Workplane("XY", origin=(-25, 15, under)).rect(10, 10).extrude(thick))
        """).lstrip(), "    ")))
        document = json.loads(Path(run("export-outline", self.project)["files"]["json"]).read_text())
        flat = [v for v in document["outline"][0] if not isinstance(v, str)]
        self.assertTrue(any(math.dist((a * MIL, b * MIL), (80, 60)) < 0.001 for a, b in zip(flat, flat[1:])), flat)


# ---------------------------------------------------------------- bridge and editor

STUB = r"""
const fs = require("fs");
const input = JSON.parse(fs.readFileSync(0, "utf8"));
const state = input.state, calls = [];
globalThis.EPCB_LayerId = { TOP: 1, BOTTOM: 2, BOARD_OUTLINE: 11 };
globalThis.EDMT_EditorDocumentType = { PCB: 3 };
const object = (values) => {
  const result = {};
  for (const [key, value] of Object.entries(values)) result["getState_" + key] = () => value;
  return result;
};
const need = (value, layer) => { if (layer !== 11) throw new Error("wrong layer " + layer); return value; };
const kind = (name, make) => ({
  getAll: async (net, layer) => need(state[name].map(make), layer),
  getAllPrimitiveId: async (net, layer) => need(state[name].map((p) => p.id), layer),
  delete: async (ids) => { calls.push(["delete", name, ids.length]); state[name] = state[name].filter((p) => !ids.includes(p.id)); return true; },
});
const ends = (p) => object({ StartX: p.v[0], StartY: p.v[1], EndX: p.v[2], EndY: p.v[3], ArcAngle: p.v[4] });
const pad = (p) => object({ PadNumber: p.num, X: p.x, Y: p.y, Hole: p.hole, Metallization: p.plated });
let count = 0;
globalThis.eda = {
  dmt_SelectControl: { getCurrentDocumentInfo: async () => state.document },
  dmt_Pcb: { getCurrentPcbInfo: async () => ({ name: state.name }) },
  pcb_MathPolygon: { createPolygon: (source) => (state.reject ? undefined : { source }) },
  pcb_PrimitivePolyline: {
    ...kind("polylines", (p) => ({ getState_Polygon: () => ({ getSource: () => p.path }) })),
    create: async (net, layer, polygon, width, lock) => {
      count += 1;
      if (state.failAt === count) throw new Error("no room");
      const made = { id: "new" + count, path: polygon.source };
      need(state.polylines, layer).push(made);
      calls.push(["create"]);
      return object({ PrimitiveId: made.id });
    },
  },
  pcb_PrimitiveLine: kind("lines", ends),
  pcb_PrimitiveArc: kind("arcs", ends),
  pcb_PrimitivePad: { getAll: async () => state.pads.map(pad) },
  pcb_PrimitiveComponent: { getAll: async () => state.components.map((c) => ({
    ...object({ PrimitiveId: c.id, Designator: c.ref, Name: c.label, Footprint: { name: c.package }, Layer: c.layer }),
    getAllPins: async () => (c.pads || []).map(pad) })) },
  pcb_Primitive: { getPrimitivesBBox: async ([id]) => state.components.find((c) => c.id === id).box },
  sys_FileManager: { getDocumentSource: async () => state.source },
};
const AsyncFunction = (async () => {}).constructor;
new AsyncFunction(input.code)().then(
  (result) => console.log(JSON.stringify({ result, state, calls })),
  (error) => { console.error(error); process.exit(1); });
"""


def editor(code, state):
    """Run a script the way the extension does, against a stub of the editor."""
    done = subprocess.run([NODE, "-e", STUB], input=json.dumps({"code": code, "state": state}), capture_output=True, text=True)
    if done.returncode:
        raise RuntimeError(done.stderr)
    return json.loads(done.stdout)


def live_state():
    """The lopsided board as the editor holds it: outline from a polyline, a line and an arc."""
    path = outline_path()
    round_hole = lambda d: ["ROUND", m(d), m(d)]  # noqa: E731
    boxes = {ref: dict(zip(("minX", "minY", "maxX", "maxY"), (m(b[0] + 100), m(b[1] + 50), m(b[2] + 100), m(b[3] + 50)))) for ref, b in SPEC_BOXES.items()}
    parts = [{"id": ref, "ref": ref, "label": ref + " part", "package": PACKAGES[ref], "layer": 1, "box": box} for ref, box in boxes.items()]
    second = {"num": "1", "x": m(112), "y": m(64), "hole": round_hole(2.7), "plated": True}
    parts.append({"id": "H2", "ref": "H2", "label": "", "package": "MountingHole_2.7mm", "layer": 1, "box": None, "pads": [second]})
    return {
        "document": {"documentType": 3},
        "name": "Main",
        "polylines": [{"id": "p1", "path": path[path.index(90) + 1 :]}],
        "lines": [{"id": "l1", "v": [m(70), m(30), m(130), m(30)]}, {"id": "l2", "v": [m(130), m(30), m(130), m(60)]}],
        "arcs": [{"id": "a1", "v": [m(130), m(60), m(120), m(70), 90]}],
        "pads": [{"num": "", "x": m(80), "y": m(38), "hole": round_hole(3.2), "plated": False}],
        "components": parts,
        "source": v3_pcb(),
    }


class FakeBridge:
    """Answers like bridge-server.mjs. `reply(code, window)` gives (status, JSON)."""

    def __init__(self, windows=("w1",), reply=None, service="easyeda-bridge"):
        self.windows, self.requests = windows, []
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def send(self, status, body):
                data = json.dumps(body).encode()
                with contextlib.suppress(OSError):
                    self.send_response(status)
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)

            def do_GET(self):
                if self.path == "/health":
                    self.send(200, {"service": service, "status": "ok", "edaConnected": bool(outer.windows)})
                elif self.path == "/eda-windows":
                    listed = [{"windowId": w, "connected": True, "active": i == 0} for i, w in enumerate(outer.windows)]
                    self.send(200, {"windows": listed, "activeWindowId": outer.windows[0] if outer.windows else None})
                else:
                    self.send(404, {})

            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                outer.requests.append((self.path, body))
                self.send(*reply(body["code"], body.get("windowId")))

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


def free_port():
    with socket.socket() as s_:
        s_.bind(("127.0.0.1", 0))
        return s_.getsockname()[1]


class BridgeCase(Case):
    def setUp(self):
        super().setUp()
        self.ports([free_port()])

    def ports(self, ports):
        patch = mock.patch.object(easyeda, "PORTS", ports)
        patch.start()
        self.addCleanup(patch.stop)

    def bridge(self, **options):
        bridge = FakeBridge(**options)
        self.addCleanup(bridge.close)
        self.ports([free_port(), bridge.port])
        return bridge

    def refused(self, answer, state):
        self.assertEqual((answer["ok"], answer["state"]), (False, state), answer)
        self.assertEqual(answer["fallback"], "open3dbuilds easyeda import PROJECT --file board.epro")
        self.assertTrue(answer["error"] and answer["hint"])
        return answer


class BridgeTest(BridgeCase):
    def test_offline(self):
        with mock.patch.object(subprocess, "Popen", side_effect=AssertionError("started something")):
            answer = run("status")
            self.assertEqual((answer["ok"], answer["state"], answer["bridge"]["port"]), (True, "offline", None))
            self.assertEqual((answer["windows"], answer["activeWindowId"]), ([], None))
            begun = time.monotonic()
            self.refused(run("pull", self.project), "offline")
            self.assertLess(time.monotonic() - begun, 5)
        self.assertFalse(self.project.exists())

    def test_silent_ports_do_not_block(self):
        """Something else may hold the ports and never answer."""
        holders = [socket.socket() for _ in range(10)]
        for holder in holders:
            self.addCleanup(holder.close)
            holder.bind(("127.0.0.1", 0))
            holder.listen()
        self.ports([h.getsockname()[1] for h in holders])
        begun = time.monotonic()
        self.refused(run("pull", self.project), "offline")
        self.assertLess(time.monotonic() - begun, 5)

    def test_foreign_service(self):
        self.bridge(service="something-else")
        self.assertIsNone(easyeda.find_bridge())
        self.assertEqual(run("status")["state"], "offline")

    def test_no_window(self):
        bridge = self.bridge(windows=())
        self.assertEqual(run("status", self.project)["state"], "bridge_only")
        begun = time.monotonic()
        self.refused(run("pull", self.project), "bridge_only")
        self.assertLess(time.monotonic() - begun, 5)
        self.assertEqual(bridge.requests, [])

    def test_two_windows(self):
        bridge = self.bridge(windows=("w1", "w2"), reply=lambda code, window: (200, {"success": True, "result": {"ok": False, "error": "x"}}))
        answer = self.refused(run("pull", self.project), "connected")
        self.assertEqual([w["windowId"] for w in answer["windows"]], ["w1", "w2"])
        self.assertEqual(bridge.requests, [])
        self.assertEqual(self.refused(run("pull", self.project, "--window", "w9"), "connected")["windows"], answer["windows"])
        run("pull", self.project, "--window", "w2")
        self.assertEqual(bridge.requests[0][1]["windowId"], "w2")

    def test_status_connected(self):
        bridge = self.bridge()
        answer = run("status")
        self.assertEqual((answer["state"], answer["bridge"]["port"], answer["activeWindowId"]), ("connected", bridge.port, "w1"))
        self.assertEqual(easyeda.find_bridge()["port"], bridge.port)

    def test_window_lost_and_script_error(self):
        for status, state in ((503, "bridge_only"), (500, "connected")):
            with self.subTest(status):
                self.bridge(reply=lambda code, window, status=status: (status, {"success": False, "error": "EDA not connected"}))
                self.assertEqual(self.refused(run("pull", self.project), state)["error"], "EDA not connected")
        self.assertFalse(self.project.exists())

    def test_timeout(self):
        bridge = self.bridge(reply=lambda code, window: (time.sleep(1.5), (200, {"success": True}))[1])
        with self.assertRaisesRegex(ValueError, "did not answer within 0.3 seconds"):
            easyeda.execute(bridge.port, "return 1", timeout=0.3)
        honest = easyeda.execute
        with mock.patch.object(easyeda, "execute", lambda *a: honest(*a, timeout=0.3)):
            self.assertIn("did not answer", self.refused(run("pull", self.project), "connected")["error"])

    def test_execute(self):
        bridge = self.bridge(reply=lambda code, window: (200, {"success": True, "result": [code, window]}))
        self.assertEqual(easyeda.execute(bridge.port, "return 1", "w1"), ["return 1", "w1"])
        self.assertEqual(easyeda.execute(bridge.port, "return 1"), ["return 1", None])

    def test_proxy_is_ignored(self):
        self.bridge()
        with mock.patch.dict(os.environ, {"http_proxy": "http://127.0.0.1:9", "HTTP_PROXY": "http://127.0.0.1:9"}):
            self.assertEqual(run("status")["state"], "connected")

    @unittest.skipUnless(NODE, "needs Node.js")
    def test_start_bridge(self):
        port = free_port()
        self.ports([port])
        script = self.tmp / "bridge.mjs"
        script.write_text(
            'import http from "http";\n'
            'http.createServer((q, r) => r.end(JSON.stringify(q.url === "/health" ? { service: "easyeda-bridge" }'
            f': {{ windows: [], activeWindowId: null }}))).listen({port}, "127.0.0.1");\n'
            "setTimeout(() => process.exit(0), 15000);\n"
        )
        with mock.patch.object(easyeda, "BRIDGE_SCRIPT", script):
            honest, started = subprocess.Popen, []

            def popen(*args, **options):
                started.append((honest(*args, **options), options))
                return started[-1][0]

            with mock.patch.object(subprocess, "Popen", popen):
                self.assertEqual(easyeda.start_bridge()["port"], port)
                self.assertEqual(easyeda.start_bridge()["port"], port)
                self.refused(run("pull", self.project, "--start-bridge"), "bridge_only")
            self.assertEqual(len(started), 1)
            self.assertTrue(started[0][1]["start_new_session"])
            started[0][0].terminate()
            started[0][0].wait(5)
            script.write_text('throw new Error("broken");')
            with self.assertRaisesRegex(ValueError, "broken"):
                easyeda.start_bridge()
            script.unlink()
            self.assertEqual(self.refused(run("pull", self.project, "--start-bridge"), "offline")["state"], "offline")

    @unittest.skipUnless(NODE, "needs Node.js")
    def test_pull_reads_the_same_board(self):
        state = live_state()
        self.bridge(reply=lambda code, window: (200, {"success": True, "result": editor(code, state)["result"]}))
        answer = run("pull", self.project, "--enclosure")
        self.assertEqual(answer["counts"], {"holes": 2, "components": 2, "connectors": 1})
        self.assertTrue(Path(answer["design"]).is_file())
        spec = read(self.project)
        self.assertEqual((spec["source"]["kind"], spec["source"]["board"]), ("easyeda-live", "Main"))
        self.assertAlmostEqual(spec["board"]["thickness"], 62.8 * MIL, 3)
        self.assertLess(polygon(spec["board"]["outline"]).symmetric_difference(polygon(lopsided())).area, 0.05)
        self.assertPoints(sorted((h["x"], h["y"], h["d"]) for h in spec["mountingHoles"]), SPEC_HOLES, 0.001)
        self.assertPoints([p["bbox"] for p in spec["components"]], list(SPEC_BOXES.values()), 0.001)

    @unittest.skipUnless(NODE, "needs Node.js")
    def test_pull_without_an_open_board(self):
        state = live_state() | {"document": {"documentType": 1}}
        self.bridge(reply=lambda code, window: (200, {"success": True, "result": editor(code, state)["result"]}))
        self.assertIn("No PCB document", self.refused(run("pull", self.project), "connected")["error"])

    def test_scripts_have_no_comments(self):
        document = {"outline": [], "cutouts": [], "holes": []}
        for script in (easyeda.PULL_SCRIPT, easyeda._outline_script(document, False)):
            self.assertNotRegex(script, r"//|/\*|\n")
            self.assertIn("return", script)

    def test_odd_answer(self):
        self.bridge(reply=lambda code, window: (200, {"success": True, "result": {"ok": True}}))
        self.refuses("ValueError: EasyEDA answered in an unknown form", "pull", self.project)


@unittest.skipUnless(NODE, "needs Node.js")
class PushTest(BridgeCase):
    def setUp(self):
        super().setUp()
        self.state = {"polylines": [], "lines": [], "arcs": [], "document": {"documentType": 3}}
        self.calls = []

        def reply(code, window):
            done = editor(code, self.state)
            self.state, self.calls = done["state"], done["calls"]
            return 200, {"success": True, "result": done["result"]}

        self.server = self.bridge(reply=reply)
        run("import", self.project, "--file", kicad(self.tmp))

    def test_only_on_request(self):
        answer = run("export-outline", self.project)
        self.assertEqual((answer["pushed"], self.server.requests), (False, []))

    def test_push_then_pull_the_same_board(self):
        answer = run("export-outline", self.project, "--push")
        self.assertEqual((answer["ok"], answer["pushed"]), (True, True))
        self.assertEqual(self.calls, [["create"]] * 3)
        before = read(self.project)
        drawn = live_state() | {"polylines": self.state["polylines"], "lines": [], "arcs": [], "pads": [], "components": []}
        self.state = drawn
        run("pull", self.project)
        ExportTest.same(self, before, read(self.project))

    def test_existing_outline_is_refused(self):
        self.state["lines"] = [{"id": "l1", "v": [0, 0, 1, 1]}]
        answer = run("export-outline", self.project, "--push")
        self.assertEqual((answer["ok"], answer["pushed"], self.calls), (False, False, []))
        self.assertIn("already has an outline", answer["error"])
        self.assertTrue(Path(answer["files"]["dxf"]).is_file())

    def test_replace(self):
        self.state["lines"] = [{"id": "l1", "v": [0, 0, 1, 1]}]
        self.state["polylines"] = [{"id": "old", "path": [0, 0, "L", 1, 1]}]
        answer = run("export-outline", self.project, "--push", "--replace")
        self.assertTrue(answer["pushed"])
        self.assertEqual(self.calls, [["create"]] * 3 + [["delete", "polylines", 1], ["delete", "lines", 1]])
        self.assertEqual([p["id"] for p in self.state["polylines"]], ["new1", "new2", "new3"])
        self.assertIn("const replace = false;", Path(answer["files"]["script"]).read_text())

    def test_failure_leaves_the_old_outline(self):
        for trouble in ({"failAt": 2}, {"reject": True}):
            with self.subTest(trouble):
                old = [{"id": "old", "path": [0, 0, "L", 1, 1]}]
                self.state = {"polylines": list(old), "lines": [], "arcs": [], "document": {"documentType": 3}, **trouble}
                answer = run("export-outline", self.project, "--push", "--replace")
                self.assertEqual((answer["ok"], answer["pushed"], self.state["polylines"]), (False, False, old))

    def test_offline_push_still_writes_the_files(self):
        self.ports([free_port()])
        answer = self.refused(run("export-outline", self.project, "--push"), "offline")
        self.assertEqual((answer["pushed"], Path(answer["files"]["script"]).is_file()), (False, True))

    def test_never_saves(self):
        run("export-outline", self.project, "--push")
        self.assertNotRegex(self.server.requests[0][1]["code"], r"(?i)save")


# ---------------------------------------------------------------- rules of the module


class ModuleTest(Case):
    def test_only_the_standard_library_at_the_top(self):
        tree = ast.parse(Path(easyeda.__file__).read_text("utf-8"))
        names = set()
        for node in tree.body:
            if isinstance(node, ast.Import):
                names |= {a.name.partition(".")[0] for a in node.names}
            elif isinstance(node, ast.ImportFrom):
                self.assertEqual(node.level, 0, "relative import at the top")
                names.add(node.module.partition(".")[0])
        self.assertLessEqual(names, set(sys.stdlib_module_names))
        code = "import sys, open3dbuilds.easyeda; print([m for m in ('cadquery', 'ezdxf', 'numpy', 'mujoco') if m in sys.modules])"
        env = {**os.environ, "PYTHONPATH": str(SCRIPTS), "PYTHONDONTWRITEBYTECODE": "1"}
        self.assertEqual(subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True).stdout.strip(), "[]")

    def test_wrong_arguments(self):
        for argv in ([], ["nope"], ["import", "x"], ["enclosure", "x", "--lid", "glue"]):
            with self.subTest(argv), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                run(*argv)


# ---------------------------------------------------------------- real boards


class RealBoardTest(Case):
    same, round_trip = ExportTest.same, ExportTest.round_trip

    def load(self, file):
        before = digest(file)
        self.addCleanup(lambda: self.assertEqual(digest(file), before, "the user's file was changed"))
        return run("import", self.project, "--file", file, "--enclosure"), read(self.project)

    def through_engine(self):
        report = engine("try", self.project, "--limits")
        self.assertEqual((report["ok"], report["checks"]["failed"], report["limits"]["failed"]), (True, [], []), report)
        built = engine("build", self.project)
        self.assertEqual((built["parts"], built["plates"], built["printWarnings"]), (2, 1, []))
        self.assertLessEqual(built["interference"]["maxOverlap"], built["interference"]["threshold"])
        study = built["studies"][0]
        self.assertAlmostEqual(study["reaction"][2], 50, 3)
        self.assertLess(study["peak"], 10)  # MPa, far below what printed PLA carries
        self.assertEqual(engine("verify", self.project)["verified"], built["version"])
        return built

    @unittest.skipUnless(KICAD.is_file(), "the real KiCad board is not on this computer")
    def test_kicad(self):
        answer, spec = self.load(KICAD)
        self.assertEqual((answer["board"]["thickness"], spec["board"]["thicknessSource"]), (1.2, "file"))
        self.assertEqual(answer["board"]["size"], [48.0, 50.0])
        self.assertEqual(answer["counts"], {"holes": 4, "components": 53, "connectors": 4})
        outline = spec["board"]["outline"]
        self.assertEqual(outline["segments"][-1]["to"], outline["start"])
        self.round_trip(spec)
        self.through_engine()

    @unittest.skipUnless(PRO_V3.is_file(), "the real EasyEDA Pro board is not on this computer")
    def test_pro_v3(self):
        answer, spec = self.load(PRO_V3)
        self.assertPoints([answer["board"]["size"]], [(48, 46)], 0.001)
        self.assertEqual(answer["counts"] | {"connectors": 3}, {"holes": 0, "components": 38, "connectors": 3})
        self.assertEqual((spec["board"]["thickness"], spec["board"]["thicknessSource"]), (1.6, "default"))
        self.assertTrue(any("--thickness" in w for w in spec["warnings"]))
        self.round_trip(spec)
        self.through_engine()


if __name__ == "__main__":
    unittest.main(verbosity=2)
