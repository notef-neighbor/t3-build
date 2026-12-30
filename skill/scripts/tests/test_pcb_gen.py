"""Tests for Code-to-PCB manufacturing pipeline (t3-pcb -> JLCPCB Gerber/BOM/CPL + KiCad + ngspice + Enclosure)."""

from __future__ import annotations

import copy
import csv
import os
import shutil
import json
import subprocess
import sys
import tempfile
import unittest
import zipfile
import xml.etree.ElementTree as ET
from unittest import mock
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from open3dbuilds import pcb_gen  # noqa: E402


class TestPcbGen(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.binary = pcb_gen.ensure_t3_pcb()

    def assert_ready(self, project, result, expected_headers):
        self.assertEqual(result["engine"], "t3-pcb (rust)")
        self.assertGreaterEqual(result["elapsedMs"], 0)
        files = result["files"]
        self.assertEqual({Path(p).name for p in files["gerberFiles"]}, pcb_gen._GERBER_FILES)
        for key in ("pcbSvg", "schematicSvg"):
            self.assertTrue(ET.parse(files[key]).getroot().tag.endswith("svg"))
        self.assertIn("(lib_symbols", Path(files["kicadSch"]).read_text())
        self.assertEqual(json.loads(Path(files["kicadPro"]).read_text())["meta"]["version"], 1)
        pcb = Path(files["kicadPcb"]).read_text()
        self.assertIn("(gr_rect", pcb)
        self.assertIn("(segment ", pcb)
        self.assertEqual(pcb.count("(via "), result["vias"])
        spec = json.loads((project / "inputs/pcb_spec.json").read_text())
        self.assertEqual(len(spec["mountingHoles"]), 4)
        self.assertEqual(len(spec["components"]), result["components"])
        with Path(files["cplCsv"]).open(newline="") as f:
            reader = csv.DictReader(f)
            self.assertEqual(reader.fieldnames, ["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
            self.assertEqual(len(list(reader)), result["components"])
        self.assertEqual(result["drcWarnings"], [])
        self.assertGreater(result["routedTraces"], 0)
        self.assertTrue(result["packReady"], result["preflightIssues"])
        report = json.loads((project / "pcb_mfg/preflight.json").read_text())
        self.assertTrue(report["ok"])
        self.assertTrue(report["packReady"])
        self.assertEqual(report["issues"], [])
        self.assertTrue(pcb_gen.mfg_summary(project)["packReady"])
        records = json.loads(Path(result["files"]["circuitJson"]).read_text())
        self.assertEqual(result["vias"], sum(x["type"] == "pcb_via" for x in records))
        expected = json.loads((project / "pcb_mfg/board_spec.json").read_text())
        self.assertEqual(result["routedTraces"], len(expected["traces"]))
        for trace in (x for x in records if x["type"] == "pcb_trace"):
            for a, b in zip(trace["route"], trace["route"][1:]):
                self.assertEqual(sum(a[k] != b[k] for k in ("x", "y", "layer")), 1)
        self.assertFalse(any("warning" in x["type"] or "error" in x["type"] for x in records))
        ports = {x["source_port_id"] for x in records if x["type"] == "source_port"}
        connected = {port for x in records if x["type"] == "source_trace" for port in x["connected_source_port_ids"]}
        self.assertEqual(ports, connected)
        with Path(result["files"]["bomCsv"]).open(newline="") as f:
            parts = {row["Designator"]: row["JLCPCB Part #"] for row in csv.DictReader(f)}
        self.assertTrue(all(parts.values()))
        for name, code in expected_headers.items():
            self.assertEqual(parts[name], code)

    def test_status_reports_templates(self):
        st = pcb_gen.status()
        self.assertTrue(st["ok"])
        self.assertTrue(st["available"])
        self.assertEqual(st["binary"], str(self.binary))
        self.assertEqual(st["version"], "t3-pcb 0.1.0 (pure-rust)")
        self.assertGreaterEqual(len(st["templates"]), 2)
        ids = {t["id"] for t in st["templates"]}
        self.assertIn("pwm_motor_controller", ids)
        self.assertIn("sensor_breakout", ids)
        self.assertIn("smart_pocket_gadget", ids)

    def test_generate_pwm_motor_controller_full_pack(self):
        with tempfile.TemporaryDirectory(prefix="t3build-pcb-test-") as tmp:
            proj = Path(tmp)
            res = pcb_gen.generate_pcb(proj, template="pwm_motor_controller", enclosure=True, simulate=True)
            self.assertTrue(res["ok"])
            self.assertEqual(res["sizeMm"], [46, 32])
            self.assert_ready(proj, res, {"J_PWR": "C124378", "J_MOTOR": "C124375"})
            self.assertGreaterEqual(res["components"], 8)
            self.assertGreaterEqual(res["routedTraces"], 10)
            self.assertTrue(res["imported"])
            self.assertTrue(res["enclosure"]["ok"])
            self.assertTrue((proj / "design.py").is_file())
            self.assertTrue((proj / "pcb_layout.svg").is_file())
            self.assertTrue((proj / "schematic.svg").is_file())

            # Verify JLCPCB Gerber ZIP and Order Pack ZIP contents
            gerbers_zip = Path(res["files"]["gerbersZip"])
            order_zip = Path(res["files"]["jlcpcbOrderPack"])
            self.assertTrue(gerbers_zip.is_file())
            self.assertTrue(order_zip.is_file())
            with zipfile.ZipFile(gerbers_zip) as zf:
                names = set(zf.namelist())
                self.assertEqual(len(names), 13)
                self.assertEqual(len(json.loads(zf.read("Gerber_job.gbrjob"))["FilesAttributes"]), 10)
                for name in names:
                    if name.endswith(".gbr"):
                        self.assertTrue(zf.read(name).strip().endswith(b"M02*"))
                    if name.endswith(".drl"):
                        self.assertTrue(zf.read(name).startswith(b"M48"))
                        self.assertTrue(zf.read(name).strip().endswith(b"M30"))
                self.assertIn("F_Cu.gbr", names)
                self.assertIn("B_Cu.gbr", names)
                self.assertIn("Edge_Cuts.gbr", names)
            with zipfile.ZipFile(order_zip) as zf:
                names = set(zf.namelist())
                self.assertIn("gerbers.zip", names)
                self.assertIn("bom_jlcpcb.csv", names)
                self.assertIn("cpl_jlcpcb.csv", names)
                self.assertIn("t3_pwm_motor_controller.kicad_pro", names)
                self.assertIn("T3.kicad_sym", names)
                self.assertIn("T3.pretty/sot23.kicad_mod", names)

            # Verify real LCSC part numbers in BOM
            bom_text = Path(res["files"]["bomCsv"]).read_text(encoding="utf-8")
            self.assertIn("JLCPCB Part #", bom_text)
            self.assertIn("C20917", bom_text)

            # Verify KiCad board file generated
            kicad_pcb = Path(res["files"]["kicadPcb"])
            self.assertTrue(kicad_pcb.is_file())
            self.assertIn("kicad_pcb", kicad_pcb.read_text(encoding="utf-8")[:200])

            # Verify mfg_summary reports URLs
            mfg = pcb_gen.mfg_summary(proj)
            self.assertTrue(mfg["generated"])
            self.assertIn("jlcpcbOrderPack", mfg["files"])
            self.assertEqual(mfg["files"]["pcbSvg"]["url"], "/artifact/pcb_layout.svg")

    def test_generate_sensor_breakout_cli(self):
        with tempfile.TemporaryDirectory(prefix="t3build-pcb-cli-") as tmp:
            proc = subprocess.run(
                [sys.executable, str(SCRIPTS / "cli.py"), "pcb", "generate", tmp, "--template", "sensor_breakout", "--no-simulate"],
                capture_output=True,
                text=True,
                timeout=90,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr)
            out = json.loads(proc.stdout)
            self.assertTrue(out["ok"])
            self.assertEqual(out["sizeMm"], [34, 24])
            self.assert_ready(Path(tmp), out, {"J_I2C": "C124378"})
            self.assertTrue(Path(out["files"]["jlcpcbOrderPack"]).is_file())

    def test_smart_pocket_gadget(self):
        with tempfile.TemporaryDirectory() as tmp:
            proj = Path(tmp)
            res = pcb_gen.generate_pcb(proj, template="smart_pocket_gadget", enclosure=False, simulate=False)
            self.assertEqual(res["sizeMm"], [48, 68])
            self.assertEqual(res["components"], 12)
            self.assert_ready(proj, res, {
                "J_MCU": "C124381", "J_TFT": "C124378",
                "SW_A": "C124375", "SW_B": "C124375", "SW_ACT": "C124375",
                "R_PU1": "C25804", "R_PU2": "C25804", "R_PU3": "C25804",
                "R_LED": "C23138", "LED1": "C72043", "C_BULK": "C15850", "C_DEC": "C14663",
            })
            records = json.loads(Path(res["files"]["circuitJson"]).read_text())
            self.assertEqual([r["hole_diameter"] for r in records if r["type"] == "pcb_hole"], [3.2] * 4)

    def test_preflight_rejects_bad_bom_warnings_and_unrouted_board(self):
        with tempfile.TemporaryDirectory() as tmp:
            proj = Path(tmp)
            res = pcb_gen.generate_pcb(proj, enclosure=False, simulate=False)
            mfg = proj / "pcb_mfg"
            report = mfg / "preflight.json"
            report.unlink()
            self.assertFalse(pcb_gen.mfg_summary(proj)["packReady"])
            bom = Path(res["files"]["bomCsv"])
            original = bom.read_bytes()
            for code, expected in [("", "JLCPCB Part #"), ("C124375", "pinCount"), ("C492401", "pinCount")]:
                with self.subTest(code=code):
                    bom.write_bytes(original.replace(b"C124378", code.encode()))
                    check = pcb_gen.preflight(proj)
                    self.assertFalse(check["packReady"])
                    self.assertIn(expected, str(check["issues"]))
                    self.assertEqual(pcb_gen.mfg_summary(proj)["preflightIssues"], check["issues"])
            bom.write_bytes(original)
            self.assertTrue(pcb_gen.preflight(proj)["packReady"])
            circuit = Path(res["files"]["circuitJson"])
            records = json.loads(circuit.read_text())
            circuit.write_text(json.dumps(records + [{"type": "source_pin_missing_trace_warning", "message": "floating pin"}]))
            self.assertFalse(pcb_gen.mfg_summary(proj)["packReady"])
            self.assertIn("floating pin", str(pcb_gen.preflight(proj)["issues"]))
            trace = next(x for x in records if x["type"] == "pcb_trace")
            partial = [x for x in records if x["type"] != "pcb_trace" or x == trace]
            circuit.write_text(json.dumps(partial))
            self.assertIn("Unrouted PCB ports", str(pcb_gen.preflight(proj)["issues"]))
            circuit.write_text(json.dumps([x for x in records if x["type"] != "pcb_trace"]))
            self.assertIn("No routed", str(pcb_gen.preflight(proj)["issues"]))


    def test_preflight_checks_cpl_even_when_pack_matches(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            result = pcb_gen.generate_pcb(root, enclosure=False, simulate=False)
            cpl = Path(result["files"]["cplCsv"])
            with cpl.open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            original = rows[0].copy()
            for field, value, expected in (
                ("Mid X", "999mm", "outside board bounds"),
                ("Mid Y", "-0.5", "outside board bounds"),
                ("Mid X", "NaN", "finite number"),
                ("Mid Y", "?", "finite number"),
                ("Rotation", "inf", "finite number"),
                ("Layer", "Inner", "Top or Bottom"),
                ("Layer", "bottom", None),
            ):
                with self.subTest(field=field, value=value):
                    rows[0] = {**original, field: value}
                    with cpl.open("w", newline="") as stream:
                        writer = csv.DictWriter(stream, fieldnames=list(original))
                        writer.writeheader()
                        writer.writerows(rows)
                    with zipfile.ZipFile(cpl.parent / "jlcpcb_order_pack.zip", "w") as pack:
                        for name in ("gerbers.zip", "bom_jlcpcb.csv", cpl.name):
                            pack.write(cpl.parent / name, name)
                    report = pcb_gen.preflight(root)
                    self.assertEqual(report["packReady"], expected is None, report["issues"])
                    # A cached pass from before coordinate checks must not bypass validation.
                    legacy = dict(report, packReady=True, ok=True, issues=[])
                    legacy.pop("version")
                    (cpl.parent / "preflight.json").write_text(json.dumps(legacy))
                    self.assertEqual(pcb_gen.mfg_summary(root)["packReady"], expected is None)
                    if expected:
                        self.assertEqual(len(report["issues"]), 1)
                        self.assertIn(expected, report["issues"][0])
                        self.assertIn(field, report["issues"][0])
                        self.assertIn(original["Designator"], report["issues"][0])

    def test_rust_tools_with_restricted_path(self):
        with mock.patch.dict(os.environ, {"PATH": "/usr/bin:/bin"}):
            for tool in ("rustc", "cargo"):
                with self.subTest(tool=tool):
                    with mock.patch.object(shutil, "which", return_value=None), \
                            mock.patch.object(Path, "is_file", lambda p: p.parent == Path.home() / ".cargo/bin"), \
                            mock.patch.object(os, "access", return_value=True):
                        self.assertEqual(pcb_gen._rust_tool(tool), str(Path.home() / ".cargo/bin" / tool))

    def test_no_runtime_on_path_and_rotated_pads(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.dict(os.environ, {"PATH": "", "T3_PCB_BIN": str(self.binary)}):
            self.assertIsNone(shutil.which("node"))
            result = pcb_gen.generate_pcb(Path(tmp), template="sensor_breakout", enclosure=False, simulate=False)
            self.assert_ready(Path(tmp), result, {"J_I2C": "C124378"})
            records = json.loads(Path(result["files"]["circuitJson"]).read_text())
            pins = [r for r in records if r["type"] == "pcb_port" and r["pcb_port_id"].startswith("J_I2C.")]
            self.assertEqual([r["x"] for r in pins], [5] * 4)
            self.assertEqual([r["y"] for r in pins], [8.19, 10.73, 13.27, 15.81])
            self.assertGreater(result["vias"], 0)

    def test_corrupt_input_does_not_leave_previous_pack_ready(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            pcb_gen.generate_pcb(root, enclosure=False, simulate=False)
            bad = root / "bad.json"
            for content in ('{"name":"../escape","components":[]}', '{"name":"bad",}', '{"name":"bad","components":[{"name":"U","type":"unknown"}]}'):
                bad.write_text(content)
                with self.assertRaisesRegex(ValueError, "PCB generation failed"):
                    pcb_gen.generate_pcb(root, board_file=bad, enclosure=False, simulate=False)
                self.assertFalse(pcb_gen.mfg_summary(root)["packReady"])

    def test_preflight_rejects_changed_mtime_and_changed_bytes(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            res = pcb_gen.generate_pcb(root, enclosure=False, simulate=False)
            f = Path(res["files"]["gerberDir"]) / "F_Cu.gbr"
            before = f.stat()
            os.utime(f, ns=(before.st_atime_ns, before.st_mtime_ns + 2_000_000_000))
            self.assertFalse(pcb_gen.mfg_summary(root)["packReady"])
            f.write_bytes(f.read_bytes().replace(b"M02*", b"M00*"))
            os.utime(f, ns=(before.st_atime_ns, before.st_mtime_ns))
            self.assertFalse(pcb_gen.mfg_summary(root)["packReady"])
            self.assertFalse(pcb_gen.preflight(root)["packReady"])

    def test_power_rail_short_after_merging_nets(self):
        for first, second in (("5V", "GND"), ("+3V3", "+5V"), ("VDD", "AGND"), ("12V", "6V")):
            with self.subTest(first=first, second=second), tempfile.TemporaryDirectory() as tmp:
                spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["sensor_breakout"])
                spec["components"][0]["pinLabels"][:2] = [first, second]
                spec["traces"].append({"from": ".R_LED > .pin1", "to": ".C1 > .pin2"})
                result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
                message = f"Power rail short: J_I2C.1 ({first}), J_I2C.2 ({second})"
                self.assertFalse(result["packReady"])
                self.assertIn(message, result["drcWarnings"])
                self.assertIn(message, result["preflightIssues"])
                circuit = Path(result["files"]["circuitJson"])
                records = json.loads(circuit.read_text())
                circuit.write_text(json.dumps([r for r in records if r["type"] not in ("drc_warning", "source_net")]))
                report = pcb_gen.preflight(Path(tmp))
                self.assertIn(message, report["issues"])
                legacy = dict(report, version=2, ok=True, packReady=True, issues=[])
                (circuit.parent / "preflight.json").write_text(json.dumps(legacy))
                self.assertIn(message, pcb_gen.mfg_summary(Path(tmp))["preflightIssues"])

    def test_rail_aliases(self):
        self.assertEqual({pcb_gen._rail(v) for v in ("3V3", "+3.3V", "3V30")}, {3.3})
        self.assertIsNone(pcb_gen._rail("5V_ENABLE"))

    def test_lcsc_mismatch(self):
        for index, changes, field in (
            (3, {"lcsc": "C23162"}, "kind"),
            (2, {"value": "220"}, "value"),
            (2, {"footprint": "0805"}, "package"),
            (2, {"value": "4700 Ω"}, None),
        ):
            with self.subTest(changes=changes), tempfile.TemporaryDirectory() as tmp:
                spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["sensor_breakout"])
                spec["components"][index].update(changes)
                result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
                self.assertEqual(result["packReady"], field is None, result["preflightIssues"])
                if field:
                    issue = next(i for i in result["preflightIssues"] if "LCSC C23162" in i)
                    for text in (field, "R_SDA", "R_SCL", spec["components"][index]["name"]):
                        self.assertIn(text, issue)

    def test_lcsc_pin_count(self):
        spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["pwm_motor_controller"])
        spec["components"][1]["lcsc"] = "C124378"
        with tempfile.TemporaryDirectory() as tmp:
            result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
            self.assertFalse(result["packReady"])
            issue = next(i for i in result["preflightIssues"] if "LCSC C124378" in i)
            for value in ("J_PWR", "J_MOTOR", "pin count"):
                self.assertIn(value, issue)

    def test_circle_to_rotated_pad_clearance_boundary(self):
        # A circular header sits on the 0603's local +X axis, 0.20 mm
        # beyond the pad. Move it inward to check clearance and actual contact.
        for gap, expected in ((0.20, None), (0.19, "pad clearance"), (-0.01, "short circuit")):
            offset = (0.825 + 0.4 + 0.85 + gap) / (2 ** 0.5)
            spec = {"components": [
                {"name": "R1", "type": "resistor", "pcbRotation": 45, "lcsc": "C21190"},
                {"name": "J1", "type": "pinheader", "pinCount": 1, "lcsc": "C123",
                 "pcbX": offset, "pcbY": offset},
            ], "traces": []}
            with self.subTest(gap=gap), tempfile.TemporaryDirectory() as tmp:
                source = Path(tmp) / "spec.json"
                source.write_text(json.dumps(spec))
                out = subprocess.check_output([str(self.binary), str(source), tmp], text=True)
                warnings = [w for w in json.loads(out)["drcWarnings"] if "J1.1 and R1.2" in w]
                if expected:
                    self.assertIn(expected, " ".join(warnings))
                else:
                    self.assertEqual(warnings, [])

    def test_oriented_pad_clearance(self):
        spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["pwm_motor_controller"])
        parts = {p["name"]: p for p in spec["components"]}
        parts["R_GATE"].update(footprint="0805")
        for name in ("R_EN", "R_GATE", "Q1"):
            parts[name]["pcbRotation"] = 45
        with tempfile.TemporaryDirectory() as tmp:
            result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
            self.assertTrue(result["packReady"], result["preflightIssues"])

    def test_engine_rejects_unsafe_layout(self):
        spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["sensor_breakout"])
        parts = spec["components"]
        parts[0]["lcsc"] = "C124375"
        parts[1].update(pcbX=6, pcbY=5, lcsc="")
        parts[2].update(pcbX=17)
        spec["traces"][0]["to"] = ".ABSENT > .pin3"
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "spec.json"
            source.write_text(json.dumps(spec))
            out = subprocess.check_output([str(self.binary), str(source), tmp], text=True)
            warnings = " ".join(json.loads(out)["drcWarnings"])
            for issue in ("pinCount", "LCSC", "out-of-bounds", "unconnected", "short circuit"):
                self.assertIn(issue, warnings)

    def test_preflight_rejects_missing_branch_with_all_pins_still_used(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            result = pcb_gen.generate_pcb(root, enclosure=False, simulate=False)
            circuit = Path(result["files"]["circuitJson"])
            records = json.loads(circuit.read_text())
            records.remove(next(r for r in records if r["type"] == "pcb_trace"))
            circuit.write_text(json.dumps(records))
            self.assertIn("specified connections", str(pcb_gen.preflight(root)["issues"]))

    def test_first_run_falls_back_to_cache(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            blocked = root / "file"
            blocked.touch()
            cache = root / "cache" / pcb_gen.EXE
            lookup = shutil.which

            def find_tool(name):
                return None if name == pcb_gen.EXE else lookup(name)

            with mock.patch.dict(os.environ, {"T3_PCB_BIN": ""}), \
                    mock.patch.object(pcb_gen, "LOCAL_BIN", blocked / pcb_gen.EXE), \
                    mock.patch.object(pcb_gen, "CACHE_BIN", cache), \
                    mock.patch.object(shutil, "which", side_effect=find_tool):
                self.assertEqual(pcb_gen.ensure_t3_pcb(), cache)
                self.assertEqual(pcb_gen.find_t3_pcb(), cache)
                self.assertEqual(subprocess.check_output([str(cache), "--version"], text=True).strip(), pcb_gen.VERSION)


if __name__ == "__main__":
    unittest.main()
