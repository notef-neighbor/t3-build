"""Tests for Code-to-PCB manufacturing pipeline (t3-pcb -> JLCPCB Gerber/BOM/CPL + KiCad + ngspice + Enclosure)."""

from __future__ import annotations

import copy
import csv
import os
import re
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

import commands  # noqa: E402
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
        self.assertEqual(st["version"], "t3-pcb 0.2.2 (pure-rust)")
        self.assertGreaterEqual(len(st["templates"]), 2)
        ids = {t["id"] for t in st["templates"]}
        self.assertIn("pwm_motor_controller", ids)
        self.assertIn("sensor_breakout", ids)
        self.assertIn("smart_pocket_gadget", ids)

    def test_schematics_are_wired_drawings(self):
        from open3dbuilds.t3_preview import MAX_INLINE_SVG

        for template, spec in pcb_gen.BOARD_TEMPLATES.items():
            with self.subTest(template), tempfile.TemporaryDirectory() as tmp:
                source, out = Path(tmp) / "spec.json", Path(tmp) / "out"
                source.write_text(json.dumps(spec))
                run = subprocess.run([str(self.binary), str(source), str(out)], capture_output=True, text=True, check=True)
                files = json.loads(run.stdout)["files"]
                svg = Path(files["schematicSvg"])
                self.assertLess(svg.stat().st_size, MAX_INLINE_SVG)
                self.assertTrue(ET.parse(svg).getroot().tag.endswith("svg"))
                sheet = Path(files["kicadSch"]).read_text(encoding="utf-8")
                for token in ("(wire ", '(lib_id "Device:R")', '(lib_id "Device:C")', '(lib_id "power:GND")',
                              '(text "Decoupling"', "(title_block"):
                    self.assertIn(token, sheet)
                # The breakout has no bus with a branch, so nothing needs a dot.
                self.assertEqual("(junction " in sheet, template != "sensor_breakout")
                library = (Path(files["kicadSch"]).parent / "T3.kicad_sym").read_text(encoding="utf-8")
                self.assertIn("(symbol ", library)
                for text in (sheet, library):
                    bare = re.sub(r'"(?:[^"\\\\]|\\\\.)*"', "", text)
                    self.assertEqual(bare.count("("), bare.count(")"))
                refs = set(re.findall(r'\(property "Reference" "([^"#]+)" \(at [^)]*\) \(effects \(font \(size [\d.]+ [\d.]+\)', sheet))
                self.assertLessEqual({p["name"] for p in spec["components"] if p["type"] != "hole"}, refs)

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

    def test_preflight_accepts_changed_mtime_but_rejects_changed_bytes(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            res = pcb_gen.generate_pcb(root, enclosure=False, simulate=False)
            f = Path(res["files"]["gerberDir"]) / "F_Cu.gbr"
            before = f.stat()
            os.utime(f, ns=(before.st_atime_ns, before.st_mtime_ns + 2_000_000_000))
            self.assertTrue(pcb_gen.mfg_summary(root)["packReady"])
            data = bytearray(f.read_bytes())
            data[0] ^= 1
            f.write_bytes(data)
            os.utime(f, ns=(before.st_atime_ns, before.st_mtime_ns))
            summary = pcb_gen.mfg_summary(root)
            self.assertFalse(summary["packReady"])
            self.assertIn("Manufacturing files changed since preflight", summary["preflightIssues"])
            self.assertFalse(pcb_gen.preflight(root)["packReady"])

    def test_preflight_checks_size_and_missing_files_with_legacy_hash_fallback(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            pcb_gen.generate_pcb(root, enclosure=False, simulate=False)
            mfg = root / "pcb_mfg"
            path = mfg / "preflight.json"
            report = json.loads(path.read_text())
            f = mfg / "bom_jlcpcb.csv"
            original = f.read_bytes()
            f.write_bytes(original + b" ")
            changed = (False, ["Manufacturing files changed since preflight"])
            with mock.patch.object(pcb_gen, "_pack_hashes", side_effect=AssertionError("size should fail first")):
                self.assertEqual(pcb_gen._read_preflight(mfg), changed)
            f.write_bytes(original)
            del report["size"]
            path.write_text(json.dumps(report))
            self.assertEqual(pcb_gen._read_preflight(mfg), (True, []))
            f.unlink()
            self.assertEqual(pcb_gen._read_preflight(mfg), changed)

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

    def test_common_rail_shorts_fail_preflight(self):
        pairs = (("VCC_5V", "GND"), ("12V_IN", "GND"), ("VBAT+", "GND"), ("5V", "GROUND"), ("5V", "GND1"),
                 ("3.3 V", "GND"), ("V+", "V-"), ("5V", "3V3"), ("+5.0V", "PWR_GND"), ("VMOT", "VNEG"),
                 ("VCC_3V3", "5V_IN"))
        for first, second in pairs:
            with self.subTest(first=first, second=second), tempfile.TemporaryDirectory() as tmp:
                spec = {"name": "s", "components": [
                    {"name": "J1", "type": "pinheader", "pinCount": 2, "lcsc": "C124375",
                     "pinLabels": [first, second]}],
                    "traces": [{"from": ".J1 > .pin1", "to": ".J1 > .pin2"}]}
                result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
                self.assertFalse(result["packReady"])
                message = f"Power rail short: J1.1 ({first}), J1.2 ({second})"
                self.assertIn(message, result["drcWarnings"])  # Rust engine
                self.assertIn(message, result["preflightIssues"])  # Python re-check of the files

    def test_rail_names(self):
        for expected, labels in (
            (0, "GND|GROUND|GND1|AGND|DGND|PGND|VSS|0V|V-|VNEG|PWR_GND"),
            (5.0, "5V|+5V|+5.0V|VCC_5V|5V_IN|VCC5V"),
            (3.3, "3V3|3.3V|3.3 V|VCC_3V3|+3V30|V3V3"),
            (12.0, "12V|12V_IN"),
            ("supply", "VIN|VBAT|VBAT+|VCC|VDD|V+|VMOT|VBUS|USB_VBUS|V_IN|AVDD"),
            (None, "5V_ENABLE|3V3_EN|VBAT_SENSE|PWM_IN|M_POS|BTN_A|SDA|EN|OUT+|D_IN|V|5V_3V3_SEL"),
        ):
            for label in labels.split("|"):
                with self.subTest(label=label):
                    self.assertEqual(pcb_gen._rail(label), expected)

    def test_lcsc_catalog_rejects_wrong_parts(self):
        for name, changes, field in (
            ("R_SDA", {"lcsc": "C14663"}, "kind"),
            ("R_SDA", {"value": "330", "lcsc": "C25804"}, "value"),
            ("R_SDA", {"value": "10k", "lcsc": "C17414"}, "package"),
            ("LED1", {"color": "red"}, "colour"),
            ("R_SDA", {"value": "4k7 1%"}, None),
        ):
            with self.subTest(name=name, changes=changes), tempfile.TemporaryDirectory() as tmp:
                spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["sensor_breakout"])
                next(c for c in spec["components"] if c["name"] == name).update(changes)
                result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
                self.assertEqual(result["packReady"], field is None, result["preflightIssues"])
                if field:
                    issue = next(i for i in result["preflightIssues"] if "is a" in i)
                    self.assertIn(name, issue)
                    self.assertIn(f"wrong {field}", issue)

    def test_lcsc_catalog_covers_templates_and_reports_unknown_codes(self):
        for template in pcb_gen.BOARD_TEMPLATES.values():
            for part in template["components"]:
                if part["type"] != "hole":
                    self.assertIn(part["lcsc"], pcb_gen.LCSC_CATALOG)
        with tempfile.TemporaryDirectory() as tmp:
            spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["sensor_breakout"])
            spec["components"][3]["lcsc"] = "C999999"
            result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
            self.assertTrue(result["packReady"], result["preflightIssues"])
            self.assertEqual(result["unverifiedParts"], ["C1 (C999999)"])

    def test_bom_is_formula_safe_and_descriptive(self):
        with tempfile.TemporaryDirectory() as tmp:
            spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["pwm_motor_controller"])
            parts = {c["name"]: c for c in spec["components"]}
            parts["R_LED"]["value"] = "=1+1"
            parts["C_DEC"]["value"] = "@SUM(A1)"
            result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
            with Path(result["files"]["bomCsv"]).open(newline="") as stream:
                values = {row["Designator"]: row["Value"] for row in csv.DictReader(stream)}
            self.assertEqual(values["R_LED"], "'=1+1")
            self.assertEqual(values["C_DEC"], "'@SUM(A1)")
            self.assertEqual((values["LED1"], values["D1"], values["Q1"]), ("green LED", "B5819W", "AO3400A"))
            with zipfile.ZipFile(result["files"]["jlcpcbOrderPack"]) as pack:
                self.assertIn(b"\"'=1+1\"", pack.read("bom_jlcpcb.csv"))
            self.assertNotIn("Manufacturing files changed", str(pcb_gen.mfg_summary(Path(tmp))))

    def test_designator_with_formula_prefix_still_matches(self):
        with tempfile.TemporaryDirectory() as tmp:
            spec = {"name": "s", "components": [
                {"name": "-J1", "type": "pinheader", "pinCount": 2, "lcsc": "C124375"}],
                "traces": [{"from": ".-J1 > .pin1", "to": ".-J1 > .pin2"}]}
            result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
            self.assertTrue(result["packReady"], result["preflightIssues"])
            self.assertIn("\"'-J1\"", Path(result["files"]["cplCsv"]).read_text())

    def test_implicit_template_preserves_imported_board(self):
        from open3dbuilds import easyeda, t3_preview

        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            board = project / "external.kicad_pcb"
            board.write_text('(kicad_pcb (gr_rect (start 0 0) (end 65 56) (layer "Edge.Cuts")))')
            easyeda.import_pcb(project, board)
            preflight = project / "pcb_mfg/preflight.json"
            preflight.parent.mkdir()
            preflight.write_text("{}")
            paths = [*easyeda._spec_paths(project), preflight]
            before = [p.read_bytes() for p in paths]
            with self.assertRaisesRegex(ValueError, "easyeda enclosure") as error:
                t3_preview._collect_scene_data(project)
            self.assertNotIn("pcb generate", str(error.exception))
            with self.assertRaisesRegex(ValueError, "easyeda enclosure"):
                commands.run(["pcb", "generate", tmp, "--no-enclosure"])
            self.assertEqual(before, [p.read_bytes() for p in paths])
            self.assertFalse((project / "design.py").exists())
            for extra in (["--force"], []):
                self.assertTrue(commands.run(["pcb", "generate", tmp, "--no-simulate", "--no-enclosure", *extra])["ok"])
                self.assertEqual(easyeda._load_spec(project)["source"]["generator"], "t3-pcb")
            easyeda.import_pcb(project, board)
            custom = project / "custom.json"
            custom.write_text(json.dumps(pcb_gen.BOARD_TEMPLATES["sensor_breakout"]))
            self.assertTrue(commands.run(["pcb", "generate", tmp, "--spec-file", str(custom), "--no-simulate"])["ok"])

    def pack(self, tmp, **sim):
        """A generated board. `sim` is what an older version saved in circuit_sim.json."""
        root = Path(tmp).resolve()
        pcb_gen.generate_pcb(root, template="sensor_breakout", enclosure=False, simulate=False)
        if sim:
            (root / "circuit_sim.json").write_text(json.dumps({"kind": "pcb_power", "checks": [], **sim}))
        return root

    def assert_order(self, order, state):
        self.assertEqual(order["state"], state, order["reasons"])
        self.assertEqual(set(order), {"state", "blocked", "shorted", "reasons", "label", "desc", "badge", "download",
                                      "boardSha256"})
        self.assertEqual(order["blocked"], state in ("circuit_failed", "preflight_failed"))
        self.assertEqual(set(order["download"]), {"jlcpcbOrderPack", "gerbersZip", "bomCsv", "cplCsv"})
        for name in order["download"].values():
            self.assertEqual(name.startswith("INSPECT_ONLY_DO_NOT_ORDER_"), order["blocked"], name)
        for key in ("label", "desc", "badge"):
            self.assertEqual(set(order[key]), {"ja", "en"})
            self.assertTrue(all(order[key].values()))

    def test_order_state_of_older_results_matches_the_board_by_name(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assert_order(pcb_gen.order_state(Path(tmp) / "nothing"), "absent")
            root = self.pack(tmp)
            self.assert_order(pcb_gen.order_state(root), "unverified")
            name = pcb_gen.BOARD_TEMPLATES["sensor_breakout"]["name"]
            for sim, state in (
                ({"board": name, "verdict": "fail"}, "circuit_failed"),
                ({"verdict": "fail"}, "circuit_failed"),
                ({"board": "different", "verdict": "fail"}, "unverified"),
                ({"board": name, "verdict": "pass"}, "ready"),
                ({"board": name, "verdict": "warn"}, "ready"),
                ({"board": name, "verdict": "warn", "detected": {"wiring": "unverified"}}, "unverified"),
                ({"board": name, "verdict": "fail", "nominal": False}, "unverified"),
                ({"board": name, "verdict": "fail", "kind": "motor_driver"}, "unverified"),
                ({"board": name, "verdict": "surprise"}, "preflight_failed"),
            ):
                with self.subTest(sim=sim):
                    (root / "circuit_sim.json").write_text(json.dumps({"kind": "pcb_power", "checks": [], **sim}))
                    self.assert_order(pcb_gen.order_state(root), state)

    def test_order_state_prefers_the_circuit_and_reports_every_reason(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = self.pack(tmp, verdict="fail", checks=[{"id": "power_short", "status": "fail", "label": "R1 bridges"},
                                                          {"id": "bus_current", "status": "pass", "label": "fine"}])
            (root / "pcb_mfg/bom_jlcpcb.csv").write_text("changed")
            order = pcb_gen.order_state(root)
            self.assert_order(order, "circuit_failed")
            self.assertTrue(order["shorted"])
            self.assertIn("SHORT CIRCUIT", order["desc"]["en"])
            self.assertEqual([(r["source"], r["code"]) for r in order["reasons"]],
                             [("circuit", "power_short"), ("preflight", "preflight")])
            (root / "circuit_sim.json").unlink()
            self.assert_order(pcb_gen.order_state(root), "preflight_failed")

    def test_order_state_fails_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = self.pack(tmp, board=pcb_gen.BOARD_TEMPLATES["sensor_breakout"]["name"], verdict="pass")
            self.assert_order(pcb_gen.order_state(root), "ready")
            boom = mock.Mock(side_effect=RuntimeError("boom"))
            for target, name in ((pcb_gen, "_read_preflight"), (pcb_gen, "_sim_covers_pack"),
                                 (pcb_gen.circuit_mod, "board_result"), (pcb_gen.easyeda, "_load_spec"),
                                 (pcb_gen.hashlib, "sha256"), (pcb_gen, "_order_state")):
                with self.subTest(name), mock.patch.object(target, name, boom):
                    order = pcb_gen.order_state(root)
                    self.assert_order(order, "preflight_failed")
                    self.assertEqual(order["reasons"][0]["code"], "order_check_error")
                    self.assertIn("boom", order["reasons"][0]["text"])
            for damaged in ("{", "[]", '{"verdict": NaN}'):
                with self.subTest(damaged):
                    (root / "pcb_mfg/power.json").write_text(damaged)
                    self.assert_order(pcb_gen.order_state(root), "preflight_failed")

    def test_download_names_come_from_the_order_state(self):
        from open3dbuilds import studio_server

        with tempfile.TemporaryDirectory() as tmp:
            root = self.pack(tmp)
            handler = studio_server.make_handler(None, studio_server.Pages(root), None, None, None)
            request = handler.__new__(handler)

            def served(name):
                request.reply = mock.Mock()
                request.artifact("pcb_mfg/" + name)
                return request.reply.call_args.kwargs["Content_Disposition"]

            for blocked in (False, True):
                if blocked:
                    (root / "circuit_sim.json").write_text(json.dumps({"kind": "pcb_power", "verdict": "fail"}))
                names = pcb_gen.order_state(root)["download"]
                for key, file in pcb_gen.ORDER_FILES.items():
                    with self.subTest(file=file, blocked=blocked):
                        self.assertIn(f'filename="{names[key]}"', served(file))
                        self.assertEqual("INSPECT_ONLY" in served(file), blocked)
            self.assertNotIn("INSPECT_ONLY", served("preflight.json"))
            self.assertIn("INSPECT_ONLY", served("%6Alcpcb_order_pack.zip"))
            if (root / "pcb_mfg/GERBERS.ZIP").is_file():  # a file system that ignores case
                self.assertIn("INSPECT_ONLY", served("GERBERS.ZIP"))
            (root / "circuit_sim.json").unlink()
            with mock.patch.object(pcb_gen, "_read_preflight", side_effect=RuntimeError("boom")):
                for file in pcb_gen.ORDER_FILES.values():
                    self.assertIn('filename="INSPECT_ONLY_DO_NOT_ORDER_', served(file))

    def test_cli_status_reports_the_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = self.pack(tmp)
            self.assertEqual(commands.run(["pcb", "status", str(root)])["order"], pcb_gen.order_state(root))
            self.assertNotIn("order", commands.run(["pcb", "status"]))

    def test_studio_kit_download_filename(self):
        from urllib.parse import unquote
        from open3dbuilds import studio_server

        with tempfile.TemporaryDirectory() as tmp:
            pages = studio_server.Pages(Path(tmp))
            handler = studio_server.make_handler(None, pages, None, None, None)
            request = handler.__new__(handler)
            request.reply = mock.Mock()
            root = pages.project / "versions/v001"
            (root / "files").mkdir(parents=True)
            (root / "files/report.json").write_text(json.dumps({"title": "卓上ケーブル整理トレー"}))
            (root / "kit.zip").write_bytes(b"kit")
            request.download("kit.zip")
            value = request.reply.call_args.kwargs["Content_Disposition"]
            self.assertTrue(value.isascii())
            fallback, encoded = value.split("filename*=UTF-8''")
            self.assertIn('filename="_-v001.zip"', fallback)
            self.assertEqual(unquote(encoded), "卓上ケーブル整理トレー-v001.zip")

    def test_rerun_keeps_existing_design(self):
        with tempfile.TemporaryDirectory() as tmp:
            command = [sys.executable, str(SCRIPTS / "cli.py"), "pcb", "generate", tmp,
                       "--template", "sensor_breakout", "--no-simulate"]

            def run(*extra):
                proc = subprocess.run([*command, *extra], capture_output=True, text=True, timeout=90)
                self.assertEqual(proc.returncode, 0, msg=proc.stderr)
                return json.loads(proc.stdout)

            self.assertNotIn("enclosureSkipped", run())
            design = Path(tmp) / "design.py"
            design.write_text("# mine\n")
            again = run()
            self.assertEqual(again["enclosureSkipped"], "design.py exists (pass --force to replace)")
            self.assertIsNone(again["enclosure"])
            self.assertTrue(again["packReady"])
            self.assertEqual(design.read_text(), "# mine\n")
            self.assertTrue(run("--force")["enclosure"]["ok"])
            self.assertNotEqual(design.read_text(), "# mine\n")

    def test_bad_board_name_and_size_are_reported_separately(self):
        part = {"name": "J1", "type": "pinheader", "pinCount": 2, "lcsc": "C124375"}
        for spec, message in (({"name": "テスト基板"}, "invalid board name \"テスト基板\""),
                              ({"name": "b", "widthMm": 900}, "invalid board size")):
            with self.subTest(message=message), tempfile.TemporaryDirectory() as tmp:
                with self.assertRaisesRegex(ValueError, message):
                    pcb_gen.generate_pcb(Path(tmp), spec={**spec, "components": [part]}, enclosure=False,
                                         simulate=False)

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
        parts["R_GATE"].update(footprint="0805", lcsc="C17408")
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

    def test_imu_servo_controller_full_pack(self):
        with tempfile.TemporaryDirectory() as tmp:
            proj = Path(tmp)
            result = pcb_gen.generate_pcb(proj, template="imu_servo_controller", simulate=False)
            self.assertEqual(result["version"], "0.2.2")
            self.assertTrue(result["packReady"], result["preflightIssues"])
            self.assertEqual(result["unverifiedParts"], [])
            self.assertEqual(result["drcWarnings"], [])
            self.assertTrue(result["enclosure"]["ok"])
            self.assertEqual((result["gridMm"], result["clearanceMm"]), (0.125, 0.15))
            self.assertEqual(result["routedTraces"], len(pcb_gen.BOARD_TEMPLATES["imu_servo_controller"]["traces"]))
            self.assertTrue(pcb_gen.mfg_summary(proj)["packReady"])
            files = result["files"]
            records = json.loads(Path(files["circuitJson"]).read_text())
            ports = {x["pcb_port_id"]: x for x in records if x["type"] == "pcb_port"}
            routes = [x for x in records if x["type"] == "pcb_trace"]
            self.assertEqual({x["net"] for x in routes}, {x["net"] for x in records if x["type"] == "source_net"})
            self.assertEqual({p for p, x in ports.items() if not x["no_connect"]},
                             {p for t in routes for p in t["connectsTo"]})
            self.assertEqual(sum(t["widthMm"] == 1.0 for t in routes), 24)
            self.assertEqual({t["widthMm"] for t in routes}, {0.15, 0.18, 0.25, 0.6, 1.0})
            for i in range(1, 13):
                self.assertEqual(ports[f"J_S{i}.2"]["net"], ports["J_PWR.1"]["net"])
                self.assertEqual(ports[f"J_S{i}.3"]["net"], ports["J_PWR.2"]["net"])
                self.assertEqual(ports[f"J_S{i}.1"]["net"], ports[f"U1.{i+5 if i<=8 else i+6}"]["net"])
            self.assertNotEqual(ports["J_PWR.1"]["net"], ports["U1.28"]["net"])
            self.assertEqual(ports["U1.27"]["net"], ports["U2.14"]["net"])
            self.assertEqual(ports["U1.26"]["net"], ports["U2.13"]["net"])
            for trace in routes:
                for endpoint, pad in zip((trace["route"][0], trace["route"][-1]), trace["connectsTo"]):
                    for axis in ("x", "y"):
                        self.assertAlmostEqual(endpoint[axis], ports[pad][axis], places=6)
            pcb = Path(files["kicadPcb"]).read_text()
            self.assertEqual(pcb.count("(pad "), len(ports) + 4)
            self.assertEqual(pcb.count('(layer "F.CrtYd")'), 3)
            for footprint, count in (("TSSOP-28", 28), ("LGA-14", 14), ("SOT223", 4)):
                lib = Path(files["kicadPcb"]).parent / "T3.pretty" / (footprint + ".kicad_mod")
                self.assertEqual(lib.read_text().count("(pad "), count)
            svg = ET.parse(files["pcbSvg"])
            self.assertEqual(len(svg.findall(".//*[@class='pin-1']")), 3)
            model = json.loads((proj / "inputs/pcb_spec.json").read_text())
            self.assertEqual(len(model["mountingHoles"]), 4)
            parts = {x["ref"]: x for x in model["components"]}
            self.assertEqual([parts[k]["height"] for k in ("U1", "U2", "U3")], [1.2, 0.87, 1.8])
            self.assertEqual(parts["U2"]["bbox"], [-8.5, 7.75, -5.5, 10.25])
            self.assert_widths(files, routes)

    def assert_widths(self, files, routes):
        # Compare strokes, not just aperture declarations: an unused definition
        # could otherwise conceal a plotter emitting every route with one tool.
        pcb = Path(files["kicadPcb"]).read_text()
        svg = ET.parse(files["pcbSvg"])
        expected = []
        with zipfile.ZipFile(files["gerbersZip"]) as pack:
            job = json.loads(pack.read("Gerber_job.gbrjob"))
            self.assertEqual(job["Header"]["GenerationSoftware"]["Version"], "0.2.2")
            for layer in ("B.Cu", "F.Cu"):
                data = pack.read(layer.replace(".", "_") + ".gbr").decode()
                tools = {code: float(w) for code, w in re.findall(r"%ADD(\d+)C,([\d.]+)\*%", data)}
                region, active, strokes = False, None, []
                for line in data.splitlines():
                    if line in ("G36*", "G37*"):
                        region = line == "G36*"
                    elif re.fullmatch(r"D\d+\*", line):
                        active = tools[line[1:-1]]
                    elif not region and line.endswith("D01*"):
                        strokes.append(active)
                widths = [t["widthMm"] for t in routes for a, b in zip(t["route"], t["route"][1:])
                          if a["layer"] == b["layer"] == layer]
                self.assertEqual(strokes, widths)
                expected.extend(widths)
        actual = [float(v) for v in re.findall(r"\(segment [^\n]+?\(width ([\d.]+)\)", pcb)]
        self.assertCountEqual(actual, expected)
        self.assertEqual([float(n.attrib["stroke-width"]) for n in svg.findall(".//{*}path")], expected)

    def test_dip_qfn_tssop_and_custom_pads(self):
        for kind, fields, expected, count in (
            ("dip", {"pinCount": 40, "rowSpacingMm": 17.78}, "thru_hole circle", 40),
            ("qfn", {"pinCount": 16, "exposedPadMm": [1.2, 1.5]}, "smd rect", 17),
            ("tssop", {"pinCount": 28, "pitchMm": 0.65}, "smd rect", 28),
            ("custom", {"pads": [{"num": 7, "name": "SENSE", "x": -1.25, "y": 0.75, "w": 0.5, "h": 0.25},
                                 {"num": 9, "x": 1.25, "y": 0.75, "w": 1.5, "h": 2, "drill": 0.8}],
                        "pcbRotation": 37, "heightMm": 3.7}, "thru_hole rect", 2),
        ):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as tmp:
                part = dict(name="U1", type=kind, lcsc="C999991", **fields)
                if kind != "custom":
                    part["noConnect"] = list(range(2, count))
                start = "SENSE" if kind == "custom" else "pin1"
                end = {"custom": "pin9", "qfn": "EP"}.get(kind, f"pin{count}")
                spec = {"widthMm": 60, "heightMm": 60, "components": [part],
                        "traces": [{"from": f".U1 > .{start}", "to": f".U1 > .{end}"}]}
                result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
                self.assertTrue(result["packReady"], result["preflightIssues"])
                self.assertEqual(result["unverifiedParts"], ["U1 (C999991)"])
                self.assertEqual(result["gridMm"], {"dip": 0.5, "qfn": 0.125}.get(kind, 0.25))
                pcb = Path(result["files"]["kicadPcb"]).read_text()
                self.assertEqual(pcb.count("(pad "), count)
                self.assertIn(expected, pcb)
                if kind == "dip":
                    self.assertEqual(pcb.count("(size 1.7 1.7) (drill 1)"), 40)
                    self.assertIn("C1.000000", (Path(result["files"]["gerberDir"]) / "drill-L1-L2.drl").read_text())
                if kind == "custom":
                    self.assertIn('(pad "7" smd rect (at -1.250000 -0.750000 37)', pcb)
                    data = json.loads(Path(result["files"]["circuitJson"]).read_text())
                    route = next(x["route"] for x in data if x["type"] == "pcb_trace")
                    self.assertEqual([(p["x"], p["y"]) for p in (route[0], route[-1])],
                                     [(p["x"], p["y"]) for p in data if p["type"] == "pcb_port"])
                    model = json.loads((Path(tmp) / "inputs/pcb_spec.json").read_text())
                    self.assertEqual(model["components"][0]["height"], 3.7)
                if kind == "qfn":
                    self.assertIn('(pad "17" smd rect', pcb)
                    self.assertIn("(size 1.2 1.5)", pcb)

    def test_drill_overrides_and_fabrication_limits(self):
        for kind in ("dip", "pinheader"):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as tmp:
                part = dict(name="J", type=kind, pinCount=2, lcsc="C998", drillMm=1.1, padDiameterMm=1.4)
                spec = dict(components=[part], traces=[{"from": ".J > .pin1", "to": ".J > .pin2"}])
                res = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
                self.assertTrue(res["packReady"], res["preflightIssues"])
                self.assertEqual(Path(res["files"]["kicadPcb"]).read_text().count("(size 1.4 1.4) (drill 1.1)"), 2)
                for drill in (0, 0.29, 1.101, 1.4, -1, None):
                    part["drillMm"] = drill
                    with self.assertRaisesRegex(ValueError, "drill|annular"):
                        pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
        with tempfile.TemporaryDirectory() as tmp:
            for part, reason in (
                (dict(type="custom", pads=[dict(w=1, h=1, drill=0.01)]), "0.30"),
                (dict(type="custom", pads=[dict(w=2, h=1, drill=0.99)]), "annular ring"),
                (dict(type="hole", diameter=0.29), "0.30"),
            ):
                with self.subTest(part=part), self.assertRaisesRegex(ValueError, reason):
                    pcb_gen.generate_pcb(Path(tmp), spec={"components": [dict(part, name="A")]},
                                         enclosure=False, simulate=False)

    def test_hole_mm_rejected_by_wrapper_and_native_compiler(self):
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            for kind, key in (("pinheader", "drillMm"), ("dip", "drillMm"), ("hole", "diameter")):
                spec = dict(components=[dict(name="X", type=kind, holeMm=1.3)])
                with self.subTest(kind=kind):
                    with self.assertRaisesRegex(ValueError, f"holeMm.*{key}"):
                        pcb_gen.generate_pcb(project, spec=spec, enclosure=False, simulate=False)
                    source = project / "bad.json"
                    source.write_text(json.dumps(spec))
                    proc = subprocess.run([self.binary, source, project], capture_output=True, text=True)
                    self.assertNotEqual(proc.returncode, 0)
                    self.assertRegex(proc.stderr, f"holeMm.*{key}")

    def test_mounting_hole_intersects_ic_body(self):
        chip = dict(name="U1", type="soic", pinCount=8, lcsc="C998", noConnect=list(range(2, 9)))
        header = dict(name="J1", type="pinheader", pinCount=1, lcsc="C997", pcbX=22)
        hole = dict(name="MH", type="hole", diameter=3.2)
        spec = dict(widthMm=60, heightMm=60, components=[hole, chip, header],
                    traces=[{"from": ".U1 > .pin1", "to": ".J1 > .pin1"}])
        with tempfile.TemporaryDirectory() as tmp:
            for allow in (False, True):
                hole["allowOverlap"] = allow
                result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
                self.assertEqual(result["packReady"], allow, result["preflightIssues"])
                if not allow:
                    self.assertIn("body overlap: U1 and mounting hole MH", str(result["preflightIssues"]))

    def test_npth_pad_clearance_boundary_and_reroute(self):
        # Isolate copper clearance from the separate package body check.
        parts = [dict(name=ref, type="pinheader", pinCount=1, pcbX=x, lcsc="C998", bodyHeightMm=1.7)
                 for ref, x in (("J1", -6), ("J2", 6))]
        parts.append(dict(name="H1", type="hole", diameter=2, pcbX=-6))
        spec = dict(components=parts, clearanceMm=0.15, gridMm=0.1,
                    traces=[{"from": ".J1 > .pin1", "to": ".J2 > .pin1", "widthMm": 0.2}])
        with tempfile.TemporaryDirectory() as tmp:
            for gap, clearance, ready in ((0.24, 0.15, False), (0.25, 0.15, True), (0.25, 0.30, False)):
                spec["clearanceMm"] = clearance
                parts[-1]["pcbY"] = 1 + 0.85 + gap
                res = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
                self.assertEqual(res["packReady"], ready, res["preflightIssues"])
                self.assertEqual(any("NPTH pad clearance" in w for w in res["drcWarnings"]), not ready)
            # A straight path would leave 0.20 mm to the hole. Both layers must detour.
            parts[-1].update(pcbX=0, pcbY=1.3)
            spec["clearanceMm"] = 0.15
            res = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
            self.assertTrue(res["packReady"], res["preflightIssues"])
            records = json.loads(Path(res["files"]["circuitJson"]).read_text())
            route = next(r["route"] for r in records if r["type"] == "pcb_trace")
            self.assertLess(min(p["y"] for p in route), 16)
            for drill, y, reason in ((0.29, 12, "minimum drill"), (0.36, 12, "annular ring"),
                                     (0.3, 15.8, "NPTH copper clearance")):
                via = dict(type="pcb_via", outer_diameter=0.65, hole_diameter=drill, x=24, y=y)
                Path(res["files"]["circuitJson"]).write_text(json.dumps(records + [via]))
                report = pcb_gen.preflight(Path(tmp))
                self.assertFalse(report["packReady"])
                self.assertIn(reason, str(report["issues"]))

    def test_body_overlap_requires_explicit_opt_in(self):
        u = dict(name="U1", type="soic", pinCount=8, lcsc="C998", noConnect=list(range(2, 8)))
        cap = dict(name="C1", type="capacitor", value="100nF", lcsc="C14663", pcbRotation=90)
        spec = dict(components=[u, cap], traces=[{"from": ".U1 > .pin1", "to": ".C1 > .pin2"},
                                                 {"from": ".U1 > .pin8", "to": ".C1 > .pin1"}])
        with tempfile.TemporaryDirectory() as tmp:
            for allow in (False, True):
                cap["allowOverlap"] = allow
                result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
                self.assertEqual(result["packReady"], allow, result["preflightIssues"])
                if not allow:
                    self.assertIn("body overlap: U1 and C1", str(result["preflightIssues"]))
            for bad in (None, 1, "true"):
                cap["allowOverlap"] = bad
                with self.assertRaisesRegex(ValueError, "allowOverlap"):
                    pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
            cap.update(allowOverlap=True, pcbX=-2.7, pcbY=1.905)
            result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
            self.assertIn("short circuit", str(result["preflightIssues"]))

    def test_dnp_keeps_copper_and_excludes_assembly(self):
        spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["sensor_breakout"])
        header = spec["components"][0]
        header.pop("lcsc")
        with tempfile.TemporaryDirectory() as tmp:
            for dnp in (False, True):
                header["dnp"] = dnp
                result = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
                self.assertEqual(result["packReady"], dnp, result["preflightIssues"])
            self.assertEqual(result["dnpParts"], ["J_I2C"])
            self.assertEqual(result["unverifiedParts"], [])
            records = json.loads(Path(result["files"]["circuitJson"]).read_text())
            self.assertTrue(next(r["dnp"] for r in records if r.get("name") == "J_I2C"))
            self.assertEqual(sum(r.get("pcb_port_id", "").startswith("J_I2C.") for r in records), 4)
            with zipfile.ZipFile(result["files"]["jlcpcbOrderPack"]) as pack:
                for name in ("bom_jlcpcb.csv", "cpl_jlcpcb.csv"):
                    self.assertNotIn(b"J_I2C", pack.read(name))
            self.assertTrue(pcb_gen.preflight(Path(tmp))["packReady"])

    def test_spec_key_typos_never_use_defaults(self):
        spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["sensor_breakout"])
        with tempfile.TemporaryDirectory() as tmp:
            for key in ("widthmm", "heightmm", "width", "height", "gridmm", "tracewidthmm", "powerwidthmm"):
                with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                    pcb_gen.generate_pcb(Path(tmp), spec={**spec, key: 2.0}, enclosure=False, simulate=False)
            spec["traces"][0]["widthmm"] = 2
            path = Path(tmp) / "custom.json"
            path.write_text(json.dumps(spec))
            with self.assertRaisesRegex(ValueError, r"traces\[0\].widthmm.*widthMm"):
                pcb_gen.generate_pcb(Path(tmp), board_file=path, enclosure=False, simulate=False)

    def test_switching_board_names_backs_up_previous_spec(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            spec = root / "pcb_mfg/board_spec.json"
            custom = root / "custom.json"
            custom.write_text(json.dumps(dict(pcb_gen.BOARD_TEMPLATES["sensor_breakout"], name="mine")))
            pcb_gen.generate_pcb(root, board_file=custom, enclosure=False, simulate=False)
            pcb_gen.generate_pcb(root, board_file=spec, enclosure=False, simulate=False)
            self.assertEqual(list(spec.parent.glob("board_spec.json.bak-*")), [])
            with self.assertRaises(ValueError):
                pcb_gen.generate_pcb(root, spec={"name": "invalid", "components": []}, enclosure=False, simulate=False)
            self.assertEqual(spec.read_bytes(), custom.read_bytes())
            pcb_gen.generate_pcb(root, enclosure=False, simulate=False)
            default_data = spec.read_bytes()
            pcb_gen.generate_pcb(root, board_file=custom, enclosure=False, simulate=False)
            self.assertCountEqual([p.read_bytes() for p in spec.parent.glob("board_spec.json.bak-*")],
                                  [custom.read_bytes(), default_data])
            self.assertEqual(spec.read_bytes(), custom.read_bytes())

    def test_power_widths_and_explicit_overrides(self):
        parts = [dict(name=name, type="pinheader", pinCount=4, pcbX=x, lcsc="C124378", pcbRotation=90,
                      pinLabels=["+5V", "GND", "PWM", "SDA"]) for name, x in (("J1", -8), ("J2", 8))]
        traces = [{"from": f".J1 > .pin{i}", "to": f".J2 > .pin{i}"} for i in range(1, 5)]
        traces[0]["widthMm"] = 1.2
        traces[2]["widthMm"] = 0.15
        spec = dict(components=parts, traces=traces, traceWidthMm=0.32, powerWidthMm=0.9,
                    clearanceMm=0.18, gridMm=0.2)
        with tempfile.TemporaryDirectory() as tmp:
            res = pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)
            self.assertTrue(res["packReady"], res["preflightIssues"])
            self.assertEqual((res["gridMm"], res["clearanceMm"]), (0.2, 0.18))
            records = json.loads(Path(res["files"]["circuitJson"]).read_text())
            routes = [r for r in records if r["type"] == "pcb_trace"]
            self.assertEqual([t["widthMm"] for t in routes], [1.2, 0.9, 0.15, 0.32])
            self.assert_widths(res["files"], routes)
            for trace in routes:
                self.assertEqual({p["width"] for p in trace["route"]}, {trace["widthMm"]})

    def test_native_csv_and_no_connect_are_explicit(self):
        with tempfile.TemporaryDirectory() as tmp:
            part = dict(name="-U", type="custom", lcsc="C99911", value=" +1", pads=[
                dict(num=i, x=i, w=0.5, h=0.4) for i in range(1, 4)])
            spec = dict(components=[part], traces=[{"from": ".-U > .pin1", "to": ".-U > .pin2"}])
            source = Path(tmp) / "input.json"
            source.write_text(json.dumps(spec))
            data = json.loads(subprocess.check_output([str(self.binary), str(source), tmp], text=True))
            self.assertIn("unconnected pin -U.3", data["drcWarnings"])
            for key in ("bomCsv", "cplCsv"):
                with Path(data["files"][key]).open(newline="") as stream:
                    row = next(csv.DictReader(stream))
                    self.assertEqual(row["Designator"], "'-U")
                    if key == "bomCsv":
                        self.assertEqual(row["Value"], "' +1")
            part["noConnect"] = [1]
            with self.assertRaisesRegex(ValueError, "noConnect pin"):
                pcb_gen.generate_pcb(Path(tmp), spec=spec, enclosure=False, simulate=False)


if __name__ == "__main__":
    unittest.main()
