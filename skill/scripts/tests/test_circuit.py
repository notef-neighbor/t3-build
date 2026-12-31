"""Tests for real ngspice SPICE circuit simulation and MuJoCo mechatronics co-simulation."""

from __future__ import annotations

import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

from open3dbuilds import circuit, pcb_gen  # noqa: E402
from open3dbuilds.studio_tools import Tools  # noqa: E402
from open3dbuilds.live import Live  # noqa: E402


class CircuitTest(unittest.TestCase):
    def setUp(self):
        if not circuit.find_ngspice():
            self.skipTest("ngspice is not installed")
        self.tmp = tempfile.TemporaryDirectory(prefix="o3d_circuit_")
        self.addCleanup(self.tmp.cleanup)
        self.project = Path(self.tmp.name) / "proj"
        self.project.mkdir()

    def assert_replay(self, filename):
        inputs = self.project / "inputs"
        self.assertIn(f"wrdata {filename} ", (inputs / "circuit.cir").read_text())
        replay = subprocess.run([circuit.find_ngspice(), "-b", "circuit.cir"], cwd=inputs,
                                capture_output=True, text=True, timeout=15)
        self.assertEqual(replay.returncode, 0, replay.stderr)
        self.assertGreater(len(circuit._parse_wrdata(inputs / filename)), 40)

    def board(self, spec=None, template="pwm_motor_controller"):
        return pcb_gen.generate_pcb(self.project, template=template, spec=spec, enclosure=False, simulate=False)

    def bare_board(self, parts, traces):
        """A board from short part tuples, wired by "NAME.pin" pairs."""
        components = []
        for i, (name, kind, extra) in enumerate(parts):
            components.append({"name": name, "type": kind, "pcbX": -18 + 12 * (i % 4), "pcbY": -8 + 10 * (i // 4),
                               "lcsc": "C1", **extra})
        wires = [{"from": ".{} > .{}".format(*a.split(".")), "to": ".{} > .{}".format(*b.split("."))}
                 for a, b in traces]
        return self.board({"name": "b", "widthMm": 60, "heightMm": 40, "components": components, "traces": wires})

    def imported_board(self, components=()):
        spec = {
            "schema": circuit.easyeda.SCHEMA,
            "source": {"kind": "kicad", "origin": [0, 0], "ySign": 1},
            "board": {"thickness": 1.6, "outline": {
                "start": [0, 0],
                "segments": [{"type": "line", "to": pt} for pt in [[20, 0], [20, 10], [0, 10]]],
            }},
            "components": [{"ref": ref, "label": label, "side": "top", "bbox": [1, 1, 2, 2], "height": 1,
                            "heightSource": "package", "keepout": False} for ref, label in components],
        }
        (self.project / "pcb_spec.json").write_text(json.dumps(spec))

    def test_pcb_power_conservation_and_replay(self):
        self.board()
        for duty in (0, 5, 65, 100):
            with self.subTest(duty=duty):
                res = circuit.simulate_pcb_power_tree(self.project, load_duty=duty)
                m = res["metrics"]
                self.assertEqual(res["verdict"], "pass", res["checks"])
                self.assertEqual(res["detected"]["wiring"], "board-netlist")
                self.assertEqual(res["measurement"]["steadyWindowMs"], [4.0, 10.0])
                # Independent DC estimate: 8.2 ohm winding through the switch, plus LED and 1k.
                rail = m["vBusAvgV"]
                expected = duty / 100 * rail / (8.2 + 0.055) + (rail - 2.1) / 1010
                self.assertAlmostEqual(m["avgCurrentMa"], 1000 * expected, delta=4)
                self.assertGreaterEqual(m["inputPowerMw"], m["loadPowerMw"] - 0.1)
                self.assertAlmostEqual(m["inputPowerMw"], 5 * m["avgCurrentMa"], delta=1)
                self.assertEqual(m["ldoLossMw"], 0)
                self.assertEqual(m["v3v3AvgV"], "—")
                self.assertNotIn("v3v3", res["waveforms"])
        self.assert_replay("pcb_wave.dat")
        self.assertEqual(circuit.load_result(self.project), res)

    def test_pcb_models_differ_per_template(self):
        results = {}
        for template in ("pwm_motor_controller", "sensor_breakout", "smart_pocket_gadget"):
            with self.subTest(template=template):
                self.board(template=template)
                res = circuit.simulate_pcb_power_tree(self.project)
                self.assertEqual(res["verdict"], "pass", res["checks"])
                self.assertFalse(res["detected"]["ldo"])
                results[template] = res
                self.assert_replay("pcb_wave.dat")
        pwm, sensor, gadget = results.values()
        self.assertGreater(pwm["metrics"]["avgCurrentMa"], 350)
        self.assertAlmostEqual(sensor["metrics"]["avgCurrentMa"], (5 - 2.9) / 1.01, delta=0.1)
        # 3V3 board with no regulator: 40 mA display plus one GPIO-driven LED.
        self.assertAlmostEqual(gadget["metrics"]["avgCurrentMa"], 40 + (3.3 - 2.1) / 0.365, delta=0.6)
        self.assertEqual(gadget["params"]["supplyV"], 3.3)
        self.assertEqual(gadget["metrics"]["vBusAvgV"], "—")
        self.assertIn("3V3", gadget["rails"][0]["name"])

    def test_imu_ldo_drives_real_output_net_and_drops_out(self):
        self.board(template="imu_servo_controller")
        result = circuit.simulate_pcb_power_tree(self.project)
        self.assertTrue(result["detected"]["ldo"])
        self.assertEqual(result["verdict"], "warn", result["checks"])
        self.assertEqual(sum(line.startswith("Vsrc") for line in result["netlist"].splitlines()), 1)
        self.assertIn("Cldo ldoout 0 10.3u", result["netlist"])
        self.assertIn("U3 AMS1117-3.3", str(result["assumptions"]))
        ldo = next(s for s in result["assumptions"] if "on-board 3.3 V LDO" in s)
        self.assertRegex(ldo, r"from [^,]*5V[^,]* to [^,]*3V3")
        self.assertNotRegex(ldo, r"\bn\d+\b")
        external = next(c for c in result["checks"] if c["id"] == "unmodeled_connector")
        self.assertIn("J_I2C", external["label"])  # powered by the LDO output
        self.assertIn("J_S12", external["label"])
        self.assertNotIn("J_PWR", external["label"])
        self.assertNotIn("no on-board regulator", str(result["assumptions"]))
        for model in ("PCA9685", "BMI270"):
            self.assertTrue(any(model in s and "unmodeled" in s for s in result["assumptions"]))
        self.assertEqual(next(r["regulator"] for r in result["rails"] if "3V3" in r["name"]), "U3")
        m = result["metrics"]
        self.assertAlmostEqual(m["v3v3AvgV"], 3.3, delta=0.01)
        self.assertAlmostEqual(m["avgCurrentMa"], 6.685, delta=0.02)
        self.assertGreater(m["ldoLossMw"], 10)
        self.assertAlmostEqual(m["inputPowerMw"], m["loadPowerMw"] + m["ldoLossMw"], delta=0.1)
        result = circuit.simulate_pcb_power_tree(self.project, supply_v=3.6)
        self.assertEqual(result["verdict"], "fail", result["checks"])
        self.assertAlmostEqual(result["metrics"]["v3v3AvgV"], 2.4, delta=0.02)
        self.assertIn("rail_3v3", [c["id"] for c in result["checks"] if c["status"] == "fail"])
        self.assert_replay("pcb_wave.dat")

    def test_cmos_ldo_resolves_labelled_pins_and_requires_ground(self):
        for kind in ("to252", "custom"):
            ldo = dict(value="AP2112-3.3", lcsc="C901", pinLabels=["VIN", "GND", "VOUT", "TAB"],
                       noConnect=[4])
            if kind == "custom":
                ldo["pads"] = [dict(x=x, w=1, h=1) for x in (-3, -1, 1, 3)]
            parts = [("J", "pinheader", dict(pinCount=2, lcsc="C124375", pinLabels=["5V", "GND"])),
                     ("U", kind, ldo), ("R", "resistor", dict(value="1k", lcsc="C21190"))]
            wires = [("J.pin1", "U.VIN"), ("U.VOUT", "R.pin1"), ("J.pin2", "R.pin2")]
            with self.subTest(kind=kind):
                self.bare_board(parts, [*wires, ("J.pin2", "U.GND")])
                result = circuit.simulate_pcb_power_tree(self.project, supply_v=3.6)
                self.assertTrue(result["detected"]["ldo"])
                self.assertAlmostEqual(result["metrics"]["v3v3AvgV"], 3.3, delta=0.02)
                self.assertIn("0.3 V dropout", str(result["assumptions"]))
                ldo["noConnect"].append(2)
                self.bare_board(parts, wires)
                result = circuit.simulate_pcb_power_tree(self.project)
                self.assertFalse(result["detected"]["ldo"])
                self.assertEqual(result["verdict"], "warn")

    def test_unknown_active_ic_cannot_pass_with_zero_load(self):
        self.bare_board([("J", "pinheader", dict(pinCount=2, lcsc="C124375", pinLabels=["3V3", "GND"])),
                         ("U", "soic", dict(value="MysteryIC", lcsc="C987", noConnect=list(range(2, 8))))],
                        [("J.pin1", "U.pin1"), ("J.pin2", "U.pin8")])
        result = circuit.simulate_pcb_power_tree(self.project)
        self.assertEqual(result["verdict"], "warn")
        self.assertEqual([c["id"] for c in result["checks"] if c["status"] == "warn"], ["unmodeled_ic"])
        self.assertIn("MysteryIC: unmodeled", str(result["assumptions"]))

    def test_powered_headers_cannot_pass_with_zero_load(self):
        servo = dict(pinCount=3, lcsc="C5116482", pinLabels=["PWM", "5V", "GND"])
        self.bare_board([
            ("CN_PAN", "pinheader", servo),
            ("HDR_TILT", "pinheader", servo),
            ("J_PWR", "pinheader", dict(pinCount=2, lcsc="C124375", pinLabels=["5V", "GND"])),
            ("P_SIG", "pinheader", dict(pinCount=2, lcsc="C124375", pinLabels=["PWM", "GND"])),
        ], [("CN_PAN.PWM", "HDR_TILT.PWM"), ("HDR_TILT.PWM", "P_SIG.PWM"),
            ("CN_PAN.5V", "HDR_TILT.5V"), ("HDR_TILT.5V", "J_PWR.5V"),
            ("CN_PAN.GND", "HDR_TILT.GND"), ("HDR_TILT.GND", "J_PWR.GND"), ("J_PWR.GND", "P_SIG.GND")])
        result = circuit.simulate_pcb_power_tree(self.project)
        self.assertEqual(result["metrics"]["avgCurrentMa"], 0)
        self.assertEqual(result["verdict"], "warn")
        check, = [c for c in result["checks"] if c["id"] == "unmodeled_connector"]
        self.assertEqual(check["status"], "warn")
        self.assertIn(check["label"], result["assumptions"])
        self.assertEqual(set(check["label"].split(":")[0].split(", ")), {"CN_PAN", "HDR_TILT"})

    def light(self, *, ref="J_LIGHT", series=False, supply="5V"):
        """5 V to an external lamp, whose return goes through a MOSFET (Round 17 #42)."""
        parts = [("J_PWR", "pinheader", dict(pinCount=3, lcsc="C5116482", pinLabels=[supply, "GND", "PWM"])),
                 (ref, "pinheader", dict(pinCount=2, lcsc="C124375", pinLabels=["L_POS", "L_NEG"])),
                 ("Q1", "mosfet", dict(footprint="sot23", lcsc="C20917"))]
        wires = [("J_PWR.pin1", f"{ref}.pin1"), ("Q1.source", "J_PWR.pin2"), ("Q1.gate", "J_PWR.pin3")]
        if series:
            parts.append(("R1", "resistor", dict(value="10", lcsc="C2")))
            wires += [(f"{ref}.pin2", "R1.pin1"), ("R1.pin2", "Q1.drain")]
        else:
            wires.append((f"{ref}.pin2", "Q1.drain"))
        self.bare_board(parts, wires)
        return circuit.simulate_pcb_power_tree(self.project)

    def test_switched_connector_without_a_load_model_never_passes(self):
        for case in ({}, {"series": True}, {"ref": "CN1"}, {"ref": "J_LCD_BL"}):
            with self.subTest(**case):
                result = self.light(**case)
                self.assertEqual(result["verdict"], "warn", result["checks"])
                check, = [c for c in result["checks"] if c["id"] == "unmodeled_connector"]
                self.assertEqual(check["status"], "warn")
                self.assertTrue(check["label"].startswith(case.get("ref", "J_LIGHT") + ": "), check["label"])
                self.assertIn(check["label"], result["assumptions"])
                self.assertIn("J_PWR: assumed board supply input", result["assumptions"])
                self.assertTrue(any(c["label"].startswith("Modeled supply draw") for c in result["checks"]))
        # A motor has a model, so the same wiring says nothing about unknown loads.
        self.assertNotIn("unmodeled_connector", [c["id"] for c in self.light(ref="J_MOTOR")["checks"]])

    def test_lamp_made_from_the_motor_template_warns(self):
        spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["pwm_motor_controller"])
        part = next(c for c in spec["components"] if c["name"] == "J_MOTOR")
        part.update(name="J_LIGHT", pinLabels=["L_POS", "L_NEG"])
        spec["traces"] = [{k: v.replace("J_MOTOR", "J_LIGHT") for k, v in t.items()} for t in spec["traces"]]
        self.board(spec)
        result = circuit.simulate_pcb_power_tree(self.project)
        self.assertEqual(result["verdict"], "warn")
        self.assertIn("J_LIGHT: external connector loads not modeled", str(result["assumptions"]))

    def order(self):
        return pcb_gen.order_state(self.project)

    def failing_board(self):
        """Its 33 ohm resistor burns at 5 V: a fault that only the simulation finds."""
        self.bare_board([("J1", "pinheader", {"pinCount": 2, "pinLabels": ["5V", "GND"], "lcsc": "C124375"}),
                         ("R1", "resistor", {"value": "33", "lcsc": "C2"})],
                        [("J1.pin1", "R1.pin1"), ("R1.pin2", "J1.pin2")])

    def assert_blocked(self):
        order = self.order()
        self.assertEqual(order["state"], "circuit_failed", order["reasons"])
        self.assertTrue(order["blocked"])
        for name in order["download"].values():
            self.assertTrue(name.startswith("INSPECT_ONLY_DO_NOT_ORDER_"), name)

    def other_runs(self):
        return {
            "motor": lambda: circuit.simulate_motor_driver(self.project),
            "netlist": lambda: circuit.simulate_custom_netlist(self.project, "* rc\nV1 a 0 5\nR1 a 0 1k\n.end\n"),
            "firmware": lambda: circuit.simulate_gadget_electrical(self.project),
            "low voltage": lambda: circuit.simulate_pcb_power_tree(self.project, supply_v=3.0),
            "no load": lambda: circuit.simulate_pcb_power_tree(self.project, load_duty=0),
        }

    def test_board_failure_survives_every_later_run(self):
        self.failing_board()
        self.assertEqual(self.order()["state"], "unverified")
        self.assertEqual(circuit.simulate_pcb_power_tree(self.project)["verdict"], "fail")
        self.assert_blocked()
        for label, run in [*self.other_runs().items(), *reversed(self.other_runs().items())]:
            with self.subTest(label):
                run()
                self.assert_blocked()
        self.assertEqual(circuit.status(self.project)["boardSim"]["verdict"], "fail")

    def test_failure_of_an_older_project_survives_every_later_run(self):
        """There the only result of the board is in the file that every run replaces."""
        self.failing_board()
        old = circuit.simulate_pcb_power_tree(self.project)
        for key in ("boardSha256", "nominal"):
            del old[key]
        for label, run in self.other_runs().items():
            with self.subTest(label):
                (self.project / circuit.POWER_FILE).unlink(missing_ok=True)
                (self.project / "circuit_sim.json").write_text(json.dumps(old))
                self.assert_blocked()
                run()
                self.assert_blocked()

    def test_trying_out_a_voltage_does_not_block_a_good_board(self):
        self.board(template="smart_pocket_gadget")
        circuit.simulate_pcb_power_tree(self.project, supply_v=20)
        self.assertEqual(self.order()["state"], "unverified")
        circuit.simulate_pcb_power_tree(self.project)
        self.assertEqual(self.order()["state"], "ready")
        tried = circuit.simulate_pcb_power_tree(self.project, supply_v=5)
        self.assertEqual((tried["verdict"], tried["nominal"]), ("fail", False))
        self.assertEqual(self.order()["state"], "ready")
        # The rated voltage is no experiment, even if somebody typed it.
        self.assertTrue(circuit.simulate_pcb_power_tree(self.project, supply_v=3.3)["nominal"])

    def test_short_found_while_trying_out_a_voltage_blocks(self):
        """A 0 ohm link passes preflight, and no voltage or load makes it safe."""
        self.bare_board([("J1", "pinheader", {"pinCount": 2, "pinLabels": ["5V", "GND"], "lcsc": "C124375"}),
                         ("R1", "resistor", {"value": "0", "lcsc": "C2"})],
                        [("J1.pin1", "R1.pin1"), ("R1.pin2", "J1.pin2")])
        self.assertEqual(self.order()["state"], "unverified")
        circuit.simulate_pcb_power_tree(self.project, supply_v=9, load_duty=10)
        self.assert_blocked()
        self.assertTrue(self.order()["shorted"])

    def test_result_belongs_to_one_exact_netlist(self):
        netlist = self.project / "pcb_mfg/circuit.json"
        for make, before in ((lambda: self.board(template="sensor_breakout"), "ready"), (self.failing_board, "circuit_failed")):
            with self.subTest(before):
                make()
                circuit.simulate_pcb_power_tree(self.project)
                self.assertEqual(self.order()["state"], before)
                sha = self.order()["boardSha256"]
                self.assertEqual(json.loads((self.project / circuit.POWER_FILE).read_text())["boardSha256"], sha)
                netlist.write_bytes(netlist.read_bytes() + b" ")
                self.assertEqual(self.order()["state"], "preflight_failed")
                pcb_gen.preflight(self.project)
                order = self.order()
                self.assertEqual((order["state"], order["blocked"]), ("unverified", False))
                self.assertEqual(order["reasons"][0]["code"], "simulation_stale")
                self.assertNotEqual(order["boardSha256"], sha)

    def test_every_entry_point_gives_the_same_voltage_and_verdict(self):
        import mcp_server

        for template in ("smart_pocket_gadget", "pwm_motor_controller"):
            with self.subTest(template):
                made = pcb_gen.generate_pcb(self.project, template=template, enclosure=False)
                saved = circuit.board_result(self.project)
                expected = saved["params"], saved["verdict"], made["order"]
                self.assertEqual(expected[0]["supplyV"], 3.3 if template == "smart_pocket_gadget" else 5.0)
                self.assertEqual((expected[1], made["order"]["state"]), ("pass", "ready"))
                self.assertEqual(made["circuitSim"]["verdict"], "pass")
                cli = json.loads(subprocess.check_output(
                    [sys.executable, str(SCRIPTS / "cli.py"), "circuit", "from-pcb", str(self.project)], text=True))
                code, http = Tools(self.project, Live(self.project)).run("/circuit/from-pcb", {})
                self.assertEqual(code, 200)
                answer = mcp_server._dispatch("open3dbuilds_circuit_from_pcb", {"project": str(self.project)})
                mcp = json.loads(answer["content"][0]["text"])
                for name, res in (("cli", cli), ("http", http), ("mcp", mcp)):
                    with self.subTest(name):
                        self.assertEqual((res["params"], res["verdict"], res["order"]), expected)
        schema = next(t for t in mcp_server.TOOLS if t["name"] == "open3dbuilds_circuit_from_pcb")["inputSchema"]
        self.assertNotIn("default", schema["properties"]["supply_v"])

    def test_board_and_circuit_routes_carry_the_order(self):
        self.failing_board()
        tools = Tools(self.project, Live(self.project))
        self.assertEqual(tools.run("/circuit/from-pcb", {})[1]["order"]["state"], "circuit_failed")
        for path in ("/circuit/status", "/pcb/status", "/easyeda/status"):
            self.assertEqual(tools.report(path)[1]["order"], self.order(), path)
        self.assertEqual(tools.run("/circuit/simulate", {})[1]["order"]["state"], "circuit_failed")
        code, refused = tools.run("/circuit/netlist", {})
        self.assertEqual((code, refused["order"]["state"]), (400, "circuit_failed"))

    def test_named_rail_overvoltage_uses_simulated_voltage(self):
        for label, supply, warn in (("5V", 6, False), ("5V", 12, True), ("VBUS", 12, False),
                                    ("3V3", 5, True), ("3.3V", 5, True), ("1V8", 3, True),
                                    ("12V", 15, True), ("24V", 20, False)):
            with self.subTest(label=label, supply=supply):
                self.bare_board([
                    ("J_PWR", "pinheader", dict(pinCount=2, lcsc="C124375", pinLabels=[label, "GND"])),
                    ("R1", "resistor", dict(value="10k", lcsc="C25804")),
                ], [("J_PWR.pin1", "R1.pin1"), ("J_PWR.pin2", "R1.pin2")])
                result = circuit.simulate_pcb_power_tree(self.project, supply_v=supply)
                over = [c for c in result["checks"] if c["id"] == "rail_overvoltage"]
                self.assertEqual(len(over), int(warn), result["checks"])
                if warn:
                    self.assertEqual(over[0]["status"], "warn")
                    self.assertIn(label, over[0]["label"])
                    self.assertIn("exceeds nominal", over[0]["label"])
                    self.assertNotEqual(result["verdict"], "pass")

    def test_short_pin_lists_merge_without_hiding_independent_shorts(self):
        full = {"U1.4": "GND", "J_PWR.1": "5V", "J_PWR.2": "GND"}
        partial = {"J_PWR.1": "5V", "J_PWR.2": "GND"}
        separate = {"J2.1": "5V", "J2.2": "GND"}
        self.assertCountEqual(circuit._merge_rail_shorts([full, partial, separate]), [full, separate])
        self.assertEqual(pcb_gen._rail_short_text(partial), "Power rail short: J_PWR.1 (5V), J_PWR.2 (GND)")

    def test_rail_short_is_reported_once_and_keeps_its_words(self):
        spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["sensor_breakout"])
        spec["components"][0]["pinLabels"][:2] = ["5V", "GND"]
        spec["traces"].append({"from": ".J_I2C > .pin1", "to": ".J_I2C > .pin2"})
        made = self.board(spec)
        text = "Power rail short: J_I2C.1 (5V), J_I2C.2 (GND)"
        self.assertIn(text, made["preflightIssues"])
        report = json.loads((self.project / "pcb_mfg/preflight.json").read_text())
        self.assertEqual(report["railShorts"], [{"J_I2C.1": "5V", "J_I2C.2": "GND"}])
        checks = circuit.simulate_pcb_power_tree(self.project)["checks"]
        self.assertEqual([c["label"] for c in checks if "Power rail short" in c["label"]],
                         [f"SHORT CIRCUIT — do not power this board. {text}"])

    def test_pcb_short_fails_without_simulating(self):
        spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["sensor_breakout"])
        spec["components"][0]["pinLabels"][:2] = ["VCC_5V", "GROUND"]
        spec["traces"].append({"from": ".J_I2C > .pin1", "to": ".J_I2C > .pin2"})
        made = pcb_gen.generate_pcb(self.project, spec=spec, enclosure=False)
        self.assertFalse(made["packReady"])
        self.assertEqual(made["circuitSim"]["verdict"], "fail")
        res = circuit.simulate_pcb_power_tree(self.project)
        self.assertEqual(res["verdict"], "fail")
        self.assertEqual(res["checks"][0]["id"], "power_short")
        self.assertIn("SHORT CIRCUIT", res["checks"][0]["label"])
        self.assertEqual(res["waveforms"], {})
        self.assertIn("SHORT CIRCUIT", (self.project / "inputs" / "circuit.cir").read_text())
        self.assert_replay("pcb_wave.dat")

    def test_pcb_short_added_to_board_spec_is_found(self):
        self.board(template="sensor_breakout")
        path = self.project / "pcb_mfg" / "board_spec.json"
        spec = json.loads(path.read_text())
        spec["traces"].append({"from": ".C1 > .pin1", "to": ".C1 > .pin2"})
        path.write_text(json.dumps(spec))
        self.assertEqual(circuit.simulate_pcb_power_tree(self.project)["verdict"], "fail")

    def test_pcb_wiring_hazards_fail(self):
        header = ("J1", "pinheader", {"pinCount": 2, "pinLabels": ["5V", "GND"]})
        cases = {
            "zero ohm link": ([header, ("R1", "resistor", {"value": "0"})],
                              [("J1.pin1", "R1.pin1"), ("R1.pin2", "J1.pin2")], "power_short"),
            "bare LED": ([header, ("LED1", "led", {})],
                         [("J1.pin1", "LED1.anode"), ("LED1.cathode", "J1.pin2")], "power_short"),
            "forward diode": ([header, ("D1", "diode", {})],
                              [("J1.pin1", "D1.anode"), ("D1.cathode", "J1.pin2")], "power_short"),
            "switch across rail": (
                [header, ("Q1", "mosfet", {}), ("J2", "pinheader", {"pinCount": 1, "pinLabels": ["PWM"]})],
                [("J1.pin1", "Q1.drain"), ("J1.pin2", "Q1.source"), ("J2.pin1", "Q1.gate")], "power_short"),
            "hot resistor": ([header, ("R1", "resistor", {"value": "33"})],
                             [("J1.pin1", "R1.pin1"), ("R1.pin2", "J1.pin2")], "resistor_power"),
        }
        for label, (parts, traces, check) in cases.items():
            with self.subTest(label):
                self.bare_board(parts, traces)
                res = circuit.simulate_pcb_power_tree(self.project)
                self.assertEqual(res["verdict"], "fail")
                self.assertIn(check, [c["id"] for c in res["checks"]])

    def test_pcb_switched_motor_needs_a_flyback_diode(self):
        spec = copy.deepcopy(pcb_gen.BOARD_TEMPLATES["pwm_motor_controller"])
        spec["components"] = [c for c in spec["components"] if c["name"] != "D1"]
        spec["traces"] = [t for t in spec["traces"] if "D1" not in t["from"] + t["to"]]
        self.board(spec)
        res = circuit.simulate_pcb_power_tree(self.project)
        self.assertEqual(res["verdict"], "fail")
        self.assertIn("flyback_missing", [c["id"] for c in res["checks"]])

    def test_pcb_unverified_wiring_never_passes(self):
        parts = [("U1", "AMS1117-3.3"), ("U2", "ESP32-C3"), ("LED1", "LED"), ("Q1", "AO3400A"), ("C1", "10uF")]
        for components in ((), parts):
            with self.subTest(parts=len(components)):
                self.imported_board(components)
                res = circuit.simulate_pcb_power_tree(self.project, load_duty=50)
                self.assertEqual(res["verdict"], "warn", res["checks"])
                self.assertEqual(res["detected"]["wiring"], "unverified")
                self.assertIn("wiring_unverified", [c["id"] for c in res["checks"]])
                m = res["metrics"]
                self.assertGreaterEqual(m["inputPowerMw"] + 0.1, m["loadPowerMw"] + m["ldoLossMw"])
                self.assert_replay("pcb_wave.dat")
        self.assertTrue(res["detected"]["ldo"])
        self.assertGreater(res["metrics"]["ldoLossMw"], 50)
        self.assertAlmostEqual(res["metrics"]["v3v3AvgV"], 3.3, delta=0.05)

    def test_pcb_stale_netlist_is_not_applied_to_another_board(self):
        self.board(template="sensor_breakout")
        self.imported_board([("R9", "1k")])
        res = circuit.simulate_pcb_power_tree(self.project)
        self.assertEqual(res["detected"]["wiring"], "unverified")

    def test_non_finite_and_out_of_range_inputs_are_rejected(self):
        for kwargs in ({"load_torque_mnm": float("nan")}, {"load_torque_mnm": -1}, {"pwm_duty": float("nan")},
                       {"pwm_duty": 101}, {"pwm_duty": -1}, {"supply_v": float("inf")}, {"supply_v": 0},
                       {"pwm_freq_hz": float("nan")}, {"current_limit_ma": float("nan")},
                       {"duration_ms": float("inf")}):
            with self.subTest(**kwargs), self.assertRaises(ValueError):
                circuit.simulate_motor_driver(self.project, **kwargs)
        self.imported_board()
        for kwargs in ({"supply_v": 0}, {"supply_v": -5}, {"supply_v": 2.4}, {"supply_v": 100},
                       {"supply_v": float("nan")}, {"load_duty": float("nan")}, {"load_duty": 101}):
            with self.subTest(**kwargs), self.assertRaises(ValueError):
                circuit.simulate_pcb_power_tree(self.project, **kwargs)
        self.assertFalse((self.project / "circuit_sim.json").exists())

    def test_saved_result_is_always_strict_json(self):
        with self.assertRaises(ValueError):
            circuit._save_result(self.project, {"x": float("nan")})
        (self.project / "circuit_sim.json").write_text('{"x": NaN}')
        self.assertIsNone(circuit.load_result(self.project))

    def test_motor_and_mosfet_over_voltage_fail(self):
        for preset, volts, expected in (("n20_6v", 36, {"motor_overvoltage", "fet_vds"}),
                                        ("n20_6v", 24, {"motor_overvoltage"}),
                                        ("ga370_12v", 24, {"motor_overvoltage"}),
                                        ("n20_6v", 9, set())):
            with self.subTest(preset=preset, volts=volts):
                res = circuit.simulate_motor_driver(self.project, preset=preset, supply_v=volts, pwm_duty=100,
                                                    current_limit_ma=5000)
                failed = {c["id"] for c in res["checks"] if c["status"] == "fail"}
                self.assertEqual(failed & {"motor_overvoltage", "fet_vds"}, expected)
                if expected:
                    self.assertEqual(res["verdict"], "fail")

    def test_custom_netlist_metrics_use_every_solver_point(self):
        spike = """* short pulse
V1 a 0 PULSE(0 48 3.0011m 10n 10n 8u 100m)
R1 a 0 1k
.tran 2u 20m
.end
"""
        res = circuit.simulate_custom_netlist(self.project, spike, probes=["v(a)"])
        self.assertAlmostEqual(res["metrics"]["v(a)_peak"], 48, delta=0.1)
        self.assertEqual(res["metrics"]["v(a)_min"], 0)
        pwm = """* 25 percent duty
V1 a 0 PULSE(0 10 0 10n 10n 249.99u 1m)
R1 a 0 1k
.tran 20u 10m
.end
"""
        res = circuit.simulate_custom_netlist(self.project, pwm, probes=["v(a)"])
        self.assertAlmostEqual(res["metrics"]["v(a)_avg"], 2.5, delta=0.02)
        self.assertLessEqual(len(res["waveforms"]["tMs"]), circuit.MAX_POINTS)

    def test_status_reports_ngspice(self):
        st = circuit.status(self.project)
        self.assertTrue(st["ok"])
        self.assertTrue(st["available"])
        self.assertIn("ngspice", st["engine"].lower())
        self.assertGreaterEqual(len(st["presets"]), 3)

    def test_motor_driver_pass_and_coupled_rpm(self):
        res = circuit.simulate_motor_driver(
            self.project, preset="n20_6v", supply_v=6.0, pwm_duty=75.0, load_torque_mnm=18.0
        )
        self.assertTrue(res["ok"])
        self.assertEqual(res["verdict"], "pass")
        self.assertGreater(res["metrics"]["steadyRpm"], 40.0)
        metrics = res["metrics"]
        self.assertTrue(150 <= metrics["avgCurrentMa"] <= 250)
        self.assertAlmostEqual(metrics["outputTorqueMnm"], 18.0, delta=0.05)
        self.assertFalse(metrics["stalled"])
        self.assertLess(metrics["steadyRpm"], 80)
        # Winding current must continue through the diode after gate turn-off.
        waves = res["waveforms"]
        self.assertTrue(any(i > 50 and gate < 0.1 for i, gate in zip(waves["iMotorMa"], waves["vGate"])))
        self.assertLess(metrics["driverPowerMw"], 10)
        self.assertGreater(len(res["waveforms"]["tMs"]), 40)
        self.assertTrue((self.project / "circuit_sim.json").is_file())
        self.assert_replay("wave.dat")

    def test_high_load_stalls_without_current_trip(self):
        res = circuit.simulate_motor_driver(self.project, load_torque_mnm=120.0)
        self.assertEqual(res["verdict"], "fail")
        self.assertFalse(res["metrics"]["overcurrent"])
        self.assertTrue(res["metrics"]["stalled"])
        self.assertEqual(res["metrics"]["steadyRpm"], 0.0)
        self.assertLess(res["metrics"]["outputTorqueMnm"], 120.0 * 0.98)
        self.assertTrue(any(c["id"] == "motor_stall" and "required load" in c["label"] for c in res["checks"]))

    def test_missing_flyback_diode_fails_with_kickback(self):
        res = circuit.simulate_motor_driver(
            self.project, preset="dc130_5v", supply_v=5.0, pwm_duty=80.0, flyback_diode=False
        )
        self.assertEqual(res["verdict"], "fail")
        self.assertGreater(res["metrics"]["peakDrainV"], 30.0)
        self.assertTrue(any(c["id"] == "flyback_spike" for c in res["checks"]))

    def test_overcurrent_trips_and_stops_motor(self):
        res = circuit.simulate_motor_driver(
            self.project, preset="dc130_5v", supply_v=5.0, pwm_duty=90.0, current_limit_ma=60.0
        )
        self.assertEqual(res["verdict"], "fail")
        self.assertTrue(res["metrics"]["overcurrent"])
        self.assertTrue(res["metrics"]["stalled"])
        self.assertEqual(res["metrics"]["steadyRpm"], 0.0)

    def test_gadget_normal_rail_and_button(self):
        res = circuit.simulate_gadget_electrical(self.project)
        self.assertEqual(res["engine"], circuit.ngspice_version())
        self.assertEqual(res["verdict"], "pass")
        self.assertFalse(res["brownout"])
        m = res["metrics"]
        self.assertGreater(m["gpioBtnV"], 2.9)
        self.assertAlmostEqual(m["v3v3MinV"], 3.235, delta=0.005)
        self.assertAlmostEqual(m["ledCurrentMa"], (m["v3v3AvgV"] - 2.1) / 330 * 1000, delta=0.01)
        self.assertAlmostEqual(m["totalCurrentMa"], 45 + 96 + m["ledCurrentMa"], delta=0.01)
        self.assertAlmostEqual(m["ldoPowerMw"], (m["vBusV"] - m["v3v3AvgV"]) * m["totalCurrentMa"], delta=0.1)
        self.assertAlmostEqual(m["estBatteryHours"], 1000 / m["totalCurrentMa"], delta=0.01)
        self.assertIsNone(circuit.load_result(self.project))
        self.assertEqual(json.loads((self.project / "firmware_circuit.json").read_text()), res)
        pressed = circuit.simulate_gadget_electrical(self.project, btn_pressed=True, led_on=False)
        self.assertEqual(pressed["verdict"], "pass")
        self.assertLess(pressed["metrics"]["gpioBtnV"], 0.4)
        self.assertEqual(pressed["metrics"]["ledCurrentMa"], 0)

    def test_gadget_wifi_pulse_and_brownout(self):
        normal = circuit.simulate_gadget_electrical(self.project, wifi_tx=True)
        waves = normal["waveforms"]
        self.assertGreater(max(waves["iTotalMa"]) - min(waves["iTotalMa"]), 210)
        self.assertEqual(normal["verdict"], "pass")
        self.assertGreater(len(waves["tMs"]), 40)
        for channel in normal["channels"]:
            self.assertEqual(len(waves[channel["key"]]), len(waves["tMs"]))
        res = circuit.simulate_gadget_electrical(
            self.project, wifi_tx=True, backlight_pct=100, speaker_pct=100, motor_duty_pct=80
        )
        self.assertTrue(res["brownout"])
        self.assertEqual(res["verdict"], "fail")
        self.assertLess(res["metrics"]["v3v3MinV"], 3.0)
        self.assertAlmostEqual(res["metrics"]["totalCurrentMa"], 500, delta=0.5)
        self.assertIsNone(res["metrics"]["estBatteryHours"])

    def test_gadget_ldo_limits_and_dropout(self):
        for kwargs in ({"ldo_imax_ma": 100}, {"ldo_r_out_ohm": 3}, {"supply_v": 3.1}):
            with self.subTest(**kwargs):
                res = circuit.simulate_gadget_electrical(self.project, **kwargs)
                self.assertTrue(res["brownout"])
                self.assertEqual(res["verdict"], "fail")

    def test_gadget_led_checks(self):
        for resistance, issue, verdict in [(33, "led_overcurrent", "fail"), (3300, "led_dim", "warn")]:
            with self.subTest(resistance=resistance):
                res = circuit.simulate_gadget_electrical(self.project, led_r_ohm=resistance)
                self.assertEqual(res["verdict"], verdict)
                self.assertIn(issue, [check["id"] for check in res["checks"]])
        with self.assertRaises(ValueError):
            circuit.simulate_gadget_electrical(self.project, led_r_ohm=0)

    def test_custom_rc_netlist(self):
        rc = """* RC step response
Vin in 0 PULSE(0 5 0 1u 1u 5m 10m)
R1 in out 1k
C1 out 0 1u
.tran 50u 8m
.end
"""
        res = circuit.simulate_custom_netlist(self.project, rc, probes=["v(in)", "v(out)"])
        self.assertTrue(res["ok"])
        self.assertEqual(len(res["channels"]), 2)
        self.assertGreater(max(res["waveforms"]["ch1"]), 4.5)
        self.assertLess(res["waveforms"]["ch1"][-1], 0.5)
        self.assert_replay("custom.dat")

    def test_cli_and_studio_tools_routes(self):
        cli = SCRIPTS / "cli.py"
        out = subprocess.check_output([sys.executable, str(cli), "circuit", "status"], text=True)
        data = json.loads(out)
        self.assertTrue(data["available"])

        tools = Tools(self.project, Live(self.project))
        code, reply = tools.run("/circuit/simulate", {"preset": "n20_6v", "supplyV": 6.0, "pwmDuty": 80})
        self.assertEqual(code, 200)
        self.assertTrue(reply["ok"])
        self.assertGreater(reply["metrics"]["steadyRpm"], 50.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
