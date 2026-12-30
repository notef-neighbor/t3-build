"""Tests for real ngspice SPICE circuit simulation and MuJoCo mechatronics co-simulation."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

from open3dbuilds import circuit  # noqa: E402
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

    def test_pcb_power_conservation_and_replay(self):
        spec = {
            "schema": circuit.easyeda.SCHEMA,
            "source": {"kind": "kicad", "origin": [0, 0], "ySign": 1},
            "board": {"thickness": 1.6, "outline": {
                "start": [0, 0],
                "segments": [{"type": "line", "to": pt} for pt in [[20, 0], [20, 10], [0, 10]]],
            }},
        }
        (self.project / "pcb_spec.json").write_text(json.dumps(spec))
        for duty in (5, 65, 100):
            with self.subTest(duty=duty):
                res = circuit.simulate_pcb_power_tree(self.project, load_duty=duty)
                m = res["metrics"]
                self.assertEqual(res["measurement"]["steadyWindowMs"], [4.0, 10.0])
                self.assertGreater(m["startupPeakCurrentMa"], m["avgCurrentMa"])
                # Independent DC estimate for 26 ohm logic and a switched 45 ohm load.
                expected = m["v3v3AvgV"] / 26 + duty / 100 * m["vBusAvgV"] / 45.055
                self.assertAlmostEqual(m["avgCurrentMa"], 1000 * expected, delta=1)
                self.assertGreater(m["ldoLossMw"], 200)
                self.assertGreater(m["loadPowerMw"], 400)
                self.assertGreaterEqual(5 * m["avgCurrentMa"], m["loadPowerMw"] + 0.95 * m["ldoLossMw"])
                self.assertGreaterEqual(m["inputPowerMw"], m["loadPowerMw"] + m["ldoLossMw"])
        self.assert_replay("pcb_wave.dat")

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
        self.assertEqual(circuit.load_result(self.project), res)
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
