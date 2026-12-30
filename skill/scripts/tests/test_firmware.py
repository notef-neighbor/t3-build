"""Tests for the firmware test bench: real clang builds, touch, keys, brownout and failures."""

from __future__ import annotations

import base64
import json
import struct
import subprocess
import sys
import tempfile
import threading
import unittest
import zlib
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

from open3dbuilds import firmware  # noqa: E402

W, H = firmware.SCREEN_W, firmware.SCREEN_H
LEFT, RIGHT = 12, 227  # ends of the sliders on the CONTROL page
BACKLIGHT_Y, MOTOR_Y = 47, 81


def pixels(state):
    """Decode the PNG independently of the encoder: rows of (r, g, b)."""
    data = base64.b64decode(state["screenPng"].removeprefix("data:image/png;base64,"))
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    at, packed, size = 8, b"", None
    while at < len(data):
        length, kind = struct.unpack(">I4s", data[at : at + 8])
        body = data[at + 8 : at + 8 + length]
        assert struct.unpack(">I", data[at + 8 + length : at + 12 + length])[0] == zlib.crc32(kind + body)
        if kind == b"IHDR":
            size = struct.unpack(">IIBBBBB", body)
        packed += body if kind == b"IDAT" else b""
        at += 12 + length
    assert size == (W, H, 8, 2, 0, 0, 0)
    raw, stride = zlib.decompress(packed), W * 3 + 1
    assert len(raw) == stride * H and not any(raw[::stride])
    return [[tuple(raw[y * stride + 1 + x * 3 :][:3]) for x in range(W)] for y in range(H)]


def changed(a, b):
    return sum(p != q for r, s in zip(pixels(a), pixels(b)) for p, q in zip(r, s))


def red(state):
    return sum(r > 150 and g < 60 and b < 60 for row in pixels(state) for r, g, b in row)


class FirmwareTest(unittest.TestCase):
    def setUp(self):
        if not firmware.find_compiler():
            self.skipTest("No C compiler")
        self.tmp = tempfile.TemporaryDirectory(prefix="o3d_firmware_")
        self.addCleanup(self.tmp.cleanup)
        self.project = Path(self.tmp.name).resolve() / "proj"
        self.project.mkdir()
        self.addCleanup(firmware.close, self.project)

    def assert_portable(self, text):
        for path in ("/Users/", str(self.project), str(firmware.ASSETS), str(self.tmp.name)):
            self.assertNotIn(path, text)
        self.assertNotRegex(text, r"\.o\b")

    def step(self, **kwargs):
        state = firmware.step(self.project, **kwargs)
        self.assertTrue(state["ok"], state)
        return state

    def tap(self, x, y):
        down = self.step(touch={"x": x, "y": y, "down": 1})
        self.step(touch={"x": x, "y": y, "down": 0})
        return down

    def press(self, key):
        down = self.step(buttons={key: 1})
        self.step()
        return down

    def flash(self, code=None):
        result = firmware.flash(self.project, code=code)
        self.assertTrue(result["ok"], result.get("diagnostics"))
        return result


class StarterTest(FirmwareTest):
    def setUp(self):
        super().setUp()
        self.boot = self.flash()

    def test_firmware_rail_check_preserves_pcb_spice_result(self):
        from open3dbuilds import circuit, pcb_gen
        from open3dbuilds.studio_tools import Tools

        if not circuit.find_ngspice():
            self.skipTest("ngspice is not installed")
        pcb_gen.generate_pcb(self.project, template="sensor_breakout", enclosure=False, simulate=False)
        pcb = circuit.simulate_pcb_power_tree(self.project)
        self.assertEqual(pcb["kind"], "pcb_power")
        paths = [self.project / name for name in ("circuit_sim.json", "inputs/circuit.cir")]
        original = [p.read_bytes() for p in paths]
        studio = Tools(self.project, None)
        flash = studio.firmware_flash({"language": "c"})
        self.assertEqual(flash["electrical"]["kind"], "gadget_electrical")
        step = studio.firmware_step({"buttons": {"btn_b": 1}, "checkElectrical": True})
        self.assertEqual(step["electrical"]["kind"], "gadget_electrical")
        self.assertEqual(json.loads((self.project / "firmware_circuit.json").read_text()), step["electrical"])
        self.assertEqual([p.read_bytes() for p in paths], original)
        self.assertEqual(circuit.status(self.project)["lastSim"], pcb)

    def test_starter_compiles_without_warnings_and_boots(self):
        self.assertTrue(self.boot["compiled"])
        self.assertEqual(self.boot["warnings"], "")
        self.assertTrue(Path(self.boot["binary"]).is_file())
        self.assertEqual((self.project / "inputs" / "firmware.c").read_text(), firmware.STARTER.read_text())
        state = self.boot["state"]
        self.assertEqual(state["screenPngDataUrl"], state["screenPng"])
        self.assertEqual((state["screenW"], state["screenH"]), (240, 160))
        self.assertEqual((state["bootCount"], state["brownoutReset"]), (1, False))
        self.assertGreater(len({p for row in pixels(state) for p in row}), 6)
        self.assertTrue(any("ready" in line for line in state["serial"]))
        status = firmware.status(self.project)
        self.assertTrue(status["available"] and status["compiled"])
        self.assertEqual(status["source"], "inputs/firmware.c")
        self.assert_portable(status["source"])
        self.assertEqual(status["lastState"]["bootCount"], 1)

    def test_sliders_follow_the_finger(self):
        before = self.step()
        dim = self.step(touch={"x": LEFT, "y": BACKLIGHT_Y, "down": 1})
        self.assertEqual(dim["gpio"]["backlightPct"], 10)
        self.assertGreater(changed(before, dim), 1000)
        # The finger leaves the bar without letting go: the slider stays with it.
        self.assertEqual(self.step(touch={"x": 239, "y": 150, "down": 1})["gpio"]["backlightPct"], 100)
        self.step(touch={"x": 239, "y": 150, "down": 0})

        before = self.step()
        full = self.step(touch={"x": RIGHT, "y": MOTOR_Y, "down": 1})
        self.assertEqual((full["gpio"]["motorPwmPct"], full["gpio"]["backlightPct"]), (100, 100))
        self.assertGreater(changed(before, full), 1000)
        half = self.step(touch={"x": (LEFT + RIGHT) // 2, "y": MOTOR_Y, "down": 1})
        self.assertAlmostEqual(half["gpio"]["motorPwmPct"], 50, delta=1)
        self.step(touch={"x": 0, "y": 0, "down": 0})
        self.assertEqual(self.step(encoder_delta=-2)["gpio"]["motorPwmPct"], half["gpio"]["motorPwmPct"] - 10)

    def test_led_and_beep_buttons_on_the_screen(self):
        self.assertTrue(any(self.boot["state"]["gpio"]["led"]))
        self.assertEqual(self.tap(60, 109)["gpio"]["led"], [0, 0, 0])
        self.assertTrue(any(self.tap(60, 109)["gpio"]["led"]))
        beep = self.tap(176, 109)["gpio"]
        self.assertGreater(beep["speakerHz"], 200)
        self.assertGreater(beep["speakerPct"], 0)
        for _ in range(5):
            quiet = self.step()["gpio"]
        self.assertEqual((quiet["speakerHz"], quiet["speakerPct"]), (0, 0))

    def test_keys_and_tabs_change_the_page(self):
        screens = [self.step()]
        for _ in range(2):
            down = self.press("btn_b")
            self.assertEqual((down["gpio"]["btn_b"], down["gpio"]["btn_a"]), (0, 1))
            screens.append(self.step())
        for a, b in ((0, 1), (1, 2), (0, 2)):
            self.assertGreater(changed(screens[a], screens[b]), 2000)
        self.press("btn_a")
        self.assertLess(changed(screens[1], self.step()), 400)  # only the key counters differ
        self.tap(200, 10)
        self.tap(40, 10)
        self.assertEqual(changed(screens[0], self.step()), 0)

    def test_a_held_key_counts_once(self):
        first = self.step(buttons={"btn_b": 1})
        self.assertEqual(changed(first, self.step(buttons={"btn_b": 1})), 0)

    def test_crosshair_and_action_key_on_the_io_page(self):
        self.press("btn_b")
        screen = pixels(self.step(touch={"x": 150, "y": 100, "down": 1}))
        self.assertEqual(screen[100][60], screen[140][150])
        self.assertNotEqual(screen[101][60], screen[100][60])
        colors, tones = set(), set()
        for i in range(10):
            gpio = self.step(buttons={"btn_action": int(i == 0)})["gpio"]
            colors.add(tuple(gpio["led"]))
            tones.add(gpio["speakerHz"])
        self.assertLessEqual({(0, 216, 255), (255, 160, 0)}, colors)
        self.assertGreaterEqual(len(tones - {0}), 2)

    def test_power_page_switches_the_loads(self):
        self.tap(200, 10)
        for x, y in ((60, 40), (170, 40), (60, 68), (170, 68)):
            self.tap(x, y)
        gpio = self.step()["gpio"]
        self.assertTrue(gpio["wifiTx"])
        self.assertEqual((gpio["speakerPct"], gpio["backlightPct"], gpio["motorPwmPct"]), (100, 100, 80))

    def test_brownout_resets_the_chip(self):
        self.tap(200, 10)
        self.tap(60, 40)
        calm = self.step()
        self.assertTrue(calm["gpio"]["wifiTx"])
        self.assertLess(red(calm), 200)

        alert = self.step(brownout=True, v3v3=2.76, total_ma=512)
        self.assertTrue(alert["brownoutReset"])
        self.assertEqual((alert["bootCount"], alert["resetReason"]), (2, "brownout"))
        self.assertGreater(red(alert), W * H // 2)
        self.assertFalse(alert["gpio"]["wifiTx"])
        self.assertLess(alert["uptimeMs"], 100)
        # Still too low: the chip waits in reset and does not start again and again.
        self.assertEqual(self.step(brownout=True, v3v3=2.76)["bootCount"], 2)

        waited = 120
        while (state := self.step())["brownoutReset"]:
            waited += 60
            self.assertLess(waited, 2000)
        self.assertGreaterEqual(waited, 1400)
        self.assertEqual(state["bootCount"], 2)
        self.assertFalse(state["gpio"]["wifiTx"])
        self.assertEqual(self.step(brownout=True)["bootCount"], 3)

    def test_reset_clears_the_memory_of_the_firmware(self):
        self.step(touch={"x": RIGHT, "y": MOTOR_Y, "down": 1})
        state = self.step(reset=True)
        self.assertEqual((state["bootCount"], state["resetReason"]), (2, "reset"))
        self.assertFalse(state["brownoutReset"])
        self.assertEqual(state["gpio"]["motorPwmPct"], 0)

    def test_same_input_gives_the_same_picture(self):
        def run():
            self.flash()
            for i in range(20):
                state = self.step(touch={"x": 10 * i, "y": MOTOR_Y, "down": 1}, v3v3=3.2)
            return state

        self.assertEqual(run(), run())


class CodeTest(FirmwareTest):
    def test_syntax_error_brings_the_words_of_clang(self):
        self.flash()
        result = firmware.flash(self.project, code="void setup(void) {}\nvoid loop(void) { int x = ; }\n")
        self.assertFalse(result["ok"])
        self.assertEqual(result["error"], "Compile failed")
        self.assertRegex(result["diagnostics"], r"firmware\.c:2:\d+: error: expected expression")
        self.assertFalse(firmware.status(self.project)["compiled"])
        self.assertEqual(self.step()["bootCount"], 1)  # the last good program is still on the chip

    def test_portable_status_before_flash(self):
        self.assertEqual(firmware.status()["source"], "starter_gadget.c")
        status = firmware.status(self.project)
        self.assertEqual(status["source"], "starter")
        for compiler in status["compilers"].values():
            if compiler:
                self.assertEqual(Path(compiler).name, compiler)

    def test_c_diagnostics_hide_hal_and_temporary_paths(self):
        linker = "/usr/bin/ld: /tmp/ccABC123.o: undefined reference to 'loop'"
        self.assertEqual(firmware._diagnostic(linker, self.project),
                         "ld: object file: undefined reference to 'loop'")
        bad = firmware.flash(self.project, code="void setup(int x) {}")
        self.assertFalse(bad["ok"])
        self.assertIn("t3_hal.h:", bad["diagnostics"])
        self.assert_portable(bad["diagnostics"])
        for callback in ("setup", "loop"):
            with self.subTest(callback=callback):
                missing = firmware.flash(self.project, code=f"void {callback}(void) {{}}")
                self.assertFalse(missing["ok"])
                self.assert_portable(missing["diagnostics"])
                self.assertIn("void setup(void)", missing["diagnostics"])
                self.assertIn("void loop(void)", missing["diagnostics"])

    def test_warnings_are_reported(self):
        result = self.flash("void setup(void) { int unused; }\nvoid loop(void) {}\n")
        self.assertIn("unused variable", result["warnings"])

    def test_arduino_sketch_with_serial(self):
        result = self.flash(
            "int n = 0;\nvoid setup() { Serial.begin(115200); pinMode(PIN_LED_R, OUTPUT); }\n"
            'void loop() { digitalWrite(PIN_LED_R, HIGH); Serial.print("n="); Serial.println(++n); }\n'
        )
        self.assertIn("n=1", result["state"]["serial"])
        state = self.step()
        self.assertEqual(state["serial"], ["n=2"])
        self.assertEqual(state["gpio"]["led"], [255, 0, 0])

    def test_printf_and_puts_cannot_break_the_protocol(self):
        result = self.flash(
            'void setup(void) { printf("a \\"quoted\\" %d\\n", 7); puts("b"); fprintf(stdout, "c\\n"); }\n'
            "void loop(void) {}\n"
        )
        self.assertEqual(result["state"]["serial"][-2:], ['a "quoted" 7', "b"])
        self.assertTrue(self.step()["ok"])

    def test_crash_and_endless_loop_end_in_an_error(self):
        self.flash("void setup(void) {}\nvoid loop(void) { if (t3_millis() > 90) abort(); }\n")
        self.step()
        result = firmware.step(self.project)
        self.assertFalse(result["ok"])
        self.assertIn("crashed", result["error"])
        self.assertEqual(self.step()["bootCount"], 1)  # and it starts again

        limit = firmware.TICK_TIMEOUT_S
        self.addCleanup(setattr, firmware, "TICK_TIMEOUT_S", limit)
        firmware.TICK_TIMEOUT_S = 0.3
        self.flash("void setup(void) {}\nvoid loop(void) { while (t3_millis() > 50) delay(0); }\n")
        result = firmware.step(self.project)
        self.assertFalse(result["ok"])
        self.assertIn("endless loop", result["error"])

    def test_flashing_restarts_a_running_program(self):
        code = "void setup(void) {}\nvoid loop(void) { analogWrite(PIN_MOTOR_PWM, %d); }\n"
        self.flash(code % 255)
        self.assertEqual(self.step()["gpio"]["motorPwmPct"], 100)
        self.flash(code % 0)
        self.assertEqual(self.step()["gpio"]["motorPwmPct"], 0)
        self.assertTrue(self.flash(code % 0)["cached"])

    def test_step_without_firmware_and_bad_input(self):
        self.assertIn("Flash it first", firmware.step(self.project)["error"])
        self.assertFalse((self.project / "inputs").exists())
        with self.assertRaises(ValueError):
            firmware.step(self.project, buttons={"btn_x": 1})
        with self.assertRaises(ValueError):
            firmware.step(self.project, v3v3=float("nan"))

    def test_links_out_of_the_project_are_refused(self):
        outside = Path(self.tmp.name) / "outside"
        outside.mkdir()
        (self.project / "inputs").symlink_to(outside)
        with self.assertRaises(ValueError):
            firmware.flash(self.project)
        self.assertEqual(list(outside.iterdir()), [])

    def test_threads_share_one_program(self):
        self.flash('static int n;\nvoid setup(void) {}\nvoid loop(void) { printf("%d\\n", ++n); }\n')
        seen, errors = [], []

        def work():
            try:
                for _ in range(25):
                    seen.extend(int(line) for line in self.step()["serial"])
            except Exception as exc:  # noqa: BLE001  A thread would swallow it.
                errors.append(exc)

        threads = [threading.Thread(target=work) for _ in range(4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        self.assertEqual(errors, [])
        self.assertEqual(sorted(seen), list(range(2, 102)))

    def test_close_ends_the_process(self):
        self.flash()
        process = firmware._runners[str(self.project)].process
        self.assertIsNone(process.poll())
        firmware.close(self.project)
        self.assertIsNotNone(process.poll())


class CommandTest(FirmwareTest):
    def cli(self, *args, code=0):
        run = subprocess.run(
            [sys.executable, str(SCRIPTS / "cli.py"), "firmware", *map(str, args)], capture_output=True, text=True
        )
        self.assertEqual(run.returncode, code, run.stderr)
        return json.loads(run.stdout)

    def test_commands(self):
        self.assertTrue(self.cli("status")["available"])
        self.assertTrue(self.cli("flash", self.project)["compiled"])
        self.assertTrue(self.cli("status", self.project)["compiled"])
        self.assertEqual(self.cli("step", self.project, "--btn", "btn_b")["gpio"]["btn_b"], 0)
        shot = self.project / "screen.png"
        out = self.cli("step", self.project, "--touch", LEFT, BACKLIGHT_Y, "--png", shot)
        self.assertEqual(out["gpio"]["backlightPct"], 10)
        self.assertTrue(shot.read_bytes().startswith(b"\x89PNG"))
        bad = self.project / "bad.ino"
        bad.write_text("void setup() {} void loop() { nope(); }\n")
        self.assertIn("nope", self.cli("flash", self.project, "--file", bad, code=1)["diagnostics"])
        if firmware.find_rust_compiler():
            res = self.cli("flash", self.project, "--lang", "rust")
            self.assertTrue(res["compiled"])
            self.assertEqual(res["language"], "rust")


class RustFirmwareTest(FirmwareTest):
    @unittest.skipUnless(firmware.find_rust_compiler(), "rustc is not installed")
    def test_rust_starter_touch_buttons_and_brownout(self):
        built = firmware.flash(self.project, language="rust")
        self.assertTrue(built["ok"], built)
        self.assertEqual(built["language"], "rust")
        self.assertTrue(built["state"]["screenPng"].startswith("data:image/png;base64,"))
        self.assertIn("T3 Pocket Controller Rust HIL ready", "\n".join(built["state"]["serial"]))

        # Touch motor slider right edge -> motorPwmPct near 100
        s1 = self.step(touch={"x": RIGHT, "y": MOTOR_Y, "down": 1})
        self.assertGreaterEqual(s1["gpio"]["motorPwmPct"], 95)
        self.step(touch={"x": RIGHT, "y": MOTOR_Y, "down": 0})

        # Press BTN_B -> IO TEST page, then BTN_ACT -> flash chirp
        self.step(buttons={"btn_b": 1})
        self.step(buttons={"btn_b": 0})
        s2 = self.step(buttons={"btn_action": 1})
        self.assertEqual(s2["gpio"]["btn_action"], 0)
        self.assertGreater(s2["gpio"]["speakerHz"], 0)

        # Brownout triggers real OS exec() process restart: bootCount 1 -> 2, loads shed
        b1 = self.step(brownout=True, v3v3=1.74, total_ma=460.0)
        self.assertTrue(b1["brownoutReset"])
        self.assertEqual(b1["bootCount"], 2)
        self.assertEqual(b1["resetReason"], "brownout")
        self.assertEqual(b1["gpio"]["motorPwmPct"], 0)

        # Recover after 1500 ms splash hold
        for _ in range(4):
            rec = self.step(dt_ms=500, brownout=False, v3v3=3.26, total_ma=90.0)
        self.assertFalse(rec["brownoutReset"])
        self.assertEqual(rec["bootCount"], 2)

    @unittest.skipUnless(firmware.find_rust_compiler(), "rustc is not installed")
    def test_rust_auto_main_and_compile_error(self):
        code = (
            "fn setup(hal: &mut Hal) { hal.pin_mode(PIN_LED_G, OUTPUT); }\n"
            "fn loop_tick(hal: &mut Hal) { hal.digital_write(PIN_LED_G, HIGH); hal.serial_println(\"rust-ok\"); }\n"
        )
        built = firmware.flash(self.project, code=code)
        self.assertTrue(built["ok"], built)
        self.assertEqual(built["language"], "rust")
        self.assertEqual(built["state"]["gpio"]["led"], [0, 255, 0])
        self.assertIn("rust-ok", built["state"]["serial"])
        source = firmware.status(self.project)["source"]
        self.assertEqual(source, "inputs/firmware.rs")
        self.assert_portable(source)

        bad = firmware.flash(self.project, code="fn main() { let x: i32 = \"nope\"; }\n", language="rust")
        self.assertFalse(bad["ok"])
        self.assertEqual(bad["error"], "Compile failed")
        self.assertIn("firmware.rs:1:", bad["diagnostics"])
        self.assert_portable(bad["diagnostics"])

    @unittest.skipUnless(firmware.find_rust_compiler(), "rustc is not installed")
    def test_rust_panic_keeps_location_without_project_path(self):
        bad = firmware.flash(self.project, code='fn main() { panic!("example panic"); }', language="rust")
        self.assertFalse(bad["ok"])
        for key in ("error", "diagnostics"):
            self.assertIn("firmware.rs:1:", bad[key])
            self.assertIn("example panic", bad[key])
            self.assert_portable(bad[key])

    @unittest.skipUnless(firmware.find_rust_compiler(), "rustc is not installed")
    def test_rust_diagnostics_distinguish_user_source_and_generated_entry(self):
        bad = firmware.flash(self.project, code='fn main() {\n  let n: i32 = "bad";\n}', language="rust")
        self.assertIn("firmware.rs:2:", bad["diagnostics"])
        for code in ("fn setup() {}\nfn loop_tick() {}", "fn setup(_: &mut Hal) {}"):
            with self.subTest(code=code):
                result = firmware.flash(self.project, code=code, language="rust")
                self.assertFalse(result["ok"])
                text = result["diagnostics"]
                self.assertIn("fn loop_tick(hal: &mut Hal)", text)
                self.assertNotIn("firmware.rs:7:", text)
                self.assertNotIn("fw_wrap_", text)
                self.assertNotIn(str(firmware.ASSETS), text)
                self.assertNotIn(str(self.project), text)


if __name__ == "__main__":
    unittest.main(verbosity=2)
