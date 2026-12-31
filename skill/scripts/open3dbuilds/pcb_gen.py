"""Compile JSON boards with the offline t3-pcb engine, check the pack, and import into CAD."""

from __future__ import annotations

from collections import Counter, defaultdict
from decimal import Decimal
import csv
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
import time
import zipfile
from pathlib import Path

from . import circuit as circuit_mod
from . import easyeda

SOURCE = Path(__file__).resolve().parents[1] / "t3_pcb"
EXE = "t3-pcb.exe" if os.name == "nt" else "t3-pcb"
LOCAL_BIN = Path.home() / ".local" / "bin" / EXE
CACHE_BIN = Path.home() / ".cache" / "open3dbuilds" / "t3-pcb" / EXE
VERSION = "t3-pcb 0.2.2 (pure-rust)"
ENGINE = "t3-pcb (rust)"


def _imu_servo_controller() -> dict:
    """12-channel routing example. Bus width is illustrative, not a motor current rating."""
    parts, traces = [], []

    def part(ref, kind, x, y, code, **attributes):
        parts.append(dict(name=ref, type=kind, pcbX=x, pcbY=y, lcsc=code, **attributes))

    def connect(*pins, width=None):
        for start, end in zip(pins, pins[1:]):
            edge = {"from": "." + start.replace(".", " > ."), "to": "." + end.replace(".", " > .")}
            if width is not None:
                edge["widthMm"] = width
            traces.append(edge)

    # NXP PCA9685, TSSOP28 pinout (section 6). LED12..15 are unused.
    outputs = [f"PWM{i}" for i in range(16)]
    part("U1", "tssop", 0, -3, "C2678753", value="PCA9685PW,118", pinCount=28, pitchMm=0.65,
         bodyWidthMm=4.4, bodyHeightMm=9.7, noConnect=[19, 20, 21, 22],
         pinLabels=["A0", "A1", "A2", "A3", "A4", *outputs[:8], "VSS", *outputs[8:],
                    "OE", "A5", "EXTCLK", "SCL", "SDA", "VDD"])
    # Bosch BST-BMI270-DS000-08 §§7.2.3, 8.3. Use the actual rectangular
    # land pattern (2.325 x 1.825 mm center spacing), not generic QFN lands.
    part("U2", "lga", -7, 9, "C2836813", value="BMI270", pinCount=14, pitchMm=0.5,
         sideCounts=[4, 3, 4, 3], bodyWidthMm=3.0, bodyHeightMm=2.5, rowSpacingMm=2.325,
         padWidthMm=0.475, padHeightMm=0.25, noConnect=[2, 3, 4, 9, 10, 11],
         pinLabels=["SDO", "ASDx", "ASCx", "INT1", "VDDIO", "GNDIO", "GND",
                    "VDD", "INT2", "OCSB", "OSDO", "CSB", "SCL", "SDA"])
    part("U3", "sot223", 18, -1, "C6186", value="AMS1117-3.3",
         pinLabels=["GND", "3V3", "5V", "TAB"])
    part("J_I2C", "pinheader", 3, 17, "C124378", pinCount=4, pinLabels=["3V3", "SDA", "SCL", "GND"])
    part("J_PWR", "pinheader", 18, -16.27, "C124375", pcbRotation=270, pinCount=2, pinLabels=["5V", "GND"])
    for ref, x, y, rotation in (("C_PWM", 3, 3.5, 0), ("C_IO", -7.5, 6.25, 0), ("C_IMU", -4, 8, 270)):
        part(ref, "capacitor", x, y, "C14663", footprint="0603", value="100nF", pcbRotation=rotation)
    for ref, x, y in (("C_IN", 21, -7), ("C_OUT", 17, 5.5)):
        part(ref, "capacitor", x, y, "C15850", footprint="0805", value="10uF")
    for ref, x in (("R_SDA", 1.75), ("R_SCL", 4.25)):
        part(ref, "resistor", x, 12, "C23162", footprint="0603", value="4.7k", pcbRotation=90)
    for i, (x, y) in enumerate(((-28, -18), (28, -18), (-28, 18), (28, 18)), 1):
        parts.append(dict(name=f"MH{i}", type="hole", diameter=3.2, pcbX=x, pcbY=y))

    # Motor supply bypasses the 3.3 V regulator. Keep both supply and return wide.
    previous = "J_PWR"
    for i in reversed(range(12)):
        ref = f"J_S{i+1}"
        part(ref, "pinheader", (i-7.5)*3, -15, "C5116482", pinCount=3, pcbRotation=270,
             pinLabels=[outputs[i], "5V", "GND"])
        connect(f"{previous}.5V", f"{ref}.5V", width=1.0)
        connect(f"{previous}.GND", f"{ref}.GND", width=1.0)
        connect(f"U1.{outputs[i]}", f"{ref}.pin1")
        previous = ref
    connect("J_PWR.5V", "C_IN.pin1", "U3.5V")
    connect("J_PWR.GND", "C_IN.pin2", "U3.GND", "C_OUT.pin2", "J_I2C.GND")
    connect("U3.3V3", "U3.TAB", "C_OUT.pin1", "C_PWM.pin1", "R_SCL.pin1", "R_SDA.pin1", "J_I2C.3V3")
    connect("C_PWM.pin2", "C_OUT.pin2")
    connect("J_I2C.SDA", "R_SDA.pin2", "U1.SDA")
    connect("J_I2C.SCL", "R_SCL.pin2", "U1.SCL")
    connect("R_SDA.pin2", "U2.SDA")
    connect("R_SCL.pin2", "U2.SCL")
    # Straps, logic power and local decoupling use narrow IC fanouts.
    connect("C_PWM.pin1", "U1.VDD", width=0.18)
    connect("C_PWM.pin2", "U1.EXTCLK", "U1.A5", "U1.OE", width=0.18)
    connect("U1.A4", "U1.A3", "U1.A2", "U1.A1", "U1.A0", "C_IO.pin2", width=0.18)
    connect("U1.VSS", "J_S8.GND", width=0.18)
    connect("C_IO.pin2", "C_IMU.pin2", "C_PWM.pin2")
    connect("C_IO.pin1", "C_IMU.pin1", "R_SDA.pin1")
    connect("U2.SDO", "C_IO.pin2", "U2.GNDIO", "U2.GND", "C_IMU.pin2", width=0.15)
    connect("U2.VDDIO", "C_IO.pin1", width=0.15)
    connect("U2.CSB", "C_IMU.pin1", "U2.VDD", width=0.15)
    return dict(name="t3_imu_servo_controller", label="12-channel PCA9685 + BMI270 I2C servo controller",
                widthMm=64, heightMm=44, components=parts, traces=traces)


# Reference templates with LCSC/JLCPCB part numbers.
BOARD_TEMPLATES: dict[str, dict] = {
    "pwm_motor_controller": {
        "name": "t3_pwm_motor_controller",
        "label": "5V Pin-Header PWM Motor & LED Controller (JLCPCB-ready)",
        "widthMm": 46,
        "heightMm": 32,
        "components": [
            {"name": "J_PWR", "type": "pinheader", "pinCount": 4, "pcbX": -18, "pcbY": 0, "pcbRotation": 90, "lcsc": "C124378", "pinLabels": ["VBUS", "GND", "PWM_IN", "EN"]},
            {"name": "J_MOTOR", "type": "pinheader", "pinCount": 2, "pcbX": 18, "pcbY": 4, "pcbRotation": 90, "lcsc": "C124375", "pinLabels": ["M_POS", "M_NEG"]},
            {"name": "Q1", "schRotation": 90, "type": "mosfet", "channelType": "n", "mosfetMode": "enhancement", "footprint": "sot23", "pcbX": 4, "pcbY": 4, "lcsc": "C20917"},
            {"name": "D1", "type": "diode", "footprint": "sod123", "pcbX": 11, "pcbY": -4, "lcsc": "C8598"},
            {"name": "R_EN", "type": "resistor", "value": "10k", "footprint": "0603", "pcbX": -13, "pcbY": 4, "lcsc": "C25804"},
            {"name": "R_GATE", "type": "resistor", "value": "100", "footprint": "0603", "pcbX": -4, "pcbY": 6, "lcsc": "C22775"},
            {"name": "R_PD", "type": "resistor", "value": "10k", "footprint": "0603", "pcbX": -4, "pcbY": -4, "lcsc": "C25804"},
            {"name": "R_LED", "type": "resistor", "value": "1k", "footprint": "0603", "pcbX": -10, "pcbY": -9, "lcsc": "C21190"},
            {"name": "LED1", "type": "led", "color": "green", "footprint": "0603", "pcbX": -2, "pcbY": -10, "lcsc": "C72043"},
            {"name": "C_BULK", "type": "capacitor", "value": "10uF", "footprint": "0805", "pcbX": -10, "pcbY": 8, "lcsc": "C15850"},
            {"name": "C_DEC", "type": "capacitor", "value": "100nF", "footprint": "0603", "pcbX": 4, "pcbY": -10, "lcsc": "C14663"},
            {"name": "MH1", "type": "hole", "pcbX": -19, "pcbY": -12, "diameter": "3.2mm"},
            {"name": "MH2", "type": "hole", "pcbX": 19, "pcbY": -12, "diameter": "3.2mm"},
            {"name": "MH3", "type": "hole", "pcbX": -19, "pcbY": 12, "diameter": "3.2mm"},
            {"name": "MH4", "type": "hole", "pcbX": 19, "pcbY": 12, "diameter": "3.2mm"},
        ],
        "traces": [
            {"from": ".J_PWR > .pin1", "to": ".C_BULK > .pin1"},
            {"from": ".C_BULK > .pin1", "to": ".J_MOTOR > .pin1"},
            {"from": ".J_MOTOR > .pin1", "to": ".D1 > .cathode"},
            {"from": ".J_MOTOR > .pin1", "to": ".R_LED > .pin1"},
            {"from": ".R_LED > .pin2", "to": ".LED1 > .anode"},
            {"from": ".LED1 > .cathode", "to": ".J_PWR > .pin2"},
            {"from": ".J_PWR > .pin2", "to": ".C_BULK > .pin2"},
            {"from": ".J_PWR > .pin2", "to": ".C_DEC > .pin2"},
            {"from": ".J_PWR > .pin1", "to": ".C_DEC > .pin1"},
            {"from": ".J_PWR > .pin4", "to": ".R_EN > .pin1"},
            {"from": ".R_EN > .pin2", "to": ".J_PWR > .pin1"},
            {"from": ".J_PWR > .pin3", "to": ".R_GATE > .pin1"},
            {"from": ".R_GATE > .pin2", "to": ".Q1 > .gate"},
            {"from": ".Q1 > .gate", "to": ".R_PD > .pin1"},
            {"from": ".R_PD > .pin2", "to": ".J_PWR > .pin2"},
            {"from": ".Q1 > .source", "to": ".J_PWR > .pin2"},
            {"from": ".Q1 > .drain", "to": ".J_MOTOR > .pin2"},
            {"from": ".Q1 > .drain", "to": ".D1 > .anode"},
        ],
    },
    "sensor_breakout": {
        "name": "t3_i2c_sensor_node",
        "label": "I2C Pull-Up & Status Indicator Breakout (JLCPCB-ready)",
        "widthMm": 34,
        "heightMm": 24,
        "components": [
            {"name": "J_I2C", "type": "pinheader", "pinCount": 4, "pcbX": -12, "pcbY": 0, "pcbRotation": 90, "lcsc": "C124378", "pinLabels": ["VCC", "GND", "SDA", "SCL"]},
            {"name": "R_SDA", "type": "resistor", "value": "4.7k", "footprint": "0603", "pcbX": -2, "pcbY": 5, "lcsc": "C23162"},
            {"name": "R_SCL", "type": "resistor", "value": "4.7k", "footprint": "0603", "pcbX": -2, "pcbY": -5, "lcsc": "C23162"},
            {"name": "C1", "type": "capacitor", "value": "100nF", "footprint": "0603", "pcbX": 6, "pcbY": 5, "lcsc": "C14663"},
            {"name": "R_LED", "type": "resistor", "value": "1k", "footprint": "0603", "pcbX": 6, "pcbY": -5, "lcsc": "C21190"},
            {"name": "LED1", "type": "led", "color": "blue", "footprint": "0603", "pcbX": 12, "pcbY": -5, "lcsc": "C72041"},
            {"name": "MH1", "type": "hole", "pcbX": -13, "pcbY": -8.5, "diameter": "2.5mm"},
            {"name": "MH2", "type": "hole", "pcbX": 13, "pcbY": -8.5, "diameter": "2.5mm"},
            {"name": "MH3", "type": "hole", "pcbX": -13, "pcbY": 8.5, "diameter": "2.5mm"},
            {"name": "MH4", "type": "hole", "pcbX": 13, "pcbY": 8.5, "diameter": "2.5mm"},
        ],
        "traces": [
            {"from": ".J_I2C > .pin1", "to": ".C1 > .pin1"},
            {"from": ".J_I2C > .pin1", "to": ".R_SDA > .pin1"},
            {"from": ".J_I2C > .pin1", "to": ".R_SCL > .pin1"},
            {"from": ".J_I2C > .pin1", "to": ".R_LED > .pin1"},
            {"from": ".R_SDA > .pin2", "to": ".J_I2C > .pin3"},
            {"from": ".R_SCL > .pin2", "to": ".J_I2C > .pin4"},
            {"from": ".R_LED > .pin2", "to": ".LED1 > .anode"},
            {"from": ".LED1 > .cathode", "to": ".J_I2C > .pin2"},
            {"from": ".C1 > .pin2", "to": ".J_I2C > .pin2"},
        ],
    },
    "smart_pocket_gadget": {
        "name": "t3_smart_pocket_gadget",
        "label": "Smart Pocket Gadget — MCU, I2C Display & Button Carrier",
        "widthMm": 48,
        "heightMm": 68,
        "components": [
            {"name": "J_MCU", "type": "pinheader", "pinCount": 8, "pcbX": 0, "pcbY": 5, "lcsc": "C124381",
             "pinLabels": ["3V3", "GND", "SDA", "SCL", "BTN_A", "BTN_ACT", "BTN_B", "LED"]},
            {"name": "J_TFT", "type": "pinheader", "pinCount": 4, "pcbX": -5.08, "pcbY": 25, "lcsc": "C124378",
             "pinLabels": ["3V3", "GND", "SDA", "SCL"]},
            {"name": "SW_A", "type": "pinheader", "pinCount": 2, "pcbX": -14, "pcbY": -20, "lcsc": "C124375"},
            {"name": "SW_B", "type": "pinheader", "pinCount": 2, "pcbX": 14, "pcbY": -20, "lcsc": "C124375"},
            {"name": "SW_ACT", "type": "pinheader", "pinCount": 2, "pcbX": 0, "pcbY": -26, "lcsc": "C124375"},
            {"name": "R_PU1", "type": "resistor", "value": "10k", "footprint": "0603", "pcbX": -14, "pcbY": -10, "lcsc": "C25804"},
            {"name": "R_PU2", "type": "resistor", "value": "10k", "footprint": "0603", "pcbX": 14, "pcbY": -10, "lcsc": "C25804"},
            {"name": "R_PU3", "type": "resistor", "value": "10k", "footprint": "0603", "pcbX": 0, "pcbY": -10, "lcsc": "C25804"},
            {"name": "R_LED", "type": "resistor", "value": "330", "footprint": "0603", "pcbX": 13, "pcbY": 10, "lcsc": "C23138"},
            {"name": "LED1", "type": "led", "color": "green", "footprint": "0603", "pcbX": 16, "pcbY": 16, "lcsc": "C72043"},
            {"name": "C_BULK", "type": "capacitor", "value": "10uF", "footprint": "0805", "pcbX": -8, "pcbY": 10, "lcsc": "C15850"},
            {"name": "C_DEC", "type": "capacitor", "value": "100nF", "footprint": "0603", "pcbX": -8, "pcbY": 21, "lcsc": "C14663"},
            {"name": "MH1", "type": "hole", "pcbX": -20, "pcbY": -30, "diameter": "3.2mm"},
            {"name": "MH2", "type": "hole", "pcbX": 20, "pcbY": -30, "diameter": "3.2mm"},
            {"name": "MH3", "type": "hole", "pcbX": -20, "pcbY": 30, "diameter": "3.2mm"},
            {"name": "MH4", "type": "hole", "pcbX": 20, "pcbY": 30, "diameter": "3.2mm"},
        ],
        "traces": [
            {"from": ".J_MCU > .pin1", "to": ".C_BULK > .pin1"},
            {"from": ".C_BULK > .pin1", "to": ".C_DEC > .pin1"},
            {"from": ".C_DEC > .pin1", "to": ".J_TFT > .pin1"},
            {"from": ".J_MCU > .pin2", "to": ".C_BULK > .pin2"},
            {"from": ".C_BULK > .pin2", "to": ".C_DEC > .pin2"},
            {"from": ".C_DEC > .pin2", "to": ".J_TFT > .pin2"},
            {"from": ".J_MCU > .pin3", "to": ".J_TFT > .pin3"},
            {"from": ".J_MCU > .pin4", "to": ".J_TFT > .pin4"},
            {"from": ".J_MCU > .pin5", "to": ".SW_A > .pin1"},
            {"from": ".J_MCU > .pin6", "to": ".SW_ACT > .pin1"},
            {"from": ".J_MCU > .pin7", "to": ".SW_B > .pin1"},
            {"from": ".J_MCU > .pin8", "to": ".R_LED > .pin1"},
            {"from": ".R_LED > .pin2", "to": ".LED1 > .anode"},
            {"from": ".LED1 > .cathode", "to": ".J_MCU > .pin2"},
            {"from": ".J_MCU > .pin1", "to": ".R_PU1 > .pin1"},
            {"from": ".R_PU1 > .pin1", "to": ".R_PU3 > .pin1"},
            {"from": ".R_PU3 > .pin1", "to": ".R_PU2 > .pin1"},
            {"from": ".R_PU1 > .pin2", "to": ".SW_A > .pin1"},
            {"from": ".R_PU2 > .pin2", "to": ".SW_B > .pin1"},
            {"from": ".R_PU3 > .pin2", "to": ".SW_ACT > .pin1"},
            {"from": ".J_MCU > .pin2", "to": ".SW_A > .pin2"},
            {"from": ".SW_A > .pin2", "to": ".SW_ACT > .pin2"},
            {"from": ".SW_ACT > .pin2", "to": ".SW_B > .pin2"},
        ],
    },
    "imu_servo_controller": _imu_servo_controller(),
}


def _usable(path: Path) -> bool:
    if not path.is_file() or not os.access(path, os.X_OK):
        return False
    try:
        check = subprocess.run([str(path), "--version"], capture_output=True, text=True, timeout=5)
        return check.returncode == 0 and check.stdout.strip() == VERSION
    except (OSError, subprocess.TimeoutExpired, UnicodeError):
        return False


def find_t3_pcb() -> Path | None:
    override = os.environ.get("T3_PCB_BIN")
    if override:
        path = Path(override).expanduser().resolve()
        return path if _usable(path) else None
    found = shutil.which(EXE)
    candidates = (LOCAL_BIN, CACHE_BIN) + ((Path(found),) if found else ())
    return next((path for path in dict.fromkeys(candidates) if _usable(path)), None)


def _rust_tool(name: str) -> str | None:
    found = shutil.which(name)
    if found:
        return found
    for folder in (Path("/opt/homebrew/bin"), Path("/usr/local/bin"), Path.home() / ".cargo/bin"):
        tool = folder / name
        if tool.is_file() and os.access(tool, os.X_OK):
            return str(tool)
    return None


def ensure_t3_pcb(*, rebuild: bool = False) -> Path:
    """Build the bundled std-only compiler atomically, including on read-only installations."""
    current = find_t3_pcb()
    if os.environ.get("T3_PCB_BIN"):
        if current is None:
            raise ValueError(f"T3_PCB_BIN must point to {VERSION}")
        return current
    if current and not rebuild:
        return current
    rustc = _rust_tool("rustc")
    cargo = _rust_tool("cargo")
    if not (rustc or cargo) or not (SOURCE / "src/main.rs").is_file():
        if current:
            return current
        raise ValueError("Install Rust and run 't3build update pcb', or set T3_PCB_BIN to t3-pcb.")
    errors = []
    for dest in (LOCAL_BIN, CACHE_BIN):
        try:
            dest.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=dest.parent, prefix=".t3-pcb-") as tmp:
                binary = Path(tmp) / EXE
                if rustc:
                    cmd = [rustc, "--edition=2021", "-C", "opt-level=1", "-C", "panic=abort",
                           str(SOURCE / "src/main.rs"), "-o", str(binary)]
                else:
                    # Cargo needs a writable lockfile when the bundled version changes.
                    # Keep the offline build entirely inside the install staging directory.
                    shutil.copyfile(SOURCE / "Cargo.toml", Path(tmp) / "Cargo.toml")
                    shutil.copytree(SOURCE / "src", Path(tmp) / "src")
                    cmd = [cargo, "build", "--release", "--offline", "--target-dir", tmp,
                           "--manifest-path", str(Path(tmp) / "Cargo.toml")]
                    binary = Path(tmp) / "release" / EXE
                proc = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
                if proc.returncode or not _usable(binary):
                    raise ValueError("Failed to build t3-pcb: " + proc.stderr.strip()[-1600:])
                binary.replace(dest)
                return dest
        except OSError as exc:
            errors.append(str(exc))
        except subprocess.TimeoutExpired as exc:
            raise ValueError("Timed out compiling t3-pcb") from exc
    raise ValueError("Cannot install t3-pcb: " + " | ".join(errors))


def status() -> dict:
    binary = find_t3_pcb()
    return {
        "ok": True,
        "available": binary is not None,
        "engine": ENGINE,
        "binary": str(binary) if binary else None,
        "version": VERSION if binary else None,
        "templates": [{"id": k, "label": v["label"], "sizeMm": [v["widthMm"], v["heightMm"]]} for k, v in BOARD_TEMPLATES.items()],
    }


# LCSC header positions. C492401 is XFCN PZ254V-11-02P, not a four-way header.
_IC_PINS = {"C2678753": 28, "C2836813": 14, "C6186": 4}
_HEADER_PINS = {"C5116482": 3, "C124375": 2, "C492401": 2, "C124378": 4, "C124381": 8, "C2337": 40}
# LCSC code -> (kind, nominal value / model / colour, package), for parts used by the templates
# and common JLCPCB basic parts. A code that is not listed is reported as unverified, not rejected.
LCSC_CATALOG: dict[str, tuple[str, str, str]] = {
    **{code: ("resistor", value, "0603") for code, value in (
        ("C21189", "0"), ("C22775", "100"), ("C22962", "220"), ("C23138", "330"), ("C23179", "470"),
        ("C21190", "1k"), ("C4190", "2.2k"), ("C23162", "4.7k"), ("C23186", "5.1k"), ("C25804", "10k"),
        ("C25803", "100k"))},
    **{code: ("resistor", value, "0805") for code, value in (("C17408", "100"), ("C17513", "1k"), ("C17414", "10k"))},
    "C14663": ("capacitor", "100nF", "0603"),
    "C15849": ("capacitor", "1uF", "0603"),
    "C19702": ("capacitor", "10uF", "0603"),
    "C49678": ("capacitor", "100nF", "0805"),
    "C15850": ("capacitor", "10uF", "0805"),
    "C2286": ("led", "red", "0603"),
    "C72041": ("led", "blue", "0603"),
    "C72043": ("led", "green", "0603"),
    "C8598": ("diode", "B5819W", "sod123"),
    "C81598": ("diode", "1N4148W", "sod123"),
    "C2480": ("diode", "SS14", "sma"),
    "C8678": ("diode", "SS34", "sma"),
    "C22452": ("diode", "SS54", "sma"),
    "C20917": ("mosfet", "AO3400A", "sot23"),
    "C8545": ("mosfet", "2N7002", "sot23"),
    "C2678753": ("tssop", "PCA9685PW,118", "TSSOP-28"),
    "C2836813": ("lga", "BMI270", "LGA-14"),
    "C6186": ("sot223", "AMS1117-3.3", "SOT223"),
    **{code: ("pinheader", f"{pins} pins", "") for code, pins in _HEADER_PINS.items()},
}

_PACK_INPUTS = ("bom_jlcpcb.csv", "cpl_jlcpcb.csv", "circuit.json", "gerbers.zip", "jlcpcb_order_pack.zip")


_GERBER_FILES = {
    "F_Cu.gbr", "B_Cu.gbr", "F_Mask.gbr", "B_Mask.gbr", "F_Paste.gbr", "B_Paste.gbr",
    "F_SilkScreen.gbr", "B_SilkScreen.gbr", "Edge_Cuts.gbr", "F_Fab.gbr",
    "drill-L1-L2.drl", "drill_npth.drl", "Gerber_job.gbrjob",
}
_PACK_INPUTS += tuple("gerbers/" + name for name in sorted(_GERBER_FILES))

# Every file in pcb_mfg/ that a board house accepts, and the name it is saved under when it must not be sent.
ORDER_FILES = {"jlcpcbOrderPack": "jlcpcb_order_pack.zip", "gerbersZip": "gerbers.zip",
               "bomCsv": "bom_jlcpcb.csv", "cplCsv": "cpl_jlcpcb.csv"}
_INSPECT = "INSPECT_ONLY_DO_NOT_ORDER_"
_INSPECT_FILES = {**{key: _INSPECT + name for key, name in ORDER_FILES.items()},
                  "jlcpcbOrderPack": _INSPECT + "jlcpcb.zip"}


def _pack_stats(mfg: Path) -> dict:
    return {name: (mfg / name).stat() for name in _PACK_INPUTS}


def _pack_hashes(mfg: Path) -> dict:
    return {name: hashlib.sha256((mfg / name).read_bytes()).hexdigest() for name in _PACK_INPUTS}


def _check_placements(rows, records, issues):
    boards = [item for item in records if item.get("type") == "pcb_board"]
    if len(boards) != 1:
        raise ValueError("expected exactly one pcb_board for CPL bounds")
    width, height = boards[0]["width"], boards[0]["height"]
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v > 0
               for v in (width, height)):
        raise ValueError("invalid pcb_board dimensions for CPL bounds")
    for row in rows:
        ref = row["Designator"]
        for field, limit in (("Mid X", width), ("Mid Y", height), ("Rotation", None)):
            raw = (row.get(field) or "").strip()
            try:
                value = float(raw.lower().removesuffix("mm") if limit is not None else raw)
                if not math.isfinite(value):
                    raise ValueError
            except ValueError:
                issues.append(f"CPL {ref}: {field} must be a finite number, got {raw!r}")
                continue
            if limit is not None and not -1e-4 <= value <= limit + 1e-4:
                issues.append(f"CPL {ref}: {field}={value:g} mm outside board bounds [0, {limit:g}] mm")
        if (row.get("Layer") or "").strip().lower() not in ("top", "bottom"):
            issues.append(f"CPL {ref}: Layer must be Top or Bottom")


_GROUND = re.compile(r"[ADPS]?GND\d*|GROUND\d*|VSS[AD]?\d*|0V|V-|VNEG|V?BAT-")
_SUPPLY = re.compile(r"[AD]?V(?:CC|DD)\d?|VCCIO|VDDIO|VIN|VBUS|VBAT|VSYS|VMOT|VMOTOR|VM|VPWR|VSUPPLY|V\+|BAT\+")
_VOLTAGE = re.compile(r"(?:AVCC|DVCC|AVDD|DVDD|VCC|VDD|VIN|VBUS|VBAT|VSYS|V)?\+?(\d+(?:\.\d+)?V|\d+V\d+)(?:IN|OUT)?")
# Words that may accompany a rail name. Anything else (ENABLE, SENSE, EN ...) makes it a signal.
_QUALIFIERS = {"IN", "OUT", "USB", "PWR", "POWER", "SYS", "RAIL", "MOTOR", "MOT", "BUS", "SUPPLY", "BAT",
               "A", "D", "IO", "CORE", "MCU", "SENSOR", "LOGIC", "MAIN", "EXT"}


def _rail(label):
    """0 for ground, volts for a named supply, "supply" for an unnamed one, None for a signal."""
    name = re.sub(r"\s+", "", str(label)).upper()
    if _GROUND.fullmatch(name):
        return 0
    negative = name.startswith("-")
    name = name.removeprefix("-").removeprefix("+")
    if len(name) > 2 and name.endswith("+") and name != "BAT+":
        name = name[:-1]
    tokens = [t.removeprefix("+") for t in re.split(r"[_/-]", name) if t]
    if not negative and _SUPPLY.fullmatch("".join(tokens)):
        return "supply"
    ground, supply, volts = False, False, set()
    for token in tokens:
        named = _VOLTAGE.fullmatch(token)
        if _GROUND.fullmatch(token):
            ground = True
        elif _SUPPLY.fullmatch(token):
            supply = True
        elif named:
            volts.add(float(named[1].removesuffix("V").replace("V", ".")))
        elif token not in _QUALIFIERS:
            return None
    if ground:
        return None if supply or volts else 0
    if volts:
        value = volts.pop()
        if volts or value <= 0 or not math.isfinite(value):
            return None
        return -value if negative else value
    return "supply" if supply and not negative else None


def _rail_shorts(records) -> list[dict[str, str]]:
    """{pin: label} of every rail pin on each net that joins two different rails."""
    # Reconstruct connectivity independently of the selected net name and
    # native warnings, including older exports without source_net records.
    parents = {}
    pcb_nets = {}

    def root(pin):
        while pin in parents:
            parent = parents[pin]
            parents[pin] = parents.get(parent, parent)
            pin = parents[pin]
        return pin

    for item in records:
        if item["type"] == "source_net":
            pins = item["pins"]
        elif item["type"] == "source_trace":
            pins = item["connected_source_port_ids"]
        elif item["type"] == "pcb_port" and item.get("net"):
            pin = item["source_port_id"]
            pins = [pcb_nets.setdefault(item["net"], pin), pin]
        else:
            continue
        for pin in pins[1:]:
            a, b = root(pins[0]), root(pin)
            if a != b:
                parents[b] = a

    groups = defaultdict(list)
    for item in records:
        if item["type"] == "source_port":
            pin, label = item["source_port_id"], item["name"]
            role = _rail(label)
            if role is not None:
                groups[root(pin)].append((role, pin, label))
    shorts = []
    for pins in groups.values():
        roles = {role for role, _, _ in pins}
        if (0 in roles and len(roles) > 1) or len(roles - {"supply"}) > 1:
            shorts.append({pin: label for _, pin, label in pins})
    return shorts


def _rail_short_text(pins: dict[str, str]) -> str:
    return "Power rail short: " + ", ".join(f"{pin} ({label})" for pin, label in pins.items())


def _check_rails(records, issues):
    issues.extend(map(_rail_short_text, _rail_shorts(records)))


# Tolerance, voltage, power and dielectric notes that may follow a nominal value.
_RATING = re.compile(r"±?\d+(?:\.\d+)?%|\d+(?:\.\d+)?V|\d+(?:\.\d+)?m?W|X[57]R|C0G|NP0|Y5V", re.I)


def _part_value(value, kind):
    # Preserve SI case (milli vs mega), but accept e.g. 10 kΩ, 10K, 4k7 and 10000.
    words = [w for w in re.split(r"[\s/,]+", str(value)) if w and not _RATING.fullmatch(w)]
    text = "".join(words).replace("µ", "u").replace("μ", "u")
    unit = {"resistor": r"(?:[rRΩΩ]|[Oo][Hh][Mm][Ss]?)?", "capacitor": "[fF]?"}.get(kind, "")
    power = {"": 0, "p": -12, "n": -9, "u": -6, "m": -3, "k": 3, "K": 3, "M": 6, "G": 9, "R": 0, "r": 0}
    match = re.fullmatch(r"(\d+(?:\.\d+)?)([pnumkKMG]?)" + unit, text)
    if match:
        return Decimal(match[1]).scaleb(power[match[2]])
    infix = re.fullmatch(r"(\d+)([pnukKMGRr])(\d+)" + unit, text)
    if infix:
        return Decimal(f"{infix[1]}.{infix[3]}").scaleb(power[infix[2]])
    return text.casefold()


_FORMULA = ("=", "+", "-", "@")


def _cell(value: str) -> str:
    """Keep a spreadsheet from running a BOM/CPL cell as a formula."""
    return "'" + value if value.lstrip().startswith(_FORMULA) else value


def _uncell(value: str) -> str:
    return value[1:] if value.startswith("'") and value[1:].lstrip().startswith(_FORMULA) else value


def _compact(text) -> str:
    return re.sub(r"[-\s]", "", str(text)).casefold()


def _catalog_mismatch(code, row, part):
    """(wrong fields, checkable) of one BOM row against the catalog entry of its LCSC code."""
    kind, nominal, package = LCSC_CATALOG[code]
    actual = "pinheader" if part.get("ftype") == "simple_pin_header" else part.get("ftype")
    if actual != kind:
        return ["kind"], True
    wrong, checkable = [], True
    value = str(row.get("Value") or "")
    if kind in ("resistor", "capacitor"):
        given = _part_value(value, kind)
        if isinstance(given, str):
            checkable = False
        elif given != _part_value(nominal, kind):
            wrong.append("value")
    elif kind == "led":
        colors = set(re.findall(r"red|green|blue|yellow|orange|white", value.casefold()))
        if colors and nominal not in colors:
            wrong.append("colour")
    elif kind in ("diode", "mosfet"):
        models = {_compact(v) for k, v, _ in LCSC_CATALOG.values() if k == kind}
        if _compact(value) in models and _compact(value) != _compact(nominal):
            wrong.append("model")
    if package and _compact(row.get("Footprint")) != _compact(package):
        wrong.append("package")
    return wrong, checkable


def _check_supplier_parts(rows, records, issues) -> list[str]:
    """Append wrong-part issues; return the parts whose LCSC code could not be verified."""
    components = {x["name"]: x for x in records if x.get("type") == "source_component"}
    groups = defaultdict(dict)
    wrong_parts, unverified = [], []
    for row in rows:
        code = (row.get("JLCPCB Part #") or "").strip()
        if not code:
            continue
        for ref in re.split(r"[,;\s]+", _uncell((row.get("Designator") or "").strip())):
            part = components.get(ref, {})
            prefix = re.split(r"[\d_]", ref, 1)[0].upper()
            kind = part.get("ftype") or prefix
            # A switch and a jack may both deliberately use identical headers.
            # Compare declared kinds first, plus passive designators when present.
            groups[code][ref] = {
                "kind": (kind, row.get("Comment"), prefix if prefix in ("R", "C", "L") else ""),
                "value": (_part_value(row.get("Value"), kind), _part_value(part.get("value"), kind)),
                "package": tuple(_compact(v) for v in (row.get("Footprint"), part.get("footprint"))),
                "pin count": part.get("pin_count"),
            }
            if not part:
                continue
            if code not in LCSC_CATALOG:
                unverified.append(f"{ref} ({code})")
                continue
            wrong, checkable = _catalog_mismatch(code, row, part)
            if not checkable:
                unverified.append(f"{ref} ({code}, value {row.get('Value')!r})")
            if wrong:
                listed_kind, nominal, package = LCSC_CATALOG[code]
                actual = "pinheader" if part.get("ftype") == "simple_pin_header" else part.get("ftype")
                wrong_parts.append(
                    f"LCSC {code} is a {f'{nominal} {listed_kind} {package}'.strip()}, but {ref} is a "
                    f"{row.get('Value')} {actual} {row.get('Footprint')} (wrong {', '.join(wrong)})")
    for code, parts in groups.items():
        fields = [key for key in next(iter(parts.values()))
                  if len({part[key] for part in parts.values()}) > 1]
        if fields:
            issues.append(f"LCSC {code}: conflicting {', '.join(fields)} for {', '.join(parts)}")
    issues.extend(wrong_parts)
    return unverified


def _finish_csv(files: dict, board_spec) -> None:
    """Give diodes, LEDs and MOSFETs a descriptive BOM value and neutralise formula cells."""
    listed = board_spec.get("components") if isinstance(board_spec, dict) else None
    specs = {c.get("name"): c for c in listed or [] if isinstance(c, dict)}
    for key, columns in (("bomCsv", ("Designator", "Comment", "Value", "Footprint", "JLCPCB Part #")),
                         ("cplCsv", ("Designator",))):
        path = Path(files[key])
        with path.open(encoding="utf-8", newline="") as stream:
            reader = csv.DictReader(stream)
            fields, rows = reader.fieldnames, list(reader)
        for row in rows:
            if key == "bomCsv" and row["Value"] == row["Comment"]:  # the engine had no value
                kind = row["Comment"]
                part = specs.get(_uncell(row["Designator"]), {})
                entry = LCSC_CATALOG.get(row["JLCPCB Part #"])
                listed_value = entry[1] if entry and entry[0] == kind else None
                if kind == "led":
                    color = part.get("color") or listed_value
                    row["Value"] = f"{color} LED" if color else kind
                elif kind in ("diode", "mosfet"):
                    row["Value"] = str(part.get("model") or part.get("partNumber") or part.get("mpn")
                                       or listed_value or kind)
            for column in columns:
                row[column] = _cell(row[column])
        with path.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields, quoting=csv.QUOTE_ALL, lineterminator="\r\n")
            writer.writeheader()
            writer.writerows(rows)


def _check_fab_limits(records, issues):
    """Recheck drilled features and NPTH clearances from the exported geometry."""
    board = next(r for r in records if r["type"] == "pcb_board")
    clearance = max(0.25, board.get("clearanceMm", 0.2))
    holes = [r for r in records if r["type"] == "pcb_hole"]
    for item in records:
        kind = item["type"]
        if kind == "pcb_port":
            name, drill = item["pcb_port_id"], item["drill"]
            w, h = item["size"]
        elif kind == "pcb_via":
            name, drill = f"via ({item['x']}, {item['y']})", item["hole_diameter"]
            w = h = item["outer_diameter"]
        elif kind == "pcb_hole":
            name, drill = item["name"], item["hole_diameter"]
        elif kind == "pcb_trace":
            name = " -> ".join(item["connectsTo"])
            for a, b in zip(item["route"], item["route"][1:]):
                if a["layer"] != b["layer"]:
                    continue
                for hole in holes:
                    # All exported trace segments are orthogonal with round caps.
                    dx, dy = (max(min(a[k], b[k]) - hole[k], hole[k] - max(a[k], b[k]), 0) for k in ("x", "y"))
                    if math.hypot(dx, dy) < (hole["hole_diameter"] + a["width"]) / 2 + clearance - 2e-6:
                        issues.append(f"NPTH track clearance < {clearance:g} mm: {hole['name']} and {name}")
            continue
        else:
            continue
        if kind != "pcb_port" or drill != 0:
            if not math.isfinite(drill) or drill < 0.30:
                issues.append(f"{name}: minimum drill diameter is 0.30 mm")
            if kind != "pcb_hole" and (min(w, h) - drill) / 2 < 0.15 - 1e-9:
                issues.append(f"{name}: minimum annular ring is 0.15 mm")
        if kind == "pcb_hole":
            continue
        for hole in holes:
            dx, dy = hole["x"] - item["x"], hole["y"] - item["y"]
            if drill > 0 and w == h:
                distance = math.hypot(dx, dy) - w / 2
            else:
                angle = math.radians(item.get("rotation", 0))
                c, s = math.cos(angle), math.sin(angle)
                distance = math.hypot(max(0, abs(dx*c + dy*s) - w/2), max(0, abs(dy*c - dx*s) - h/2))
            # Positions in circuit.json are rounded to six decimal places.
            if distance < hole["hole_diameter"] / 2 + clearance - 2e-6:
                issues.append(f"NPTH copper clearance < {clearance:g} mm: {hole['name']} and {name}")


def preflight(project: Path) -> dict:
    """Validate the actual manufacturing files, including the copies inside the order pack."""
    mfg = Path(project) / "pcb_mfg"
    mfg.mkdir(parents=True, exist_ok=True)
    issues = []
    parts = {}
    bom_rows = []
    unverified = []
    dnp = []
    rail_shorts = []
    try:
        with (mfg / "bom_jlcpcb.csv").open(encoding="utf-8-sig", newline="") as f:
            bom_rows = list(csv.DictReader(f, strict=True))
            for row in bom_rows:
                refs = _uncell((row.get("Designator") or "").strip())
                code = (row.get("JLCPCB Part #") or "").strip()
                if not refs or not re.fullmatch(r"C[0-9]+", code):
                    issues.append(f"BOM {refs or '(unnamed)'}: missing or invalid JLCPCB Part #")
                for ref in re.split(r"[,;\s]+", refs):
                    if ref in parts:
                        issues.append(f"Duplicate BOM designator: {ref}")
                    parts[ref] = code
    except (OSError, ValueError, csv.Error) as exc:
        issues.append(f"Invalid BOM: {exc}")

    placements = []
    try:
        with (mfg / "cpl_jlcpcb.csv").open(encoding="utf-8-sig", newline="") as f:
            placements = list(csv.DictReader(f, strict=True))
        if Counter(_uncell(row["Designator"]) for row in placements) != Counter(parts.keys()):
            issues.append("CPL designators differ from BOM")
    except (OSError, ValueError, KeyError, csv.Error) as exc:
        issues.append(f"Invalid CPL: {exc}")

    try:
        records = json.loads((mfg / "circuit.json").read_text(encoding="utf-8"))
        if not isinstance(records, list) or not all(isinstance(x, dict) for x in records):
            raise ValueError("expected an array of circuit elements")
        _check_placements(placements, records, issues)
        _check_fab_limits(records, issues)
        rail_shorts = _rail_shorts(records)
        issues.extend(map(_rail_short_text, rail_shorts))
        unverified = _check_supplier_parts(bom_rows, records, issues)
        pins = {**_HEADER_PINS, **_IC_PINS}
        components = [x for x in records if x.get("type") == "source_component"]
        dnp = [x["name"] for x in components if x.get("dnp") is True]
        if not parts and not dnp:
            issues.append("Empty BOM")
        if Counter(x["name"] for x in components if x.get("dnp") is not True) != Counter(parts.keys()):
            issues.append("BOM designators differ from circuit")
        connections = Counter(tuple(sorted(x["connected_source_port_ids"])) for x in records if x.get("type") == "source_trace")
        routed = Counter()
        routed_ports = set()
        ports = {x["pcb_port_id"] for x in records if x.get("type") == "pcb_port"}
        no_connect = {x["pcb_port_id"] for x in records if x.get("type") == "pcb_port"
                      and x.get("no_connect") is True and x.get("net") == 0}
        actual_pins = Counter(port.rsplit(".", 1)[0] for port in ports)
        for x in records:
            kind = x.get("type", "")
            if re.search("error|warning", kind, re.I):
                message = x.get("message", "")
                if message not in issues:
                    issues.append(f"{kind}: {message}")
            if kind == "pcb_trace" and len(x.get("route") or []) >= 2:
                routed[tuple(sorted(x["connectsTo"]))] += 1
                routed_ports.update(x.get("connectsTo") or [])
            if kind != "source_component":
                continue
            ref = x["name"]
            if x.get("dnp") is True:
                if x.get("pin_count") != actual_pins[ref]:
                    issues.append(f"{ref}: DNP pinCount differs from PCB pads")
                continue
            code = parts.get(ref)
            if not code:
                issues.append(f"{ref}: missing BOM part")
                continue
            supplied = (x.get("supplier_part_numbers") or {}).get("jlcpcb")
            if supplied and code not in supplied:
                issues.append(f"{ref}: BOM {code} differs from circuit part")
            if x.get("ftype") == "simple_pin_header" or x.get("ftype") in _PACKAGE_HEIGHTS or code in _IC_PINS:
                count = x.get("pin_count")
                if count != actual_pins[ref]:
                    issues.append(f"{ref}: pinCount {count} differs from {actual_pins[ref]} PCB pads")
                if not count or pins.setdefault(code, count) != count:
                    issues.append(f"{ref}: pinCount {count} conflicts with {code} ({pins.get(code)} pins)")
        if not routed:
            issues.append("No routed PCB traces")
        elif routed != connections:
            issues.append("Routed traces differ from specified connections")
        if not ports:
            issues.append("No PCB ports")
        elif ports - routed_ports - no_connect:
            issues.append("Unrouted PCB ports: " + ", ".join(sorted(ports - routed_ports - no_connect)))
        if no_connect & routed_ports:
            issues.append("Routed noConnect pins: " + ", ".join(sorted(no_connect & routed_ports)))
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
        issues.append(f"Invalid circuit.json: {exc}")

    hashes = {}
    stats = {}
    try:
        stats = _pack_stats(mfg)
        hashes = _pack_hashes(mfg)
        with zipfile.ZipFile(mfg / "gerbers.zip") as gerbers:
            if len(gerbers.namelist()) != len(_GERBER_FILES) or set(gerbers.namelist()) != _GERBER_FILES:
                issues.append("Unexpected or missing fabrication files")
            for name in sorted(_GERBER_FILES):
                data = gerbers.read(name)
                if not data or hashlib.sha256(data).hexdigest() != hashes["gerbers/" + name]:
                    issues.append(f"Empty or stale Gerber: {name}")
        with zipfile.ZipFile(mfg / "jlcpcb_order_pack.zip") as pack:
            for name in ("gerbers.zip", "bom_jlcpcb.csv", "cpl_jlcpcb.csv"):
                if not pack.getinfo(name).file_size or hashlib.sha256(pack.read(name)).hexdigest() != hashes[name]:
                    issues.append(f"Empty or stale order pack file: {name}")
    except (OSError, KeyError, zipfile.BadZipFile) as exc:
        issues.append(f"Incomplete manufacturing pack: {exc}")

    report = {"version": 5, "ok": not issues, "packReady": not issues, "issues": issues, "dnpParts": dnp,
              "railShorts": rail_shorts,
              "unverifiedParts": unverified, "sha256": hashes,
              "mtimeNs": {name: s.st_mtime_ns for name, s in stats.items()},
              "size": {name: s.st_size for name, s in stats.items()}}
    (mfg / "preflight.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


def _read_preflight(mfg: Path) -> tuple[bool, list]:
    try:
        report = json.loads((mfg / "preflight.json").read_text(encoding="utf-8"))
        if not isinstance(report, dict) or not isinstance(report.get("issues"), list):
            raise ValueError("Invalid preflight report")
        if report["issues"] or report.get("ok") is not True or report.get("packReady") is not True:
            return False, report["issues"] or ["Preflight failed"]
        # Copies can change timestamps, and edits can preserve them. Always check
        # the bytes, including for older reports without recorded file sizes.
        try:
            sizes = {name: s.st_size for name, s in _pack_stats(mfg).items()}
            changed = report.get("size", sizes) != sizes or report.get("sha256") != _pack_hashes(mfg)
        except (FileNotFoundError, NotADirectoryError, IsADirectoryError):
            changed = True
        if changed:
            return False, ["Manufacturing files changed since preflight"]
        if report.get("version") != 5:
            # Revalidate older reports against the current placement, fabrication and electrical rules.
            records = json.loads((mfg / "circuit.json").read_text(encoding="utf-8"))
            issues = []
            with (mfg / "cpl_jlcpcb.csv").open(encoding="utf-8-sig", newline="") as stream:
                _check_placements(csv.DictReader(stream, strict=True), records, issues)
            _check_fab_limits(records, issues)
            _check_rails(records, issues)
            with (mfg / "bom_jlcpcb.csv").open(encoding="utf-8-sig", newline="") as stream:
                _check_supplier_parts(csv.DictReader(stream, strict=True), records, issues)
            return not issues, issues
        return True, []
    except (OSError, ValueError, KeyError, TypeError, AttributeError, csv.Error):
        return False, ["Missing or invalid preflight report or manufacturing files"]


_ORDER_TEXT = {
    "absent": {
        "label": {"ja": "製造データなし", "en": "No order pack"},
        "desc": {"ja": "PCB タブで製造データを生成してください", "en": "Generate the manufacturing files in the PCB tab"},
        "badge": {"ja": "製造データなし", "en": "No order pack"},
    },
    "circuit_failed": {
        "label": {"ja": "⚠️ 回路エラー — 通電・発注禁止（調査用 ZIP）", "en": "⚠️ Circuit Fail — Do not order (Inspect ZIP)"},
        "desc": {"ja": "回路シミュレーションで異常が見つかりました。通電・発注しないでください",
                 "en": "Electrical simulation failed — do not power or order this board"},
        "badge": {"ja": "回路エラー — 通電・発注禁止", "en": "Circuit Fail — Do not order"},
    },
    "preflight_failed": {
        "label": {"ja": "⚠️ 基板チェック未通過 — 確認用 ZIP", "en": "⚠️ DRC/Preflight Fail — Inspect ZIP only"},
        "desc": {"ja": "製造データの検査に通っていません。確認だけに使い、発注しないでください",
                 "en": "The manufacturing files did not pass the check — inspect only, do not order"},
        "badge": {"ja": "DRC/BOM を確認", "en": "Review DRC/BOM"},
    },
    "unverified": {
        "label": {"ja": "JLCPCB Order Pack (ZIP) — 回路は未検証", "en": "JLCPCB Order Pack (ZIP) — circuit unverified"},
        "desc": {"ja": "定格の回路シミュレーションがまだありません。発注の前に回路タブで実行してください（電源は自動、負荷 65%）",
                 "en": "No nominal circuit simulation of this board yet. Run it in the Circuit tab before you order (Auto supply, 65% load)"},
        "badge": {"ja": "発注準備OK（回路は未検証）", "en": "Pack Ready — circuit unverified"},
    },
    "ready": {
        "label": {"ja": "JLCPCB Order Pack (ZIP)", "en": "JLCPCB Order Pack (ZIP)"},
        "desc": {"ja": "JLCPCB 用の Gerber・LCSC BOM・実装位置 CPL・KiCad プロジェクト",
                 "en": "Gerbers, LCSC BOM, Pick & Place CPL & KiCad project"},
        "badge": {"ja": "発注準備OK", "en": "Pack Ready"},
    },
}
_SHORT_DESC = {"ja": "電源が短絡しています。通電・発注しないでください",
               "en": "SHORT CIRCUIT — do not power or order this board"}


def _order_answer(state, reasons=(), *, shorted=False, board_sha=None) -> dict:
    blocked = state in ("circuit_failed", "preflight_failed")
    text = _ORDER_TEXT[state]
    return {
        "state": state,
        "blocked": blocked,
        "shorted": shorted,
        "reasons": list(reasons),
        "label": dict(text["label"]),
        "desc": dict(_SHORT_DESC if shorted else text["desc"]),
        "badge": dict(text["badge"]),
        "download": dict(_INSPECT_FILES if blocked else ORDER_FILES),
        "boardSha256": board_sha,
    }


def _sim_covers_pack(proj: Path, sim: dict, board_sha: str | None) -> bool:
    """Whether a saved simulation speaks about the board in pcb_mfg."""
    if sim.get("boardSha256"):
        return sim["boardSha256"] == board_sha
    # Results without a hash (older projects, boards without a netlist) only name their board. The imported
    # board and the KiCad file in the pack may have different names.
    source = (easyeda._load_spec(proj) or {}).get("source") or {}
    kicad = sorted((proj / "pcb_mfg" / "kicad").glob("*.kicad_pcb"), key=lambda p: p.stat().st_mtime_ns)
    names = {name for name in (source.get("board") or source.get("file"), kicad[-1].stem if kicad else None) if name}
    if not sim.get("board") or not names:
        return sim["verdict"] == "fail"
    return sim["board"] in names


def _order_state(proj: Path) -> dict:
    mfg = proj / "pcb_mfg"
    if not any((mfg / name).is_file() for name in ORDER_FILES.values()):
        return _order_answer("absent")
    netlist = mfg / "circuit.json"
    board_sha = hashlib.sha256(netlist.read_bytes()).hexdigest() if netlist.is_file() else None

    sim = circuit_mod.board_result(proj)
    if sim is not None and sim.get("verdict") not in ("pass", "warn", "fail"):
        raise ValueError(f"Unknown verdict {sim.get('verdict')!r} in the saved board simulation")
    covers = sim is not None and _sim_covers_pack(proj, sim, board_sha)
    faults = []
    if covers and sim["verdict"] == "fail":
        faults = [{"source": "circuit", "code": str(c.get("id")), "text": str(c.get("label"))}
                  for c in sim.get("checks") or [] if c.get("status") == "fail"]
        faults = faults or [{"source": "circuit", "code": "circuit", "text": "Electrical simulation failed"}]
    passed, issues = _read_preflight(mfg)
    reasons = faults + [{"source": "preflight", "code": "preflight", "text": str(issue)} for issue in issues]
    if faults:
        shorted = any(fault["code"] == "power_short" for fault in faults)
        return _order_answer("circuit_failed", reasons, shorted=shorted, board_sha=board_sha)
    if passed is not True:
        return _order_answer("preflight_failed", reasons, board_sha=board_sha)
    if not covers or (sim.get("detected") or {}).get("wiring") == "unverified":
        code, text = (("simulation_missing", "No nominal circuit simulation of this board") if sim is None else
                      ("simulation_stale", "The saved circuit simulation is of another board or netlist") if not covers else
                      ("wiring_unverified", "The simulation did not check the wiring of this board"))
        return _order_answer("unverified", [{"source": "simulation", "code": code, "text": text}], board_sha=board_sha)
    return _order_answer("ready", board_sha=board_sha)


def order_state(project: Path) -> dict:
    """May the files in pcb_mfg be ordered? The only place that decides it: every page, route and command shows this.

    `reasons` are {source: circuit | preflight | simulation, code, text}. A check that cannot be completed blocks.
    """
    try:
        return _order_state(Path(project).resolve())
    except Exception as exc:
        return _order_answer("preflight_failed", [{
            "source": "preflight", "code": "order_check_error",
            "text": f"The order check could not be completed ({type(exc).__name__}: {exc})"[:400]}])


# Estimated maximum Z envelopes in mm. X/Y come from the rotated KiCad
# F.Fab outline (or the pad envelope for older generated footprints).
_PACKAGE_HEIGHTS = {
    "soic": 1.75, "sop": 1.75, "tssop": 1.2, "ssop": 2.0, "msop": 1.1,
    "qfn": 1.0, "dfn": 1.0, "lga": 1.0, "qfp": 3.4, "lqfp": 1.6, "tqfp": 1.2,
    "dip": 5.3, "sot223": 1.8, "to252": 2.5, "custom": 2.0,
}


def _finalize_import(project, board_spec):
    parts = {c["name"]: c for c in board_spec["components"] if c["type"] in _PACKAGE_HEIGHTS or "pads" in c}
    spec = easyeda._load_spec(project)
    # Generated boards also arrive through the KiCad importer. Keep the format and record provenance separately.
    spec["source"]["generator"] = "t3-pcb"
    plugs = {p["ref"] for p in spec["connectors"]}
    for item in spec["components"]:
        c = parts.get(item["ref"])
        if not c or item["heightSource"] == "user":
            continue
        height = _PACKAGE_HEIGHTS.get(c["type"], 2.0)
        if c.get("lcsc") == "C2836813":
            height = 0.87
        if c.get("type") == "custom" and item["heightSource"] == "package":
            height = item["height"]
        height = float(c.get("heightMm", height))
        item.update(height=height, heightSource="package" if c["type"] != "custom" or "heightMm" in c
                    else item["heightSource"], keepout=height >= 2 or item["ref"] in plugs)
        if item["heightSource"] != "default":
            warning = f"{item['ref']}: height unknown, 2.0 mm assumed"
            spec["warnings"] = [w for w in spec["warnings"] if w != warning]
    easyeda._write_spec(project, easyeda.validate_spec(spec))


def _check_spec_keys(spec):
    """Guard dimensions and routing rules without restricting extension metadata."""
    def check(obj, where, keys):
        if not isinstance(obj, dict):
            return
        for key in keys:
            for alias in (key.lower(), key.removesuffix("Mm"), key.removesuffix("Mm").lower()):
                if alias != key and alias in obj:
                    raise ValueError(f"PCB generation failed: {where}.{alias} is not supported, use {key}")

    if not isinstance(spec, dict):
        raise ValueError("PCB generation failed: expected a JSON object")
    check(spec, "board", ("widthMm", "heightMm", "gridMm", "traceWidthMm", "powerWidthMm", "clearanceMm"))
    if isinstance(spec.get("components"), list):
        for index, part in enumerate(spec["components"]):
            if isinstance(part, dict) and "holeMm" in part:
                key = "diameter" if part.get("type") == "hole" else "drillMm"
                raise ValueError(f"PCB generation failed: components[{index}].holeMm is not supported, use {key}")
    if isinstance(spec.get("traces"), list):
        for index, item in enumerate(spec["traces"]):
            check(item, f"traces[{index}]", ("widthMm",))


def _save_spec(staged: Path, dest: Path, board_name: str):
    """Keep an exact copy when switching designs. Never replace a spec on compiler failure."""
    if dest.is_file():
        previous = dest.read_bytes()
        try:
            old_name = json.loads(previous).get("name", "board")
        except (AttributeError, ValueError):
            old_name = None
        if old_name != board_name:
            backup = dest.with_name(f"{dest.name}.bak-{time.time_ns()}")
            with backup.open("xb") as stream:
                stream.write(previous)
        elif previous == staged.read_bytes():
            return
    staged.replace(dest)


def generate_pcb(
    project: Path,
    *,
    template: str | None = None,
    spec: dict | None = None,
    board_file: Path | None = None,
    enclosure: bool = True,
    simulate: bool = True,
    force_enclosure: bool = False,
) -> dict:
    """Compile a board spec into JLCPCB Gerber ZIP + BOM + CPL + KiCad + SVGs + SPICE + Enclosure."""
    proj = Path(project).resolve()
    if template is None:
        # Studio explicitly passes the chosen template after its replacement confirmation.
        # Refuse an implicit template before touching even the previous preflight result.
        if spec is None and board_file is None and not force_enclosure:
            existing = easyeda._load_spec(proj)
            if existing and existing["source"].get("generator") != "t3-pcb":
                raise ValueError(
                    "Refusing to replace an imported pcb_spec.json with the default template. "
                    "Run `t3build easyeda enclosure <project>` to keep this board. "
                    "To replace it, choose --template or --spec-file, or pass --force."
                )
        template = "pwm_motor_controller"
    proj.mkdir(parents=True, exist_ok=True)
    mfg_dir = proj / "pcb_mfg"
    mfg_dir.mkdir(parents=True, exist_ok=True)

    # Invalidate a prior pass before any operation that could fail.
    (mfg_dir / "preflight.json").unlink(missing_ok=True)
    binary = ensure_t3_pcb()
    if board_file is not None:
        input_path = Path(board_file).resolve()
        if input_path.suffix.lower() != ".json":
            raise ValueError("Use a JSON board specification with --spec-file")
        source_text = input_path.read_text(encoding="utf-8")
        try:
            board_spec = json.loads(source_text)
        except ValueError as exc:
            raise ValueError(f"PCB generation failed: {exc}") from exc
    else:
        board_spec = spec if spec is not None else BOARD_TEMPLATES.get(template)
        if board_spec is None:
            raise ValueError(f"Unknown board template {template!r}. Available: {', '.join(BOARD_TEMPLATES)}")
        source_text = json.dumps(board_spec, indent=2)

    _check_spec_keys(board_spec)
    with tempfile.TemporaryDirectory(dir=mfg_dir, prefix=".spec-") as tmp:
        staged = Path(tmp) / "board_spec.json"
        staged.write_text(source_text, encoding="utf-8")
        proc = subprocess.run(
            [str(binary), str(staged), str(mfg_dir)],
            capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=90, check=False,
        )
        if proc.returncode != 0:
            detail = (proc.stderr or proc.stdout).strip().splitlines()[-8:]
            raise ValueError("PCB generation failed: " + " | ".join(detail))
        raw = json.loads(proc.stdout)
        if raw.get("ok") is not True or raw.get("engine") != ENGINE:
            raise ValueError("Invalid t3-pcb response")
        _save_spec(staged, mfg_dir / "board_spec.json", raw["board"])
    files = raw.get("files") or {}
    _finish_csv(files, board_spec)

    # Package JLCPCB-ready gerbers.zip + complete jlcpcb_order_pack.zip!
    gerber_files = [Path(p) for p in files.get("gerberFiles") or [] if Path(p).is_file()]
    gerber_zip = mfg_dir / "gerbers.zip"
    with zipfile.ZipFile(gerber_zip, "w", zipfile.ZIP_DEFLATED) as zf:
        for gf in gerber_files:
            zf.write(gf, arcname=gf.name)
    files["gerbersZip"] = str(gerber_zip)

    order_zip = mfg_dir / "jlcpcb_order_pack.zip"
    with zipfile.ZipFile(order_zip, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.write(gerber_zip, arcname="gerbers.zip")
        for key in ("bomCsv", "cplCsv", "kicadPcb", "kicadSch", "kicadPro", "pcbSvg", "schematicSvg"):
            fp = files.get(key)
            if fp and Path(fp).is_file():
                zf.write(fp, arcname=Path(fp).name)
        for library in files["kicadLibraries"]:
            zf.write(library, arcname=Path(library).relative_to(mfg_dir / "kicad"))
    files["jlcpcbOrderPack"] = str(order_zip)

    report = preflight(proj)
    files["preflight"] = str(mfg_dir / "preflight.json")

    # Copy previews to project root for instant Studio artifact serving
    for key, dest_name in (("pcbSvg", "pcb_layout.svg"), ("schematicSvg", "schematic.svg")):
        fp = files.get(key)
        if fp and Path(fp).is_file():
            shutil.copyfile(fp, proj / dest_name)

    # Chain straight into T3 Build ECAD -> MCAD (import .kicad_pcb -> pcb_spec.json -> auto-enclosure!)
    import_result = None
    enclosure_result = None
    enclosure_skipped = None
    kpcb = files.get("kicadPcb")
    if kpcb and Path(kpcb).is_file():
        import_result = easyeda.import_pcb(proj, Path(kpcb))
        _finalize_import(proj, board_spec)
        if enclosure:
            design = proj / "design.py"
            if (design.exists() or design.is_symlink()) and not force_enclosure:
                enclosure_skipped = "design.py exists (pass --force to replace)"
            else:
                enclosure_result = easyeda.scaffold_enclosure(proj, force=force_enclosure)

    # Chain straight into ngspice 47 power-tree simulation!
    sim_result = None
    if simulate and circuit_mod.find_ngspice() and import_result:
        try:
            sim_result = circuit_mod.simulate_pcb_power_tree(proj)
        except Exception as exc:
            sim_result = {"ok": False, "error": str(exc)}

    return {
        "ok": True,
        "packReady": report["packReady"],
        "preflightIssues": report["issues"],
        "dnpParts": report["dnpParts"],
        "unverifiedParts": report["unverifiedParts"],
        "engine": raw["engine"],
        **{key: raw[key] for key in ("version", "gridMm", "clearanceMm", "routingMs", "nets", "traces")},
        "vias": raw["vias"],
        "elapsedMs": raw["elapsedMs"],
        "board": raw.get("board"),
        "sizeMm": raw.get("sizeMm"),
        "components": raw.get("components"),
        "routedTraces": raw.get("routedTraces"),
        "drcWarnings": raw.get("drcWarnings", []),
        "files": files,
        "imported": bool(import_result and import_result.get("ok")),
        "enclosure": enclosure_result,
        **({"enclosureSkipped": enclosure_skipped} if enclosure_skipped else {}),
        "circuitSim": {key: sim_result.get(key) for key in ("ok", "verdict", "metrics", "checks", "error")
                       if key in sim_result} if isinstance(sim_result, dict) else None,
        "order": order_state(proj),
    }


def mfg_summary(project: Path) -> dict:
    """Summarize any generated JLCPCB/KiCad manufacturing files in <project>/pcb_mfg."""
    proj = Path(project).resolve()
    mfg = proj / "pcb_mfg"
    files = {}
    candidates = {
        "jlcpcbOrderPack": ("pcb_mfg/jlcpcb_order_pack.zip", "JLCPCB Complete Order Pack (Gerbers + BOM + CPL + KiCad)"),
        "gerbersZip": ("pcb_mfg/gerbers.zip", "Gerber & Excellon Drill Files (ZIP)"),
        "bomCsv": ("pcb_mfg/bom_jlcpcb.csv", "JLCPCB Bill of Materials (CSV)"),
        "cplCsv": ("pcb_mfg/cpl_jlcpcb.csv", "JLCPCB Pick & Place CPL (CSV)"),
        "pcbSvg": ("pcb_layout.svg", "PCB Copper Layout Preview (SVG)"),
        "schematicSvg": ("schematic.svg", "Circuit Schematic (SVG)"),
    }
    for key, (rel, label) in candidates.items():
        p = proj / rel
        if p.is_file():
            files[key] = {"name": rel, "url": f"/artifact/{rel}", "bytes": p.stat().st_size, "label": label}
    kicad_dir = mfg / "kicad"
    if kicad_dir.is_dir():
        for ext, key, label in (
            (".kicad_pcb", "kicadPcb", "KiCad PCB Layout (.kicad_pcb)"),
            (".kicad_sch", "kicadSch", "KiCad Schematic (.kicad_sch)"),
            (".kicad_pro", "kicadPro", "KiCad Project (.kicad_pro)"),
        ):
            found = sorted(kicad_dir.glob(f"*{ext}"), key=lambda p: p.stat().st_mtime_ns, reverse=True)
            if found:
                rel = found[0].relative_to(proj).as_posix()
                files[key] = {"name": rel, "url": f"/artifact/{rel}", "bytes": found[0].stat().st_size, "label": label}
    engine = status()
    ready, issues = _read_preflight(mfg) if mfg.is_dir() else (False, [])
    return {
        "packReady": ready,
        "preflightIssues": issues,
        "available": engine["available"],
        "generated": bool(files.get("jlcpcbOrderPack") or files.get("gerbersZip")),
        "files": files,
        "templates": engine["templates"],
    }


def main(argv: list[str]) -> dict:
    """CLI entrypoint for `t3build pcb <status|generate> ...`."""
    import argparse

    parser = argparse.ArgumentParser(prog="t3build pcb", description="Code-to-PCB manufacturing pack generator")
    sub = parser.add_subparsers(dest="sub", required=True)
    s = sub.add_parser("status", help="Check t3-pcb engine and list PCB templates")
    s.add_argument("project", type=Path, nargs="?")

    g = sub.add_parser("generate", help="Generate autorouted PCB (Gerbers, JLCPCB BOM/CPL, KiCad, SVG, SPICE, enclosure)")
    g.add_argument("project", type=Path)
    g.add_argument("--template", choices=sorted(BOARD_TEMPLATES), help="Board template (default: pwm_motor_controller)")
    g.add_argument("--spec-file", type=Path, help="JSON board specification file")
    g.add_argument("--board-file", type=Path, help="JSON board specification file (alias)")
    g.add_argument("--no-enclosure", action="store_true", help="Do not scaffold CadQuery enclosure")
    g.add_argument("--no-simulate", action="store_true", help="Skip ngspice power-tree simulation")
    g.add_argument("--force", action="store_true", help="Allow replacing an imported board and existing enclosure design.py")

    args = parser.parse_args(argv)
    if args.sub == "status":
        res = status()
        if args.project:
            res["project"] = mfg_summary(args.project)
            res["order"] = order_state(args.project)
        return res
    spec = None
    if args.spec_file:
        spec = json.loads(args.spec_file.read_text(encoding="utf-8"))
    return generate_pcb(
        args.project,
        template=args.template,
        spec=spec,
        board_file=args.board_file,
        enclosure=not args.no_enclosure,
        simulate=not args.no_simulate,
        force_enclosure=args.force,
    )
