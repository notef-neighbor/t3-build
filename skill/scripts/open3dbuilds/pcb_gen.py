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
import zipfile
from pathlib import Path

from . import circuit as circuit_mod
from . import easyeda

SOURCE = Path(__file__).resolve().parents[1] / "t3_pcb"
EXE = "t3-pcb.exe" if os.name == "nt" else "t3-pcb"
LOCAL_BIN = Path.home() / ".local" / "bin" / EXE
CACHE_BIN = Path.home() / ".cache" / "open3dbuilds" / "t3-pcb" / EXE
VERSION = "t3-pcb 0.1.0 (pure-rust)"
ENGINE = "t3-pcb (rust)"

# Ready-to-manufacture real-part reference board templates (with real LCSC/JLCPCB part numbers!)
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
                    cmd = [cargo, "build", "--release", "--offline", "--locked", "--target-dir", tmp,
                           "--manifest-path", str(SOURCE / "Cargo.toml")]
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
_HEADER_PINS = {"C124375": 2, "C492401": 2, "C124378": 4, "C124381": 8, "C2337": 40}
_PACK_INPUTS = ("bom_jlcpcb.csv", "cpl_jlcpcb.csv", "circuit.json", "gerbers.zip", "jlcpcb_order_pack.zip")


_GERBER_FILES = {
    "F_Cu.gbr", "B_Cu.gbr", "F_Mask.gbr", "B_Mask.gbr", "F_Paste.gbr", "B_Paste.gbr",
    "F_SilkScreen.gbr", "B_SilkScreen.gbr", "Edge_Cuts.gbr", "F_Fab.gbr",
    "drill-L1-L2.drl", "drill_npth.drl", "Gerber_job.gbrjob",
}
_PACK_INPUTS += tuple("gerbers/" + name for name in sorted(_GERBER_FILES))


def _pack_mtimes(mfg: Path) -> dict:
    return {name: (mfg / name).stat().st_mtime_ns for name in _PACK_INPUTS}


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


def _rail(label):
    name = label.strip().upper().removeprefix("+")
    if name in {"GND", "AGND", "DGND", "PGND", "VSS", "0V"}:
        return 0
    if name in {"VCC", "VDD", "VIN", "VBUS", "VBAT"}:
        return "supply"
    if re.fullmatch(r"[0-9]+(?:\.[0-9]+V|V[0-9]*)", name):
        voltage = float(name.removesuffix("V").replace("V", "."))
        if voltage > 0 and math.isfinite(voltage):
            return voltage
    return None


def _check_rails(records, issues):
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
                groups[root(pin)].append((role, f"{pin} ({label})"))
    for pins in groups.values():
        roles = {role for role, _ in pins}
        if (0 in roles and len(roles) > 1) or len(roles - {"supply"}) > 1:
            issues.append("Power rail short: " + ", ".join(pin for _, pin in pins))


def _part_value(value, kind):
    # Preserve SI case (milli vs mega), but accept e.g. 10 kΩ, 10K and 10000.
    text = re.sub(r"\s+", "", str(value)).replace("µ", "u").replace("μ", "u")
    unit = {"resistor": r"(?:[rRΩΩ]|[Oo][Hh][Mm][Ss]?)?", "capacitor": "[fF]?"}.get(kind, "")
    match = re.fullmatch(r"(\d+(?:\.\d+)?)([pnumkKMG]?)" + unit, text)
    if match:
        power = {"": 0, "p": -12, "n": -9, "u": -6, "m": -3, "k": 3, "K": 3, "M": 6, "G": 9}
        return Decimal(match[1]).scaleb(power[match[2]])
    return text.casefold()


def _check_supplier_parts(rows, records, issues):
    components = {x["name"]: x for x in records if x.get("type") == "source_component"}
    groups = defaultdict(dict)
    for row in rows:
        code = (row.get("JLCPCB Part #") or "").strip()
        if not code:
            continue
        for ref in re.split(r"[,;\s]+", (row.get("Designator") or "").strip()):
            part = components.get(ref, {})
            prefix = re.split(r"[\d_]", ref, 1)[0].upper()
            kind = part.get("ftype") or prefix
            # A switch and a jack may both deliberately use identical headers.
            # Compare declared kinds first, plus passive designators when present.
            groups[code][ref] = {
                "kind": (kind, row.get("Comment"), prefix if prefix in ("R", "C", "L") else ""),
                "value": (_part_value(row.get("Value"), kind), _part_value(part.get("value"), kind)),
                "package": tuple(re.sub(r"[-\s]", "", str(v)).casefold()
                                 for v in (row.get("Footprint"), part.get("footprint"))),
                "pin count": part.get("pin_count"),
            }
    for code, parts in groups.items():
        fields = [key for key in next(iter(parts.values()))
                  if len({part[key] for part in parts.values()}) > 1]
        if fields:
            issues.append(f"LCSC {code}: conflicting {', '.join(fields)} for {', '.join(parts)}")


def preflight(project: Path) -> dict:
    """Validate the actual manufacturing files, including the copies inside the order pack."""
    mfg = Path(project) / "pcb_mfg"
    mfg.mkdir(parents=True, exist_ok=True)
    issues = []
    parts = {}
    bom_rows = []
    try:
        with (mfg / "bom_jlcpcb.csv").open(encoding="utf-8-sig", newline="") as f:
            bom_rows = list(csv.DictReader(f, strict=True))
            for row in bom_rows:
                refs = (row.get("Designator") or "").strip()
                code = (row.get("JLCPCB Part #") or "").strip()
                if not refs or not re.fullmatch(r"C[0-9]+", code):
                    issues.append(f"BOM {refs or '(unnamed)'}: missing or invalid JLCPCB Part #")
                for ref in re.split(r"[,;\s]+", refs):
                    if ref in parts:
                        issues.append(f"Duplicate BOM designator: {ref}")
                    parts[ref] = code
        if not parts:
            issues.append("Empty BOM")
    except (OSError, ValueError, csv.Error) as exc:
        issues.append(f"Invalid BOM: {exc}")

    placements = []
    try:
        with (mfg / "cpl_jlcpcb.csv").open(encoding="utf-8-sig", newline="") as f:
            placements = list(csv.DictReader(f, strict=True))
        if Counter(row["Designator"] for row in placements) != Counter(parts.keys()):
            issues.append("CPL designators differ from BOM")
    except (OSError, ValueError, KeyError, csv.Error) as exc:
        issues.append(f"Invalid CPL: {exc}")

    try:
        records = json.loads((mfg / "circuit.json").read_text(encoding="utf-8"))
        if not isinstance(records, list) or not all(isinstance(x, dict) for x in records):
            raise ValueError("expected an array of circuit elements")
        _check_placements(placements, records, issues)
        _check_rails(records, issues)
        _check_supplier_parts(bom_rows, records, issues)
        pins = _HEADER_PINS.copy()
        if Counter(x["name"] for x in records if x.get("type") == "source_component") != Counter(parts.keys()):
            issues.append("BOM designators differ from circuit")
        connections = Counter(tuple(sorted(x["connected_source_port_ids"])) for x in records if x.get("type") == "source_trace")
        routed = Counter()
        routed_ports = set()
        ports = {x["pcb_port_id"] for x in records if x.get("type") == "pcb_port"}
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
            code = parts.get(ref)
            if not code:
                issues.append(f"{ref}: missing BOM part")
                continue
            supplied = (x.get("supplier_part_numbers") or {}).get("jlcpcb")
            if supplied and code not in supplied:
                issues.append(f"{ref}: BOM {code} differs from circuit part")
            if x.get("ftype") == "simple_pin_header":
                count = x.get("pin_count")
                if not count or pins.setdefault(code, count) != count:
                    issues.append(f"{ref}: pinCount {count} conflicts with {code} ({pins.get(code)} pins)")
        if not routed:
            issues.append("No routed PCB traces")
        elif routed != connections:
            issues.append("Routed traces differ from specified connections")
        if not ports:
            issues.append("No PCB ports")
        elif ports - routed_ports:
            issues.append("Unrouted PCB ports: " + ", ".join(sorted(ports - routed_ports)))
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
        issues.append(f"Invalid circuit.json: {exc}")

    hashes = {}
    mtimes = {}
    try:
        mtimes = _pack_mtimes(mfg)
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

    report = {"version": 3, "ok": not issues, "packReady": not issues, "issues": issues, "sha256": hashes, "mtimeNs": mtimes}
    (mfg / "preflight.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


def _read_preflight(mfg: Path) -> tuple[bool, list]:
    try:
        report = json.loads((mfg / "preflight.json").read_text(encoding="utf-8"))
        if not isinstance(report, dict) or not isinstance(report.get("issues"), list):
            raise ValueError("Invalid preflight report")
        if report["issues"] or report.get("ok") is not True or report.get("packReady") is not True:
            return False, report["issues"] or ["Preflight failed"]
        if report.get("mtimeNs") != _pack_mtimes(mfg) or report.get("sha256") != _pack_hashes(mfg):
            return False, ["Manufacturing files changed since preflight"]
        if report.get("version") != 3:
            # Old reports predate placement or electrical checks. Validate matching files without changing them.
            records = json.loads((mfg / "circuit.json").read_text(encoding="utf-8"))
            issues = []
            with (mfg / "cpl_jlcpcb.csv").open(encoding="utf-8-sig", newline="") as stream:
                _check_placements(csv.DictReader(stream, strict=True), records, issues)
            _check_rails(records, issues)
            with (mfg / "bom_jlcpcb.csv").open(encoding="utf-8-sig", newline="") as stream:
                _check_supplier_parts(csv.DictReader(stream, strict=True), records, issues)
            return not issues, issues
        return True, []
    except (OSError, ValueError, KeyError, TypeError, AttributeError, csv.Error):
        return False, ["Missing or invalid preflight report or manufacturing files"]


def generate_pcb(
    project: Path,
    *,
    template: str = "pwm_motor_controller",
    spec: dict | None = None,
    board_file: Path | None = None,
    enclosure: bool = True,
    simulate: bool = True,
    force_enclosure: bool = False,
) -> dict:
    """Compile a board spec into JLCPCB Gerber ZIP + BOM + CPL + KiCad + SVGs + SPICE + Enclosure."""
    proj = Path(project).resolve()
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
    else:
        board_spec = spec if spec is not None else BOARD_TEMPLATES.get(template)
        if board_spec is None:
            raise ValueError(f"Unknown board template {template!r}. Available: {', '.join(BOARD_TEMPLATES)}")
        input_path = mfg_dir / "board_spec.json"
        input_path.write_text(json.dumps(board_spec, indent=2), encoding="utf-8")

    proc = subprocess.run(
        [str(binary), str(input_path), str(mfg_dir)],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=90,
        check=False,
    )
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout).strip().splitlines()[-8:]
        raise ValueError("PCB generation failed: " + " | ".join(detail))

    raw = json.loads(proc.stdout)
    if raw.get("ok") is not True or raw.get("engine") != ENGINE:
        raise ValueError("Invalid t3-pcb response")
    files = raw.get("files") or {}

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
    kpcb = files.get("kicadPcb")
    if kpcb and Path(kpcb).is_file():
        import_result = easyeda.import_pcb(proj, Path(kpcb))
        if enclosure:
            enclosure_result = easyeda.scaffold_enclosure(proj, force=force_enclosure)

    # Chain straight into ngspice 47 power-tree simulation!
    sim_result = None
    if simulate and circuit_mod.find_ngspice() and import_result:
        try:
            sim_result = circuit_mod.simulate_pcb_power_tree(proj, supply_v=5.0)
        except Exception as exc:
            sim_result = {"ok": False, "error": str(exc)}

    return {
        "ok": True,
        "packReady": report["packReady"],
        "preflightIssues": report["issues"],
        "engine": raw["engine"],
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
        "circuitSim": {"ok": sim_result.get("ok"), "verdict": sim_result.get("verdict"), "metrics": sim_result.get("metrics")} if isinstance(sim_result, dict) else None,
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
    g.add_argument("--template", default="pwm_motor_controller", choices=sorted(BOARD_TEMPLATES))
    g.add_argument("--spec-file", type=Path, help="JSON board specification file")
    g.add_argument("--board-file", type=Path, help="JSON board specification file (alias)")
    g.add_argument("--no-enclosure", action="store_true", help="Do not scaffold CadQuery enclosure")
    g.add_argument("--no-simulate", action="store_true", help="Skip ngspice power-tree simulation")
    g.add_argument("--force", action="store_true", help="Replace existing design.py with auto-generated enclosure")

    args = parser.parse_args(argv)
    if args.sub == "status":
        res = status()
        if args.project:
            res["project"] = mfg_summary(args.project)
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
