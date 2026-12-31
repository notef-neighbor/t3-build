"""Real SPICE electronic circuit simulation (ngspice) + MuJoCo 4.2 mechatronics co-simulation.

Supports four workflows in T3 Build:
1. Real-part electro-mechanical motor driver simulation (USB-C / LiPo supply, AO3400 / IRLZ44N MOSFET
   PWM stage, 1N5819 flyback diode, N20 / 130 / 370 DC motor R-L-back-EMF model) with thermal,
   overcurrent, and flyback checks + direct steady-state RPM & torque output for MuJoCo 4.2 Live.
2. Power-tree SPICE simulation of the project's board: from its own netlist for boards generated
   here, otherwise a generic model from part names that never passes.
3. Custom SPICE netlist evaluation (`inputs/circuit.cir`) returning multi-channel waveforms.
4. Gadget rail, LED, and GPIO transient checks for firmware feedback.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
from collections.abc import Sequence
from pathlib import Path

from . import easyeda

# Representative geared motor models in SI units. Verify against the actual motor before use.
MOTOR_PRESETS: dict[str, dict] = {
    "n20_6v": {
        "id": "n20_6v",
        "label": "N20 6V Micro Gearmotor (100:1)",
        "ratedV": 6.0,
        "raOhm": 8.2,
        "laMh": 1.8,
        "noLoadRpm": 103.0,
        "gearRatio": 100.0,
        # Ideal constants referred to the geared output. Allow for friction
        # (42 mA no-load current) and losses through the multi-stage gearbox.
        "ktNmPerA": 0.525,
        "keVPerRadS": 0.525,
        "gearEfficiency": 0.30,
        "noLoadA": 0.042,
        "stallA": 0.732,
        "driverPart": "AO3400A NMOS + 1N5819 Schottky",
        "rdsOnOhm": 0.048,
        "maxDriverMw": 600.0,
        "vdsMaxV": 30.0,
    },
    "dc130_5v": {
        "id": "dc130_5v",
        "label": "FA-130 5V Hobby DC Motor (10:1)",
        "ratedV": 5.0,
        "raOhm": 4.2,
        "laMh": 0.9,
        "noLoadRpm": 280.0,
        "gearRatio": 10.0,
        "ktNmPerA": 0.042,
        "keVPerRadS": 0.155,
        "stallA": 1.19,
        "driverPart": "AO3400A NMOS + 1N5819 Schottky",
        "rdsOnOhm": 0.048,
        "maxDriverMw": 800.0,
        "vdsMaxV": 30.0,
    },
    "ga370_12v": {
        "id": "ga370_12v",
        "label": "JGA25-370 12V High-Torque Gearmotor",
        "ratedV": 12.0,
        "raOhm": 8.6,
        "laMh": 3.4,
        "noLoadRpm": 95.0,
        "gearRatio": 75.0,
        "ktNmPerA": 0.62,
        "keVPerRadS": 1.10,
        "stallA": 1.40,
        "driverPart": "IRLZ44N Logic MOSFET + SS34",
        "rdsOnOhm": 0.025,
        "maxDriverMw": 1500.0,
        "vdsMaxV": 55.0,
    },
}

MAX_NETLIST_CHARS = 128 * 1024
LAST_FILE = "circuit_sim.json"  # the last run of any kind
POWER_FILE = "pcb_mfg/power.json"  # the last nominal run of the board: the evidence of pcb_gen.order_state
MAX_POINTS = 180


def find_ngspice() -> str | None:
    """Locate the native ngspice binary."""
    env = os.environ.get("NGSPICE_BIN")
    if env and Path(env).is_file():
        return env
    for candidate in (
        shutil.which("ngspice"),
        "/opt/homebrew/bin/ngspice",
        "/usr/local/bin/ngspice",
        "/usr/bin/ngspice",
    ):
        if candidate and Path(candidate).is_file():
            return str(candidate)
    return None


def ngspice_version(binary: str | None = None) -> str | None:
    bin_path = binary or find_ngspice()
    if not bin_path:
        return None
    try:
        out = subprocess.run(
            [bin_path, "-v"],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
        text = (out.stdout + "\n" + out.stderr).strip()
        m = re.search(r"ngspice[-\s]+([0-9]+(?:\.[0-9]+)*)", text, re.I)
        return f"ngspice {m.group(1)}" if m else "ngspice"
    except OSError:
        return None


def status(project: Path | None = None) -> dict:
    bin_path = find_ngspice()
    ver = ngspice_version(bin_path) if bin_path else None
    result: dict = {
        "ok": True,
        "available": bin_path is not None,
        "engine": ver,
        "binary": bin_path,
        "presets": [
            {"id": p["id"], "label": p["label"], "ratedV": p["ratedV"], "driverPart": p["driverPart"]}
            for p in MOTOR_PRESETS.values()
        ],
    }
    if project is not None:
        proj = Path(project)
        saved = load_result(proj)
        if saved:
            result["lastSim"] = saved
        try:
            board = board_result(proj)
        except ValueError:
            board = None  # pcb_gen.order_state reports the damaged file
        if board:
            result["boardSim"] = board
        cir = proj / "inputs" / "circuit.cir"
        if cir.is_file():
            text = cir.read_text(encoding="utf-8", errors="replace")
            if len(text) <= MAX_NETLIST_CHARS:
                result["netlist"] = text
    return result


def _reject_constant(name: str):
    raise ValueError(f"{name} is not valid JSON")


def _finite(name: str, value, low: float, high: float) -> float:
    number = float(value)
    if not math.isfinite(number) or not low <= number <= high:
        raise ValueError(f"{name} must be a number between {low:g} and {high:g}, got {value}")
    return number


def _read_result(path: Path) -> dict | None:
    """A saved simulation, None without one. A damaged file raises ValueError."""
    try:
        text = path.read_text(encoding="utf-8")
    except (FileNotFoundError, NotADirectoryError):
        return None
    except OSError as exc:
        raise ValueError(f"Cannot read {path.name}: {exc}") from exc
    # Studio's JSON.parse rejects NaN and Infinity, so such a file counts as damaged.
    data = json.loads(text, parse_constant=_reject_constant)
    if not isinstance(data, dict):
        raise ValueError(f"{path.name} is not a simulation result")
    return data


def load_result(project: Path) -> dict | None:
    """The simulation that ran last, of any kind."""
    try:
        return _read_result(Path(project) / LAST_FILE)
    except ValueError:
        return None


def board_result(project: Path) -> dict | None:
    """The simulation of the project's board under nominal conditions, whatever ran after it."""
    found = _read_result(Path(project) / POWER_FILE)
    if found is None:
        found = _read_result(Path(project) / LAST_FILE)  # projects from before power.json
        if found is not None and (found.get("kind") != "pcb_power" or found.get("nominal") is False):
            return None
    return found


def _save_result(project: Path, result: dict, *, filename=LAST_FILE) -> Path:
    text = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
    out = Path(project) / filename
    easyeda._write(out, text)
    return out


def _save_last(project: Path, result: dict) -> None:
    """Save the run that the Circuit tab shows. Only a nominal run of the board also becomes its order evidence."""
    power = Path(project) / POWER_FILE
    if power.parent.is_dir():
        keep = None
        if not power.exists():
            try:
                keep = board_result(project)  # an older project has its only board result in the file replaced below
            except ValueError:
                pass
        if result["kind"] == "pcb_power" and result["nominal"]:
            before = keep
            if power.exists():
                try:
                    before = _read_result(power)
                except ValueError:
                    before = None
            # A run without the netlist of the pack must not replace evidence that has it, or that is of another board.
            if result["boardSha256"] or before is None or (
                    not before.get("boardSha256") and before.get("board") == result["board"]):
                keep = result
        if keep is not None:
            _save_result(project, keep, filename=POWER_FILE)
    _save_result(project, result)


def _downsample(rows: list[list[float]], limit: int = MAX_POINTS) -> list[list[float]]:
    if len(rows) <= limit:
        return rows
    step = (len(rows) - 1) / (limit - 1)
    return [rows[round(i * step)] for i in range(limit)]


def _parse_wrdata(path: Path) -> list[list[float]]:
    """Parse ngspice `wrdata` whitespace table (alternating time, val pairs per signal)."""
    rows: list[list[float]] = []
    if not path.is_file():
        return rows
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        parts = line.split()
        if len(parts) < 2:
            continue
        try:
            nums = [float(x) for x in parts]
        except ValueError:
            continue
        if all(math.isfinite(x) for x in nums):
            rows.append(nums)
    return rows


def _run_ngspice(netlist: str, wrdata_file: Path, timeout_s: float = 15.0) -> tuple[list[list[float]], str]:
    binary = find_ngspice()
    if not binary:
        raise ValueError("ngspice is not installed. Install with: brew install ngspice")
    cir_path = wrdata_file.parent / "sim.cir"
    cir_path.write_text(netlist, encoding="utf-8")
    proc = subprocess.run(
        [str(Path(binary).absolute()), "-b", cir_path.name],
        cwd=cir_path.parent,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout_s,
        check=False,
    )
    log = (proc.stdout + "\n" + proc.stderr).strip()
    rows = _parse_wrdata(wrdata_file)
    if not rows:
        err_lines = [l.strip() for l in log.splitlines() if re.search(r"error|fatal|abort|singular", l, re.I)]
        detail = "; ".join(err_lines[:4]) if err_lines else f"ngspice exited with code {proc.returncode}"
        raise ValueError(f"SPICE simulation failed: {detail}")
    return rows, log


def _time_average(times: Sequence[float], values: Sequence[float], start: float) -> float:
    """Trapezoidal average on adaptive SPICE timesteps, clipping the first interval."""
    area = 0.0
    for i in range(1, len(times)):
        left, right = times[i - 1], times[i]
        if right <= start or right <= left:
            continue
        dt = right - max(left, start)
        v1 = values[i]
        v0 = v1 + (values[i - 1] - v1) * dt / (right - left)
        area += dt * (v0 + v1) / 2
    return area / (times[-1] - max(times[0], start))


def simulate_motor_driver(
    project: Path | None = None,
    *,
    preset: str = "n20_6v",
    supply_v: float | None = None,
    pwm_duty: float = 75.0,
    pwm_freq_hz: float = 2000.0,
    load_torque_mnm: float = 18.0,
    current_limit_ma: float = 1500.0,
    flyback_diode: bool = True,
    duration_ms: float = 3.0,
) -> dict:
    """Run a real ngspice transient simulation of a PWM MOSFET DC motor driver circuit.

    Computes real electrical waveforms (V_gate, V_drain, I_motor, P_fet) and coupled mechanical
    steady-state RPM & torque for driving MuJoCo 4.2 Live.
    """
    spec = MOTOR_PRESETS.get(preset)
    if spec is None:
        raise ValueError(f"Unknown motor preset {preset!r}. Choose from: {', '.join(MOTOR_PRESETS)}")

    v_sup = _finite("supply_v", supply_v if supply_v is not None else spec["ratedV"], 1.8, 36.0)
    duty = _finite("pwm_duty", pwm_duty, 0.0, 100.0)
    freq = max(200.0, min(50000.0, _finite("pwm_freq_hz", pwm_freq_hz, 0.0, 1e9)))
    load_nm = _finite("load_torque_mnm", load_torque_mnm, 0.0, 10000.0) / 1000.0
    limit_ma = max(50.0, _finite("current_limit_ma", current_limit_ma, 0.0, 1e9))
    dur_ms = max(2.0, min(200.0, _finite("duration_ms", duration_ms, 0.0, 1e9)))

    ra = spec["raOhm"]
    la_h = spec["laMh"] * 1e-3
    rds = spec["rdsOnOhm"]
    ke = spec["keVPerRadS"]
    # Older presets already specify effective output Kt.
    kt = spec["ktNmPerA"] * spec.get("gearEfficiency", 1.0)
    friction_a = spec.get("noLoadA", 0.0)
    i_req = friction_a + load_nm / kt
    period_s = 1.0 / freq
    # Allow transient settling and measure a whole number of PWM periods.
    dur_ms = max(dur_ms, 2 * period_s * 1000, 16 * la_h / ra * 1000)
    cycles = max(1, int(dur_ms * 1e-3 / (2 * period_s)))
    start = dur_ms * 1e-3 - cycles * period_s
    pw_s = period_s * (duty / 100.0)
    tr_s = min(period_s * 0.005, 1e-6)
    t_step = min(period_s / 40.0, dur_ms * 1e-3 / 400.0)

    # Gate drive: 0 V at 0% duty, steady 5 V at 100% duty, crisp PWM pulse otherwise
    if duty <= 0.1:
        gate_src = "Vgate gate 0 DC 0"
    elif duty >= 99.9:
        gate_src = "Vgate gate 0 DC 5"
    else:
        gate_src = f"Vgate gate 0 PULSE(0 5 0 {tr_s:.3e} {tr_s:.3e} {pw_s:.6e} {period_s:.6e})"

    diode_line = "Dfly drain vcc D_SCHOTTKY" if flyback_diode else "* Flyback diode intentionally omitted!"

    def run_at(v_bemf: float, wr_path: Path):
        # Clean SPICE netlist using real MOSFET switch model (Ron = Rds_on) + Schottky flyback + shunt
        netlist = f"""* T3 Build Motor Driver SPICE Simulation — {spec['label']}
* Supply: {v_sup:.2f} V | PWM: {duty:.1f}% @ {freq:.0f} Hz | Load: {load_torque_mnm:.1f} mN·m
Vsup vbus 0 DC {v_sup:.4f}
Rbus vbus vcc 0.08
Cbulk vcc 0 100u IC={v_sup:.4f}

* Motor Armature: Ra={ra} Ohm, La={spec['laMh']} mH, Back-EMF={v_bemf:.3f} V
Rsense vcc winding 0.05
Rarm winding m_mid {ra:.4f}
Larm m_mid m_emf {la_h:.6e} IC=0
Vbemf m_emf drain DC {v_bemf:.8f}

* Low-Side Power MOSFET Driver ({spec['driverPart']}, Rds_on={rds*1000:.0f} mOhm)
{gate_src}
Rgate gate g_int 22
Sdrv drain source g_int 0 SW_MOS
Vfet source 0 0
{diode_line}

.model SW_MOS SW(Vt=2.2 Vh=0.2 Ron={rds:.4f} Roff=1e6)
.model D_SCHOTTKY D(Is=1e-5 N=1.05 Rs=0.06 Cjo=80p BV=40)

.control
set wr_singlescale
set wr_vecnames
tran {t_step:.4e} {dur_ms*1e-3:.6e} 0 {t_step:.4e} uic
wrdata {wr_path.name} v(vcc) v(drain) v(vcc,winding) v(g_int) i(Vfet) i(Vsup)
quit
.endc
.end
"""
        wr_path.unlink(missing_ok=True)
        rows, _ = _run_ngspice(netlist, wr_path)
        if len(rows[-1]) != 7 or rows[-1][0] < dur_ms * 0.999e-3:
            raise ValueError("Incomplete motor transient")
        times = [r[0] for r in rows]
        winding_ma = [r[3] / 0.05 * 1000 for r in rows]
        return netlist, rows, times, winding_ma, _time_average(times, winding_ma, start)

    # Solve the mechanical operating point against measured winding current.
    # A linear duty*V estimate alone misses diode loss and discontinuous conduction.
    lo, hi = 0.0, v_sup
    v_bemf = max(0.0, v_sup * duty / 100 - i_req * (ra + 0.05 + rds + 0.08))
    with tempfile.TemporaryDirectory(prefix="t3build_wr_") as tmp:
        wr_path = Path(tmp) / "wave.dat"
        for iteration in range(16):
            netlist, rows, times, i_motor_ma, avg_i_ma = run_at(v_bemf, wr_path)
            error_a = avg_i_ma / 1000 - i_req
            if abs(error_a) < 0.00002 or (v_bemf == 0 and error_a < 0) or duty <= 0.1:
                break
            if iteration == 15:
                break  # Report the last measured operating point, never an untested guess.
            if error_a > 0:
                lo = v_bemf
            else:
                hi = v_bemf
            estimate = v_bemf + error_a * (ra + 0.05 + rds + 0.08)
            if estimate <= 0 and lo == 0:
                v_bemf = 0.0
            else:
                v_bemf = estimate if lo < estimate < hi else (lo + hi) / 2

    times_ms = [t * 1000 for t in times]
    v_motor = [r[1] - r[3] - r[2] for r in rows]
    v_gate = [r[4] for r in rows]
    peak_i_ma = max(abs(x) for x in i_motor_ma)
    avg_vmotor = _time_average(times, v_motor, start)
    peak_vdrain = max(r[2] for r in rows)
    # Only switch current dissipates MOSFET power. Flyback current stays in the winding.
    avg_pfet_mw = _time_average(times, [r[2] * r[5] * 1000 for r in rows], start)
    avg_input_mw = _time_average(times, [-v_sup * r[6] * 1000 for r in rows], start)
    v_rail_min = min(r[1] for r in rows if r[0] >= start)

    output_torque_mnm = kt * max(0.0, avg_i_ma - friction_a * 1000)
    overcurrent = peak_i_ma > limit_ma * 1.15 or avg_i_ma > limit_ma
    insufficient = output_torque_mnm < load_nm * 1000 * 0.98
    stalled = overcurrent or insufficient or (v_bemf == 0 and load_nm > 0)
    steady_rpm = 0.0 if stalled or duty <= 0.1 else v_bemf / ke * 60 / (2 * math.pi)

    # Engineering safety checks
    checks = []
    if overcurrent:
        checks.append({
            "id": "overcurrent", "status": "fail",
            "label": f"Overcurrent: avg {avg_i_ma:.0f} mA / peak {peak_i_ma:.0f} mA exceeds {limit_ma:.0f} mA limit",
        })
    elif avg_i_ma > limit_ma * 0.8:
        checks.append({
            "id": "current_margin", "status": "warn",
            "label": f"High current draw ({avg_i_ma:.0f} mA, >80% of {limit_ma:.0f} mA supply)",
        })
    else:
        checks.append({
            "id": "current_ok", "status": "pass",
            "label": f"Current within supply budget ({avg_i_ma:.0f} mA / {limit_ma:.0f} mA max)",
        })

    if avg_pfet_mw > spec["maxDriverMw"]:
        checks.append({
            "id": "fet_thermal", "status": "fail",
            "label": f"MOSFET thermal overload: {avg_pfet_mw:.0f} mW > {spec['maxDriverMw']:.0f} mW rated",
        })
    elif avg_pfet_mw > spec["maxDriverMw"] * 0.65:
        checks.append({
            "id": "fet_warm", "status": "warn",
            "label": f"MOSFET warm ({avg_pfet_mw:.0f} mW dissipation — add copper pour)",
        })
    else:
        checks.append({
            "id": "fet_ok", "status": "pass",
            "label": f"MOSFET driver cool ({avg_pfet_mw:.1f} mW dissipation)",
        })

    if peak_vdrain > v_sup * 1.45 + 2.0:
        checks.append({
            "id": "flyback_spike", "status": "fail",
            "label": f"Inductive kickback spike: {peak_vdrain:.1f} V on drain — add flyback Schottky diode!",
        })
    else:
        checks.append({
            "id": "flyback_ok", "status": "pass",
            "label": f"Inductive kickback clamped ({peak_vdrain:.2f} V peak)",
        })

    # 1.5 x rated is a generous ceiling for brushed gearmotors before brushes and gears suffer.
    if v_sup > spec["ratedV"] * 1.5:
        checks.append({
            "id": "motor_overvoltage", "status": "fail",
            "label": f"Motor over-voltage: {v_sup:g} V on a {spec['ratedV']:g} V motor (max {spec['ratedV'] * 1.5:g} V)",
        })
    if max(v_sup, peak_vdrain) > spec["vdsMaxV"]:
        checks.append({
            "id": "fet_vds", "status": "fail",
            "label": f"MOSFET Vds exceeded: {max(v_sup, peak_vdrain):.1f} V > {spec['vdsMaxV']:g} V rating",
        })

    if stalled:
        checks.append({
            "id": "motor_stall", "status": "fail",
            "label": (f"Motor stalled: output {output_torque_mnm:.2f} mN·m < required load {load_torque_mnm:.2f} mN·m"
                      if insufficient else "Motor stalled: overcurrent trip" if overcurrent
                      else "Motor stalled: zero shaft speed under load"),
        })

    verdict = "fail" if any(c["status"] == "fail" for c in checks) else "warn" if any(c["status"] == "warn" for c in checks) else "pass"

    packed = _downsample(
        [[round(times_ms[i], 4), round(v_motor[i], 3), round(i_motor_ma[i], 2), round(v_gate[i], 3)]
         for i in range(len(times_ms))]
    )

    result = {
        "ok": True,
        "kind": "motor_driver",
        "engine": ngspice_version(),
        "preset": spec["id"],
        "label": spec["label"],
        "driverPart": spec["driverPart"],
        "params": {
            "supplyV": round(v_sup, 2),
            "pwmDuty": round(duty, 1),
            "pwmFreqHz": round(freq, 1),
            "loadTorqueMnm": round(load_torque_mnm, 2),
            "currentLimitMa": round(limit_ma, 1),
            "flybackDiode": bool(flyback_diode),
            "durationMs": round(dur_ms, 2),
        },
        "metrics": {
            "railMinV": round(v_rail_min, 3),
            "avgMotorV": round(avg_vmotor, 3),
            "avgCurrentMa": round(avg_i_ma, 1),
            "peakCurrentMa": round(peak_i_ma, 1),
            "peakDrainV": round(peak_vdrain, 2),
            "driverPowerMw": round(avg_pfet_mw, 1),
            "inputPowerMw": round(avg_input_mw, 1),
            "steadyRpm": round(steady_rpm, 1),
            "outputTorqueMnm": round(output_torque_mnm, 2),
            "overcurrent": overcurrent,
            "stalled": stalled,
        },
        "verdict": verdict,
        "checks": checks,
        "channels": [
            {"key": "vMotor", "label": "V_motor", "unit": "V", "color": "#38bdf8"},
            {"key": "iMotorMa", "label": "I_motor", "unit": "mA", "color": "#d97757"},
            {"key": "vGate", "label": "V_gate", "unit": "V", "color": "#4ade80"},
        ],
        "waveforms": {
            "tMs": [r[0] for r in packed],
            "vMotor": [r[1] for r in packed],
            "iMotorMa": [r[2] for r in packed],
            "vGate": [r[3] for r in packed],
        },
        "netlist": netlist,
    }
    if project is not None:
        proj = Path(project)
        inputs = proj / "inputs"
        inputs.mkdir(parents=True, exist_ok=True)
        (inputs / "circuit.cir").write_text(netlist, encoding="utf-8")
        _save_last(proj, result)
    return result


def simulate_gadget_electrical(
    project: Path, *, supply_v: float = 5.0, backlight_pct: float = 60.0,
    led_on: bool = True, led_r_ohm: float = 330.0, wifi_tx: bool = False,
    speaker_pct: float = 0.0, motor_duty_pct: float = 0.0, btn_pressed: bool = False,
    ldo_r_out_ohm: float = 0.45, ldo_imax_ma: float = 500.0,
) -> dict:
    """Simulate a representative USB/LiPo-powered gadget for firmware feedback.

    The motor driver draws 250 mA at full duty. Regulated loads roll off below
    2.8 V. Runtime assumes a 1000 mAh cell feeding the LDO directly.
    """
    if not 0.0 <= supply_v <= 12.0:
        raise ValueError("supply_v must be between 0 and 12 V")
    for pct in (backlight_pct, speaker_pct, motor_duty_pct):
        if not 0 <= pct <= 100:
            raise ValueError("Load percentages must be between 0 and 100")
    for value in (led_r_ohm, ldo_r_out_ohm, ldo_imax_ma):
        if not math.isfinite(value) or value <= 0:
            raise ValueError("Resistance and current limit must be finite and positive")

    with tempfile.TemporaryDirectory(prefix="t3build_gadget_") as tmp:
        wr_path = Path(tmp) / "gadget.dat"
        netlist = f"""* T3 Build gadget power tree, currents in A
Vsup vin 0 {supply_v}
Rbus vin bus 0.15
Cbulk bus 0 47u
* LDO pass current flows from bus to rail. 180 mV dropout and hard current limit.
Vpass bus passin 0
Bldo passin rail I=min({ldo_imax_ma / 1000},max(0,(min(3.3,v(bus)-0.18)-v(rail))/{ldo_r_out_ohm}))
Cdec rail 0 22u
Bcompliance scale 0 V=max(0,min(1,v(rail)/2.8))
Bmcu rail 0 I=0.045*v(scale)
Vtx tx 0 PULSE(0 {0.220 if wifi_tx else 0} 1m 5u 5u 1m 4m)
Bwifi rail 0 I=v(tx)*v(scale)
Btft rail 0 I={0.160 * backlight_pct / 100}*v(scale)
Bspeaker rail 0 I={0.180 * speaker_pct / 100}*v(scale)
Bmotor rail 0 I={0.250 * motor_duty_pct / 100}*v(scale)
* Piecewise-linear 2.1 V LED and series resistor with an ammeter
Vled rail ledin 0
Rled ledin anode {led_r_ohm}
Bled anode 0 I={1 if led_on else 0}*max(0,(v(anode)-2.1)/0.1)
Rpu rail gpio 10k
Rbtn gpio 0 {1 if btn_pressed else 1e10}
.control
set wr_singlescale
set wr_vecnames
tran 5u 8m 0 5u
wrdata {wr_path.name} v(bus) v(rail) i(Vsup) i(Vled) v(gpio) i(Vpass)
quit
.endc
.end
"""
        rows, _ = _run_ngspice(netlist, wr_path)
    if len(rows[-1]) != 7 or rows[-1][0] < 0.007999:
        raise ValueError("Incomplete gadget transient")

    times, bus, rail, source_i, led_i, gpio, ldo_i = zip(*rows)
    total_ma = [-1000 * i for i in source_i]
    current = _time_average(times, total_ma, 0)
    led_ma = 1000 * _time_average(times, led_i, 0)
    led_peak = 1000 * max(led_i)
    power = _time_average(times, [(b - v) * i * 1000 for b, v, i in zip(bus, rail, ldo_i)], 0)
    brownout = min(rail) < 3.0
    btn_v = max(gpio) if btn_pressed else min(gpio)
    btn_ok = btn_v < 0.4 if btn_pressed else btn_v > 2.9
    checks = [
        {"id": "brownout", "status": "fail" if brownout else "pass",
         "label": "3.3 V rail", "detail": f"Minimum {min(rail):.3f} V (3.0 V required)"},
        {"id": "gpio_btn", "status": "pass" if btn_ok else "fail",
         "label": "Active-low button", "detail": f"{btn_v:.3f} V, expected {'< 0.4' if btn_pressed else '> 2.9'} V"},
    ]
    if led_on and led_peak > 20:
        led_id, led_status = "led_overcurrent", "fail"
    elif led_on and led_ma < 1:
        led_id, led_status = "led_dim", "warn"
    else:
        led_id, led_status = "led_ok", "pass"
    checks.append({"id": led_id, "status": led_status, "label": "Status LED",
                   "detail": f"{led_ma:.3f} mA average, {led_peak:.3f} mA peak (1–20 mA when enabled)"})
    packed = _downsample(rows)
    result = {
        "ok": True, "kind": "gadget_electrical", "engine": ngspice_version(),
        "verdict": max((c["status"] for c in checks), key=("pass", "warn", "fail").index),
        "brownout": brownout,
        "metrics": {
            "vBusV": round(_time_average(times, bus, 0), 4),
            "v3v3MinV": round(min(rail), 4),
            "v3v3AvgV": round(_time_average(times, rail, 0), 4),
            "totalCurrentMa": round(current, 3),
            "ledCurrentMa": round(led_ma, 4),
            "gpioBtnV": round(btn_v, 5),
            "ldoPowerMw": round(power, 2),
            "estBatteryHours": round(1000 / current, 2) if current > 0.001 and not brownout else None,
        },
        "checks": checks,
        "waveforms": {
            "tMs": [round(r[0] * 1000, 5) for r in packed],
            "v3v3": [round(r[2], 5) for r in packed],
            "iTotalMa": [round(-r[3] * 1000, 3) for r in packed],
            "vGpio": [round(r[5], 5) for r in packed],
        },
        "channels": [
            {"key": "v3v3", "label": "3.3V Rail", "unit": "V", "color": "#4ade80"},
            {"key": "iTotalMa", "label": "Total I", "unit": "mA", "color": "#38bdf8"},
            {"key": "vGpio", "label": "GPIO Btn", "unit": "V", "color": "#f59e0b"},
        ],
    }
    if project is not None:
        # Live MCU feedback uses a synthetic supply, independent of the Circuit tab's netlist.
        _save_result(project, result, filename="firmware_circuit.json")
    return result


LDO_LABEL = re.compile(r"AMS1117|LM1117|AP2112|AP7361|ME6211|XC6206|RT9013|HT73\d\d|SPX3819|MIC5219|TLV7\d|LDO")
DEFAULT_BUS_V = 5.0
NOMINAL_DUTY = 65.0  # percent
LOGIC_V = 3.3
DISPLAY_A = 0.040  # typical small I2C/SPI display module
GPIO_R_OHM = 25.0
RESISTOR_RATING_W = {"0603": 0.1, "0805": 0.125}
# Conventional indicator forward voltages; real parts vary with current and bin.
LED_VF = {"red": 2.0, "yellow": 2.0, "orange": 2.0, "green": 2.1, "blue": 2.9, "white": 2.9}
PWR_WINDOW_S = 0.004  # skips the input ramp; leaves three whole 2 ms PWM periods up to 10 ms


def _spec_records(spec: dict) -> list[dict]:
    """Ports and connections as written in a board spec, in the shape of circuit.json."""
    records: list[dict] = []
    pins: dict[str, list[tuple[str, str]]] = {}
    for part in spec.get("components") or []:
        name, kind = str(part.get("name")), part.get("type")
        if kind == "hole":
            continue
        aliases = {"led": ["cathode", "anode"], "diode": ["cathode", "anode"],
                   "mosfet": ["gate", "source", "drain"]}.get(kind, [])
        count = int(part.get("pinCount", 4)) if kind == "pinheader" else 3 if kind == "mosfet" else 2
        labels = [str(v) for v in part.get("pinLabels") or []]
        pins[name] = []
        for i in range(min(count, 128)):
            label = labels[i] if i < len(labels) else aliases[i] if i < len(aliases) else ""
            alias = aliases[i] if i < len(aliases) else ""
            pins[name].append((label, alias))
            records.append({"type": "source_port", "source_port_id": f"{name}.{i + 1}", "name": label})

    def endpoint(selector):
        name, _, pin = str(selector).partition(">")
        name, pin = name.strip().lstrip("."), pin.strip().lstrip(".")
        for i, (label, alias) in enumerate(pins.get(name, [])):
            if pin and pin in (f"pin{i + 1}", label, alias):
                return f"{name}.{i + 1}"
        return None

    for trace in spec.get("traces") or []:
        a, b = endpoint(trace.get("from")), endpoint(trace.get("to"))
        if a and b:
            records.append({"type": "source_trace", "connected_source_port_ids": [a, b]})
    return records


def _read_json(path: Path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _merge_rail_shorts(shorts: list[dict[str, str]]) -> list[dict[str, str]]:
    """Netlist, spec and preflight can list different pins on the same short."""
    groups: list[dict[str, str]] = []
    for pins in shorts:
        # Require a shared pin so separate faults on identically named rails survive.
        for group in groups.copy():
            if group.keys() & pins.keys():
                pins = {**group, **pins}
                groups.remove(group)
        groups.append(pins)
    return groups


def _load_wiring(proj: Path, spec: dict | None) -> dict | None:
    """The netlist of the board in pcb_mfg, or None when it does not describe the imported board."""
    from . import pcb_gen  # pcb_gen imports this module

    mfg = proj / "pcb_mfg"
    try:
        raw = (mfg / "circuit.json").read_bytes()
        records = json.loads(raw)
    except (OSError, ValueError):
        return None
    if not isinstance(records, list):
        return None
    try:
        board = next(r for r in records if r.get("type") == "pcb_board")
        parts = {r["name"]: {**r, "pins": {}} for r in records if r.get("type") == "source_component"}
        if spec is not None:
            source = spec.get("source") or {}
            refs = {c.get("ref") for c in (spec.get("components") or []) + (spec.get("connectors") or [])}
            size = (spec.get("board") or {}).get("size")
            if source.get("file") != f"{board['name']}.kicad_pcb" or refs != set(parts):
                return None
            if size and (abs(size[0] - board["width"]) > 0.1 or abs(size[1] - board["height"]) > 0.1):
                return None
        kicad = mfg / "kicad" / f"{board['name']}.kicad_pcb"
        # The engine writes KiCad before circuit.json, so a newer board was edited by hand.
        if kicad.is_file() and kicad.stat().st_mtime_ns > (mfg / "circuit.json").stat().st_mtime_ns + 2_000_000_000:
            return None
        nets = {r["source_port_id"]: r.get("net", 0) for r in records if r.get("type") == "pcb_port"}
        for r in records:
            if r.get("type") == "source_port":
                pin = r["source_port_id"]
                parts[pin.rsplit(".", 1)[0]]["pins"][r["pin_number"]] = {"label": r["name"], "net": nets[pin]}

        shorts = pcb_gen._rail_shorts(records)
        # The engine reports overlapping copper only as text.
        hazards = [r["message"] for r in records if r.get("type") == "drc_warning"
                   and r["message"].startswith("short circuit")]
        board_spec = _read_json(mfg / "board_spec.json")
        extra: dict[str, dict] = {}
        if isinstance(board_spec, dict):
            extra = {c.get("name"): c for c in board_spec.get("components") or [] if c.get("type") != "hole"}
            if set(extra) == set(parts):
                shorts += pcb_gen._rail_shorts(_spec_records(board_spec))
            else:
                extra = {}
        connectors = {c.get("ref") for c in (spec or {}).get("connectors") or []}
        for name, part in parts.items():
            if part["ftype"] in ("pinheader", "connector", "header") or (
                part["ftype"] == "custom" and
                (name in connectors or re.match(r"^(?:J|CN|CONN|HDR|P)(?:\d|_|-|$)", name, re.I))
            ):
                part["ftype"] = "simple_pin_header"
            part["color"] = str(extra.get(name, {}).get("color") or "")
            part["pChannel"] = str(extra.get(name, {}).get("channelType") or "").lower().startswith("p")
            code = next(iter((part.get("supplier_part_numbers") or {}).get("jlcpcb") or []), "")
            catalog = pcb_gen.LCSC_CATALOG.get(code)
            if part["ftype"] == "led" and not part["color"] and catalog and catalog[0] == "led":
                part["color"] = catalog[1]
        report = _read_json(mfg / "preflight.json")
        report = report if isinstance(report, dict) else {}
        shorts += report.get("railShorts") or []
        hazards = [pcb_gen._rail_short_text(pins) for pins in _merge_rail_shorts(shorts)] + hazards
        # What preflight says beyond the shorts, which are hazards already.
        known = {*map(pcb_gen._rail_short_text, shorts), *hazards}
        preflight = [i for i in map(str, report.get("issues") or []) if i.removeprefix("drc_warning: ") not in known]
        return {"name": board["name"], "parts": parts, "hazards": list(dict.fromkeys(hazards)),
                "preflight": preflight, "boardSha256": hashlib.sha256(raw).hexdigest()}
    except (StopIteration, KeyError, TypeError, AttributeError, ValueError, IndexError, OSError) as exc:
        raise ValueError(f"Unreadable board netlist in {mfg}: {exc!r}. Run pcb generate again.") from exc


def _new_model() -> dict:
    return {"rails": [], "elements": [], "ldo": None, "hazards": [], "checks": [], "assumptions": []}


def _regulator_pins(part, ground, nominal):
    """Resolve a wired 3.3 V regulator. A package alone does not establish pin order."""
    value = part["value"].upper()
    if part["ftype"] not in ("sot223", "to252") and not LDO_LABEL.search(value):
        return None
    pins = part["pins"]
    nets = {p["net"] for p in pins.values() if p["net"]}
    if not nets.intersection(ground):
        return None
    by_label = {re.sub(r"[\s_-]", "", p["label"].upper()): p["net"] for p in pins.values()}
    vin = next((by_label[k] for k in ("VIN", "IN", "VI", "INPUT", "VBUS") if k in by_label), None)
    vout = next((by_label[k] for k in ("VOUT", "OUT", "VO", "OUTPUT") if k in by_label), None)
    if "1117" in value:
        # Fixed 1117: GND, OUT, IN, and a tab common with OUT.
        if vin is None:
            vin = pins.get(3, {}).get("net")
        if vout is None:
            vout = pins.get(2, {}).get("net") or pins.get(4, {}).get("net")
    if vin is None:
        inputs = [n for n in nets if nominal.get(n, 0) > 3.6]
        if len(inputs) == 1:
            vin = inputs[0]
    if vout is None:
        outputs = [n for n in nets if 3.0 <= nominal.get(n, 0) <= 3.6]
        if len(outputs) == 1:
            vout = outputs[0]
    if not vin or not vout or vin == vout or {vin, vout} & ground:
        return None
    # Do not present another voltage variant as a modelled 3V3 supply.
    variant = re.search(r"[-_](\d[.V]\d+)", value)
    target = float(variant[1].replace("V", ".")) if variant else LOGIC_V
    if target != LOGIC_V or nominal.get(vout, target) != target:
        return None
    return vin, vout


def _supply_header(candidates: dict[str, list[int]]) -> str | None:
    """Infer one supply input. Leave ambiguous connectors in the load warning."""
    explicit = [ref for ref in candidates if re.fullmatch(
        r"(?:J|CN|CONN|HDR|P)?\d*[_-]?(?:PWR|POWER|VIN|VBUS|DC|BAT|USB|SUPPLY|IN)(?:[_-]?IN)?\d*", ref, re.I)]
    if explicit:
        return explicit[0] if len(explicit) == 1 else None
    # Some boards take power over a host bus or a plain two-pin connector.
    plain = [ref for ref in candidates if re.fullmatch(r"(?:J|CN|CONN|HDR|P)\d*", ref, re.I)]
    two_pin = [ref for ref in plain if len(candidates[ref]) == 2]
    host = [ref for ref in candidates if re.fullmatch(r"(?:J|CN|CONN|HDR|P)[_-]?(?:MCU|I2C|HOST)\d*", ref, re.I)]
    inferred = two_pin or host or plain
    return inferred[0] if len(inferred) == 1 else None


def _wired_model(wiring: dict, supply_v: float | None) -> dict:
    """Turn the board's own connections into SPICE rails and elements."""
    from . import pcb_gen

    model = _new_model()
    parts = wiring["parts"]
    model["hazards"] = list(wiring["hazards"])
    labels: dict[int, list[str]] = {}
    header_nets: set[int] = set()
    for part in parts.values():
        for pin in part["pins"].values():
            if pin["net"]:
                labels.setdefault(pin["net"], []).append(pin["label"])
                if part["ftype"] == "simple_pin_header":
                    header_nets.add(pin["net"])
    ground: set[int] = set()
    rail_v: dict[int, float] = {}
    nominal_v: dict[int, float] = {}
    for net, names in labels.items():
        roles = [(pcb_gen._rail(n), n) for n in names]
        if any(role == 0 for role, _ in roles):
            ground.add(net)
            continue
        found = [(role, n) for role, n in roles if role is not None]
        if not found:
            continue
        nominal = next((role for role, _ in found if role != "supply"), None)
        if nominal is not None:
            nominal_v[net] = nominal
        if nominal is None or 4.5 <= nominal <= 5.5:
            volts = DEFAULT_BUS_V if supply_v is None else supply_v
        elif 3.0 <= nominal <= 3.6 and supply_v is not None and 3.0 <= supply_v <= 3.6:
            volts = supply_v
        else:
            volts = abs(nominal)
        rail_v[net] = volts
        name = "/".join(dict.fromkeys(n for _, n in found))
        model["rails"].append({"key": str(net), "net": net, "name": name, "volts": volts,
                               "nominalV": nominal,
                               "logic": nominal is not None and 3.0 <= nominal <= 3.6, "capUf": 0.0,
                               "external": False})

    index = {name: i for i, name in enumerate(parts)}  # designators may hold "-", node names may not

    def node(net, ref="", num=0):
        if not net:
            return f"x{index[ref]}_{num}"
        return "0" if net in ground else f"n{net}"

    by_kind = {kind: [p for p in parts.values() if p["ftype"] == kind]
               for kind in ("resistor", "capacitor", "led", "diode", "mosfet", "simple_pin_header")}

    active = [p for p in parts.values() if p["ftype"] not in by_kind]
    output_rail = None
    regulator = None
    for part in active:
        ports = _regulator_pins(part, ground, nominal_v)
        if not ports:
            continue
        vin, vout = ports
        regulator = part
        # Include even plain IN and OUT labels. Keep OUT available to the
        # component and capacitor passes, then remove it from the ideal sources.
        for net, default, voltage in ((vin, "VIN", supply_v if supply_v is not None else rail_v.get(vin, DEFAULT_BUS_V)),
                                      (vout, "3V3", LOGIC_V)):
            rail = next((r for r in model["rails"] if r["net"] == net), None)
            if rail is None:
                rail = {"key": str(net), "net": net, "name": default, "capUf": 0.0, "external": False}
                model["rails"].append(rail)
            rail.update(volts=voltage, logic=net == vout)
            rail_v[net] = voltage
            if net == vout:
                output_rail = rail
            else:
                input_rail = rail
        dropout = 1.2 if "1117" in part["value"] else 0.3
        model["ldo"] = {"in": node(vin), "out": node(vout), "dropout": dropout, "ref": part["name"]}
        model["assumptions"].append(
            f"{part['name']} {part['value']}: on-board 3.3 V LDO from {input_rail['name']} to {output_rail['name']}, "
            f"{dropout:g} V dropout assumed, quiescent current excluded")
        break

    # A single supply can also be named 1V8, 3V3, 12V, etc. Keep separate
    # secondary rails and regulated outputs at their own modelled voltages.
    if supply_v is not None and len(model["rails"]) == 1 and not regulator:
        rail = model["rails"][0]
        rail["volts"] = rail_v[rail["net"]] = supply_v

    # Typical no-load operating IDD (NXP PCA9685 Table 14) and full-ODR
    # consumption (Bosch BMI270). These loads do not model output activity.
    nominal_loads = {"PCA9685": 0.006, "BMI270": 0.000685}
    for part in active:
        if part is regulator:
            continue
        label = f"{part['name']} {part['value']}"
        amps = next((a for code, a in nominal_loads.items() if code in part["value"].upper()), None)
        pins = part["pins"].values()
        power = next((p["net"] for p in pins if p["label"].upper() in ("VDD", "VCC")
                      and p["net"] in rail_v), None)
        if amps and power and any(p["net"] in ground for p in pins):
            model["elements"].append({"type": "R", "ref": part["name"], "a": node(power), "b": "0",
                                      "ohms": rail_v[power] / amps, "rating": None})
            note = (f"{label}: {amps * 1000:g} mA nominal resistive load only, "
                    "IC activity and external loads (including servos) unmodeled")
        else:
            note = f"{label}: unmodeled IC or module, supply current excluded"
        model["assumptions"].append(note)
        model["checks"].append({"id": "unmodeled_ic", "status": "warn", "label": note})

    def two(part):
        a, b = part["pins"][1], part["pins"][2]
        return a["net"], b["net"]

    def volts_of(net):
        return 0.0 if net in ground else rail_v.get(net)

    resistors: dict[int, list[int]] = {}
    for part in by_kind["resistor"]:
        a, b = two(part)
        ohms = pcb_gen._part_value(part["value"], "resistor")
        if isinstance(ohms, str):
            model["checks"].append({"id": "value_unreadable", "status": "warn",
                                    "label": f"{part['name']}: resistance {part['value']!r} is unreadable, left out"})
            continue
        ohms = float(ohms)
        va, vb = volts_of(a), volts_of(b)
        if ohms <= 1.0 and va is not None and vb is not None and va != vb:
            model["hazards"].append(f"Power rail short: {part['name']} ({part['value']}) bridges {va:g} V and {vb:g} V")
        model["elements"].append({"type": "R", "ref": part["name"], "a": node(a, part["name"], 1),
                                  "b": node(b, part["name"], 2), "ohms": max(ohms, 1e-3),
                                  "rating": RESISTOR_RATING_W.get(part["footprint"])})
        if a and b and a != b:
            resistors.setdefault(a, []).append(b)
            resistors.setdefault(b, []).append(a)

    for part in by_kind["capacitor"]:
        a, b = two(part)
        farads = pcb_gen._part_value(part["value"], "capacitor")
        if isinstance(farads, str) or not a or not b or a == b:
            continue
        rail = next((r for r in model["rails"] if {a, b} - ground == {r["net"]} and {a, b} & ground), None)
        if rail:
            rail["capUf"] += float(farads) * 1e6
        elif float(farads) > 0:
            model["elements"].append({"type": "C", "ref": part["name"], "a": node(a), "b": node(b),
                                      "farads": float(farads)})

    def header_drivers(start):
        """Signal nets reachable through resistors that a header can drive from outside."""
        seen, todo, found = set(), [start], []
        while todo:
            net = todo.pop()
            if not net or net in seen or net in ground or net in rail_v:
                continue
            seen.add(net)
            if net in header_nets:
                found.append(net)
            todo += resistors.get(net, [])
        return found

    driven: dict[int, str] = {}
    for part in by_kind["led"]:
        cathode, anode = two(part)
        color = part["color"].lower()
        vf = LED_VF.get(color, 2.1)
        model["elements"].append({"type": "LED", "ref": part["name"], "a": node(anode, part["name"], 2),
                                  "b": node(cathode, part["name"], 1), "vf": vf, "color": color})
        if anode in rail_v and cathode in ground:
            model["hazards"].append(f"{part['name']}: LED directly across the supply without a series resistor")
        for net in header_drivers(anode):
            driven[net] = "source"
        for net in header_drivers(cathode):
            driven.setdefault(net, "sink")

    diodes = []
    for part in by_kind["diode"]:
        cathode, anode = two(part)
        diodes.append((anode, cathode))
        if anode in rail_v and cathode in ground:
            model["hazards"].append(f"{part['name']}: diode conducts directly from the supply to ground")
        model["elements"].append({"type": "D", "ref": part["name"], "a": node(anode, part["name"], 2),
                                  "b": node(cathode, part["name"], 1)})

    drains = set()
    switched = set()  # nets that a transistor connects to its supply or ground: whatever hangs on them is a load
    for part in by_kind["mosfet"]:
        gate, source, drain = (part["pins"][i]["net"] for i in (1, 2, 3))
        p_channel = part["pChannel"]
        if (gate in ground and not p_channel) or (gate in rail_v and p_channel) or not gate:
            state = "off"
        elif gate in ground or gate in rail_v:
            state = "on"
        else:
            state = "pwm" if header_drivers(gate) else "off"
        model["elements"].append({"type": "SW", "ref": part["name"], "a": node(drain, part["name"], 3),
                                  "b": node(source, part["name"], 2), "state": state})
        drains.add(drain)
        # A drain on the supply makes the source the output (high-side N-channel).
        switched.add(source if drain in rail_v else drain)
        va, vb = volts_of(drain), volts_of(source)
        if state != "off" and va is not None and vb is not None and va != vb:
            model["hazards"].append(f"Power rail short: {part['name']} switches {va:g} V directly to {vb:g} V")
        if state == "pwm":
            model["assumptions"].append(f"{part['name']}: gate driven by an external PWM at the load duty")

    # A series resistor does not separate a load from its switch. A rail or the ground does.
    todo = switched = switched - ground - set(rail_v) - {0}
    while todo:
        todo = {n for net in todo for n in resistors.get(net, [])} - switched - ground - set(rail_v)
        switched = switched | todo

    logic = output_rail or next((r for r in model["rails"] if r["logic"]), None)
    powered_headers = {}
    unmodeled = []  # headers of loads behind a transistor, which can never be the supply input
    for part in by_kind["simple_pin_header"]:
        ref = part["name"]
        pins = [part["pins"][i] for i in sorted(part["pins"])]
        text = " ".join([ref, *(p["label"] for p in pins)]).upper()
        nets = [p["net"] for p in pins]
        if len(pins) == 2 and re.search(r"(?<![A-Z])M(?:OT|_)", text) and all(nets) and nets[0] != nets[1]:
            ohms = MOTOR_PRESETS["n20_6v"]["raOhm"]
            model["elements"].append({"type": "R", "ref": ref, "a": node(nets[0]), "b": node(nets[1]),
                                      "ohms": ohms, "rating": None})
            model["assumptions"].append(f"{ref}: external motor as a stalled N20 winding, {ohms} ohm (worst case)")
            for drain, other in (nets, nets[::-1]):
                if drain in drains and drain not in ground and drain not in rail_v:
                    clamped = any(a == drain and (c == other or c in rail_v) for a, c in diodes)
                    model["checks"].append({
                        "id": "flyback_ok" if clamped else "flyback_missing",
                        "status": "pass" if clamped else "fail",
                        "label": f"{ref}: flyback diode {'present' if clamped else 'missing across the switched motor'}"})
            continue
        rail = next((n for n in nets if n in rail_v), None)
        if rail is None or not ground.intersection(nets):
            if switched.intersection(nets):
                unmodeled.append(ref)
            continue
        if re.search(r"TFT|OLED|LCD|DISP", ref.upper()):
            model["elements"].append({"type": "R", "ref": ref, "a": node(rail), "b": "0",
                                      "ohms": rail_v[rail] / DISPLAY_A, "rating": None})
            model["assumptions"].append(f"{ref}: external display module drawing {DISPLAY_A * 1000:.0f} mA")
        else:
            powered_headers[ref] = nets

    # A header on the regulator output cannot be the board's supply input.
    sources = set(rail_v)
    if output_rail:
        sources.remove(output_rail["net"])
    supply = _supply_header({ref: nets for ref, nets in powered_headers.items() if sources.intersection(nets)})
    if supply:
        model["assumptions"].append(f"{supply}: assumed board supply input")
        del powered_headers[supply]
    unmodeled = [*powered_headers, *unmodeled]
    if unmodeled:
        note = (f"{', '.join(unmodeled)}: external connector loads not modeled — "
                "add external current to supply budget")
        model["assumptions"].append(note)
        model["checks"].append({"id": "unmodeled_connector", "status": "warn", "label": note})

    if driven:
        if logic is None and "source" in driven.values():
            logic = {"key": "gpio", "net": None, "name": "external GPIO", "volts": LOGIC_V, "logic": False,
                     "capUf": 0.0, "external": True}
            model["rails"].append(logic)
        for net, direction in driven.items():
            a = f"n{logic['net']}" if logic and logic["net"] else "ngpio"
            model["elements"].append({"type": "R", "ref": f"GPIO_{net}", "a": a if direction == "source" else f"n{net}",
                                      "b": f"n{net}" if direction == "source" else "0", "ohms": GPIO_R_OHM,
                                      "rating": None, "driver": True})
            model["assumptions"].append(
                f"{'/'.join(dict.fromkeys(filter(None, labels[net])))}: GPIO held {'high' if direction == 'source' else 'low'}"
                " so the LED is lit")

    if output_rail:
        model["rails"].remove(output_rail)
        model["ldo"].update(capUf=max(1.0, output_rail["capUf"]), name=output_rail["name"],
                            nominalV=output_rail.get("nominalV"))
    for rail in model["rails"]:
        if rail["logic"]:
            model["assumptions"].append(
                f"{rail['name']}: assumed external {rail['volts']:g} V supply, source unverified")
    model["assumptions"].append("Buttons released, I2C and other signal lines idle")
    model["hazards"] = list(dict.fromkeys(model["hazards"]))
    return model


def _generic_model(refs: list[tuple[str, str]], supply_v: float | None) -> dict:
    """A rough load model from part names when the board's wiring is not available."""
    model = _new_model()
    volts = DEFAULT_BUS_V if supply_v is None else supply_v
    bus = {"key": "bus", "net": "bus", "name": "VBUS", "volts": volts, "logic": False, "capUf": 0.0,
           "external": False}
    model["rails"].append(bus)
    bus["capUf"] = min(470.0, 10.0 * sum(1 for ref, _ in refs if ref.startswith("C")))
    load = "nbus"
    load_v = volts
    ldo_label = next((label for _, label in refs if LDO_LABEL.search(label)), None)
    if ldo_label:
        load, load_v = "nv33", LOGIC_V
        model["ldo"] = {"in": "nbus", "out": "nv33", "capUf": 10.0,
                        "dropout": 1.2 if "1117" in ldo_label else 0.3}
    for ref, label in refs:
        amps = 0.0
        if ref.startswith(("LED", "D_LED")) or label.startswith("LED"):
            amps = (load_v - 2.1) / 1000
        elif re.search(r"ESP32|ESP8266|STM32|RP2040|ATMEGA|NRF5|MCU", label) or ref.startswith("MCU"):
            amps = 0.045
        elif re.search(r"TFT|OLED|LCD|DISP", f"{ref} {label}"):
            amps = DISPLAY_A
        elif "MAX983" in label or ref.startswith(("AMP", "SPK")):
            amps = 0.100
        if amps > 0:
            model["elements"].append({"type": "R", "ref": ref, "a": load, "b": "0", "ohms": load_v / amps,
                                      "rating": None})
            model["assumptions"].append(f"{ref}: assumed {amps * 1000:.1f} mA")
    for ref, label in refs:
        if ref.startswith("Q") or "AO3400" in label:
            model["elements"] += [
                {"type": "R", "ref": f"{ref}_load", "a": "nbus", "b": f"nsw_{len(model['elements'])}",
                 "ohms": 45.0, "rating": None},
                {"type": "SW", "ref": ref, "a": f"nsw_{len(model['elements'])}", "b": "0", "state": "pwm"}]
            model["assumptions"].append(f"{ref}: assumed to switch a 45 ohm external load at the load duty")
    model["checks"].append({
        "id": "wiring_unverified", "status": "warn",
        "label": "Generic power model from part names: this board's wiring is NOT checked "
                 "(shorts and connections are unverified)"})
    return model


def _emit_power_netlist(model: dict, title: str, duty: float) -> tuple[str, list[str]]:
    """Netlist plus the names of the probed vectors, in wrdata column order."""
    on_s = 0.002 * duty / 100.0 - 10e-6  # the switch crosses its threshold on both 10 us ramps
    pwm = "DC 3.3" if duty >= 99.5 else "DC 0" if on_s <= 0 else f"PULSE(0 3.3 2.5m 10u 10u {on_s:.6e} 2m)"
    lines = [f"* T3 Build PCB Power Tree — {title}"]
    lines += [f"* Assumption: {re.sub(r'[^ -~]', '?', text)}" for text in model["assumptions"]]
    probes: list[str] = []
    values: list[str] = []
    nodes: set[str] = set()

    def volts(a, b):
        return f"v({a})" if b == "0" else f"v({a},{b})"

    def probe(key, vector):
        probes.append(key)
        values.append(vector)

    for k, rail in enumerate(model["rails"]):
        load = "ngpio" if rail["external"] else f"n{rail['net']}"
        nodes.add(load)
        lines += [f"Vsrc{k} s{k} 0 PULSE(0 {rail['volts']:.3f} 0.2m 0.3m 0.3m 12m 20m)",
                  f"Rsrc{k} s{k} r{k} 0.18",
                  f"Cbus{k} r{k} 0 {max(1.0, rail['capUf']):.3f}u IC=0",
                  f"Vload{k} r{k} {load} 0"]
        probe(f"src{k}", f"v(s{k})")
        probe(f"rail{k}", f"v({load})")
        probe(f"isrc{k}", f"i(Vsrc{k})")
        probe(f"iload{k}", f"i(Vload{k})")
    ldo = model["ldo"]
    if ldo:
        nodes.add(ldo["out"])
        lines += [f"Vpass {ldo['in']} passin 0",
                  f"Bldo passin ldoout I=max(0,(min(3.3,v({ldo['in']})-{ldo['dropout']:g})-v(ldoout))/0.22)",
                  f"Cldo ldoout 0 {ldo['capUf']:.1f}u IC=0",
                  f"Vldoload ldoout {ldo['out']} 0"]
        probe("ldoin", f"v({ldo['in']})")
        probe("ldoout", f"v({ldo['out']})")
        probe("ipass", "i(Vpass)")
        probe("ildoload", "i(Vldoload)")
    for i, el in enumerate(model["elements"]):
        a, b = el["a"], el["b"]
        nodes.update((a, b))
        if a == b:
            continue
        tag = re.sub(r"[^A-Za-z0-9_-]", "_", el["ref"])
        if el["type"] == "R":
            lines.append(f"R{i} {a} {b} {el['ohms']:.6g} ; {tag}")
            probe(f"r{i}", volts(a, b) if a != "0" else f"v({b})")
        elif el["type"] == "C":
            lines.append(f"C{i} {a} {b} {el['farads']:.6g} IC=0 ; {tag}")
        elif el["type"] == "LED":
            nodes.add(f"led{i}")
            lines += [f"Vled{i} {a} led{i} 0 ; {tag}",
                      f"Bled{i} led{i} {b} I=max(0,({volts(f'led{i}', b)}-{el['vf']})/10)"]
            probe(f"led{i}", f"i(Vled{i})")
        elif el["type"] == "D":
            lines.append(f"D{i} {a} {b} D_GEN ; {tag}")
        elif el["type"] == "SW":
            drive = {"off": "DC 0", "on": "DC 3.3", "pwm": pwm}[el["state"]]
            lines += [f"Vg{i} g{i} 0 {drive}", f"S{i} {a} {b} g{i} 0 SW_FET ; {tag}"]
    lines += [f"Rleak_{n} {n} 0 1e9" for n in sorted(nodes - {"0"})]
    lines += [".model SW_FET SW(Vt=1.4 Vh=0.1 Ron=0.055 Roff=1e6)",
              ".model D_GEN D(Is=1e-5 N=1.05 Rs=0.06)",
              "", ".control", "set wr_singlescale", "set wr_vecnames", "tran 25u 10m 0 25u uic",
              f"wrdata pcb_wave.dat {' '.join(values)}", "quit", ".endc", ".end", ""]
    return "\n".join(lines), probes


def _stub_netlist(title: str, note: str, volts: float, short: bool) -> str:
    """A replayable file for boards that are not simulated, so no older passing netlist remains."""
    load = "Rshort rail 0 0.01" if short else "Ropen rail 0 1e9"
    return "\n".join([
        f"* T3 Build PCB Power Tree — {title}", f"* {re.sub(r'[^ -~]', '?', note)}",
        f"Vsrc src 0 DC {volts:.3f}", "Rsrc src rail 0.18", load, "", ".control", "set wr_singlescale",
        "set wr_vecnames", "tran 25u 10m 0 25u", "wrdata pcb_wave.dat v(rail) i(Vsrc)", "quit", ".endc", ".end", ""])


def simulate_pcb_power_tree(project: Path, *, supply_v: float | None = None,
                            load_duty: float = NOMINAL_DUTY) -> dict:
    """Simulate the power tree of the project's board, by default at the voltage its rails are named after.

    A board generated here is modelled from its own netlist, and a short fails it without
    simulating. Any other board gets a generic model that can never pass. Only a run under
    nominal conditions decides about ordering, so trying out voltages and loads is free.
    """
    if supply_v is not None:
        supply_v = _finite("supply_v", supply_v, 3.0, 20.0)
    duty = _finite("load_duty", load_duty, 0.0, 100.0)
    proj = Path(project)
    spec = easyeda._load_spec(proj)
    wiring = _load_wiring(proj, spec)
    if spec is None and wiring is None:
        raise ValueError("No pcb_spec.json found in this project. Import a KiCad/EasyEDA board first.")

    comps = (spec or {}).get("components") or []
    if wiring:
        refs = [(name.upper(), str(p.get("value") or "").upper()) for name, p in wiring["parts"].items()]
    else:
        refs = [(str(c.get("ref") or "").upper(), str(c.get("label") or c.get("package") or "").upper())
                for c in comps + ((spec or {}).get("connectors") or [])]
    board_name = wiring["name"] if wiring else (spec.get("source", {}).get("board")
                                                or spec.get("source", {}).get("file") or proj.name)
    title = re.sub(r"[^ -~]", "?", str(board_name))

    def model_at(volts):
        return _wired_model(wiring, volts) if wiring else _generic_model(refs, volts)

    model = model_at(supply_v)
    rated = model if supply_v is None else model_at(None)
    # Asking for the voltage that the board has anyway gives the same model, and is no experiment.
    # Neither is a short: it fails the board at every voltage and load.
    nominal = (duty == NOMINAL_DUTY and model == rated) or bool(model["hazards"] and rated["hazards"])

    if wiring:
        other = wiring["preflight"]
        if other:
            model["checks"].append({
                "id": "preflight", "status": "warn",
                "label": f"PCB preflight has {len(other)} issue(s): {'; '.join(other[:3])}"})

    rails = model["rails"]
    primary = next((r for r in rails if not r["logic"] and not r["external"]), None)
    logic = next((r for r in rails if r["logic"]), None)
    main_rail = primary or logic or (rails[0] if rails else None)
    nominal_v = main_rail["volts"] if main_rail else (DEFAULT_BUS_V if supply_v is None else supply_v)
    result = {
        "ok": True,
        "kind": "pcb_power",
        "engine": ngspice_version(),
        "board": board_name,
        "boardSha256": wiring["boardSha256"] if wiring else None,
        "nominal": nominal,
        "detected": {
            "wiring": "board-netlist" if wiring else "unverified",
            "components": len(wiring["parts"]) if wiring else len(comps),
            "resistors": sum(1 for r, _ in refs if r.startswith("R")),
            "capacitors": sum(1 for r, _ in refs if r.startswith("C")),
            "leds": sum(1 for r, label in refs if r.startswith("LED") or label.startswith("LED")),
            "mosfet": any(r.startswith("Q") or "AO3400" in label for r, label in refs),
            "usb": any("USB" in label or "USB" in r for r, label in refs),
            "charger": any("CHG" in r or "BQ24" in label or "TP4056" in label for r, label in refs),
            "boost": any("BST" in r or "TPS61" in label or "BOOST" in label for r, label in refs),
            "audioAmp": any("AMP" in r or "SPK" in r or "MAX983" in label for r, label in refs),
            "ldo": model["ldo"] is not None,
        },
        "params": {"supplyV": round(nominal_v, 2), "supplyAuto": supply_v is None, "loadDuty": round(duty, 1)},
        "assumptions": model["assumptions"],
    }
    dash = "—"  # shown by Studio as is, for rails this board does not have
    metrics = dict.fromkeys(("startupPeakCurrentMa", "inputPowerMw", "loadPowerMw", "vBusAvgV", "v3v3AvgV",
                             "v3v3MinV", "avgCurrentMa", "peakCurrentMa", "ldoLossMw"), dash)
    metrics["steadyRpm"] = 0.0

    def finish(checks, netlist, channels, waveforms):
        status_order = ("pass", "warn", "fail")
        result.update({
            "metrics": metrics, "checks": checks,
            "verdict": max((c["status"] for c in checks), key=status_order.index, default="warn"),
            "channels": channels, "waveforms": waveforms, "netlist": netlist,
        })
        inputs = proj / "inputs"
        inputs.mkdir(parents=True, exist_ok=True)
        (inputs / "circuit.cir").write_text(netlist, encoding="utf-8")
        _save_last(proj, result)
        return result

    if model["hazards"]:
        checks = [{"id": "power_short", "status": "fail", "label": f"SHORT CIRCUIT — do not power this board. {h}"}
                  for h in model["hazards"]]
        return finish(checks + model["checks"],
                      _stub_netlist(title, f"SHORT CIRCUIT: {model['hazards'][0]}", nominal_v, True), [], {})
    if not rails:
        checks = model["checks"] + [{
            "id": "no_rail", "status": "warn",
            "label": "No pin is labelled as a supply rail (VBUS, 5V, 3V3, VCC ...): nothing to simulate"}]
        return finish(checks, _stub_netlist(title, "No labelled supply rail", nominal_v, False), [], {})

    netlist, probes = _emit_power_netlist(model, title, duty)
    with tempfile.TemporaryDirectory(prefix="t3build_pcb_spice_") as tmp:
        rows, _log = _run_ngspice(netlist, Path(tmp) / "pcb_wave.dat")
    if len(rows[-1]) != len(probes) + 1 or rows[-1][0] < 0.009999:
        raise ValueError("Incomplete PCB power transient")
    columns = list(zip(*rows))
    times = columns[0]
    data = dict(zip(probes, columns[1:]))
    count = range(len(times))
    steady = [i for i in count if times[i] >= PWR_WINDOW_S]

    def mean(values):
        return _time_average(times, values, PWR_WINDOW_S)

    i_in = [-1000 * sum(data[f"isrc{k}"][i] for k in range(len(rails))) for i in count]
    input_mw = mean([-1000 * sum(data[f"src{k}"][i] * data[f"isrc{k}"][i] for k in range(len(rails))) for i in count])
    loads = [1000 * sum(data[f"rail{k}"][i] * data[f"iload{k}"][i] for k in range(len(rails))) for i in count]
    ldo_mw = 0.0
    if model["ldo"]:
        ldo_mw = mean([1000 * (data["ldoin"][i] - data["ldoout"][i]) * data["ipass"][i] for i in count])
        # The regulator's output loads replace its input current in the delivered power.
        loads = [loads[i] - 1000 * data["ldoin"][i] * data["ipass"][i]
                 + 1000 * data["ldoout"][i] * data["ildoload"][i] for i in count]
    metrics.update({
        "startupPeakCurrentMa": round(max(i for t, i in zip(times, i_in) if t < PWR_WINDOW_S), 2),
        "inputPowerMw": round(input_mw, 2),
        "loadPowerMw": round(mean(loads), 2),
        "avgCurrentMa": round(mean(i_in), 2),
        "peakCurrentMa": round(max(i_in), 2),
        "ldoLossMw": round(ldo_mw, 2),
    })

    checks = list(model["checks"])
    waves: dict[str, tuple] = {}
    channels = []
    if primary:
        key = f"rail{rails.index(primary)}"
        metrics["vBusAvgV"] = round(mean(data[key]), 3)
        waves["vBus"] = data[key]
        channels.append({"key": "vBus", "label": "V_bus", "unit": "V", "color": "#38bdf8"})
    v33 = data["ldoout"] if model["ldo"] else data[f"rail{rails.index(logic)}"] if logic else None
    if v33 is not None:
        metrics["v3v3AvgV"] = round(mean(v33), 3)
        metrics["v3v3MinV"] = round(min(v33[i] for i in steady), 3)
        waves["v3v3"] = v33
        channels.append({"key": "v3v3", "label": "V_3V3", "unit": "V", "color": "#4ade80"})
    waves["iBusMa"] = i_in
    channels.append({"key": "iBusMa", "label": "I_bus", "unit": "mA", "color": "#d97757"})

    def check_overvoltage(rail, samples):
        nominal = rail.get("nominalV")
        if nominal:
            avg = mean(samples)
            if avg > 1.2 * abs(nominal):
                checks.append({"id": "rail_overvoltage", "status": "warn",
                               "label": f"{rail['name']} rail at {avg:.2f} V avg exceeds nominal {nominal:g} V"})

    rail_report = []
    for k, rail in enumerate(rails):
        low = min(data[f"rail{k}"][i] for i in steady)
        check_overvoltage(rail, data[f"rail{k}"])
        rail_report.append({"name": rail["name"], "sourceV": round(rail["volts"], 3), "minV": round(low, 3),
                            "avgMa": round(-1000 * mean(data[f"isrc{k}"]), 2), "external": rail["external"]})
        if not rail["logic"] and not rail["external"]:
            ok = low >= 0.9 * rail["volts"]
            checks.append({"id": "rail_input", "status": "pass" if ok else "fail",
                           "label": f"{rail['name']} rail {low:.2f} V min from {rail['volts']:g} V"})
    if v33 is not None:
        low = metrics["v3v3MinV"]
        if model["ldo"]:
            check_overvoltage(model["ldo"], v33)
            rail_report.append({"name": model["ldo"].get("name", "3V3"), "sourceV": LOGIC_V,
                                "minV": low, "avgMa": round(1000 * mean(data["ildoload"]), 2),
                                "external": False, "regulator": model["ldo"].get("ref", "LDO")})
        checks.append({"id": "rail_3v3", "status": "pass" if 3.0 <= low <= 3.6 else "fail",
                       "label": f"3.3V rail {metrics['v3v3AvgV']:.2f} V avg, {low:.2f} V min"})
    result["rails"] = rail_report

    loads_report = []
    for i, el in enumerate(model["elements"]):
        if el["type"] == "LED" and f"led{i}" in data:
            current = 1000 * data[f"led{i}"]
            avg = 1000 * mean(data[f"led{i}"])
            peak = 1000 * max(data[f"led{i}"][j] for j in steady)
            loads_report.append({"ref": el["ref"], "kind": "led", "avgMa": round(avg, 3)})
            status, detail = (("fail", "over 20 mA, add or raise the series resistor") if peak > 20 else
                              ("warn", "stays dark") if avg < 0.1 else ("pass", "within 20 mA"))
            checks.append({"id": {"fail": "led_overcurrent", "warn": "led_dim", "pass": "led_ok"}[status],
                           "status": status, "label": f"{el['ref']}: {avg:.2f} mA, {detail}"})
        elif el["type"] == "R" and f"r{i}" in data and not el.get("driver"):
            watts = mean([v * v / el["ohms"] for v in data[f"r{i}"]])
            loads_report.append({"ref": el["ref"], "kind": "resistive",
                                 "ohms": round(el["ohms"], 3), "avgMw": round(1000 * watts, 2)})
            if el["rating"] and watts > el["rating"]:
                checks.append({"id": "resistor_power", "status": "fail",
                               "label": f"{el['ref']}: {1000 * watts:.0f} mW exceeds its "
                                        f"{1000 * el['rating']:.0f} mW package rating"})
    result["loads"] = loads_report

    if metrics["peakCurrentMa"] > 1500.0:
        checks.append({"id": "inrush", "status": "warn",
                       "label": f"Inrush / peak current {metrics['peakCurrentMa']:.0f} mA — verify the supply"})
    else:
        label = "Modeled supply draw" if any(c["id"] == "unmodeled_connector" for c in checks) else "Supply draw"
        checks.append({"id": "bus_current", "status": "pass",
                       "label": f"{label} {metrics['avgCurrentMa']:.1f} mA avg / "
                                f"{metrics['peakCurrentMa']:.1f} mA peak"})
    if model["ldo"]:
        checks.append({"id": "ldo_heat" if ldo_mw > 500 else "ldo_cool", "status": "warn" if ldo_mw > 500 else "pass",
                       "label": f"LDO dissipation {ldo_mw:.0f} mW"})

    names = list(waves)
    packed = _downsample([[round(times[i] * 1000, 3), *[round(waves[n][i], 3) for n in names]] for i in count])
    waveforms = {"tMs": [r[0] for r in packed]}
    waveforms.update({name: [r[1 + j] for r in packed] for j, name in enumerate(names)})
    result["measurement"] = {
        "steadyWindowMs": [PWR_WINDOW_S * 1000, times[-1] * 1000], "pwmCycles": 3,
        "avgCurrentMa": "Time-weighted steady-state mean",
        "peakCurrentMa": "Maximum over full transient including startup",
        "startupPeakCurrentMa": "Maximum before steady-state window",
    }
    return finish(checks, netlist, channels, waveforms)


def simulate_custom_netlist(project: Path | None, netlist: str, probes: list[str] | None = None) -> dict:
    """Run a user-supplied SPICE netlist with ngspice and return waveform channels."""
    if not netlist or not netlist.strip():
        raise ValueError("Netlist is empty")
    if len(netlist) > MAX_NETLIST_CHARS:
        raise ValueError(f"Netlist exceeds {MAX_NETLIST_CHARS // 1024} KB limit")

    # Strip any user .control / .end block so we safely control wrdata output inside a temp folder
    clean_lines = []
    in_ctrl = False
    for line in netlist.splitlines():
        low = line.strip().lower()
        if low.startswith(".control"):
            in_ctrl = True
            continue
        if in_ctrl:
            if low.startswith(".endc"):
                in_ctrl = False
            continue
        if low == ".end":
            continue
        clean_lines.append(line)

    # Infer probes if omitted: collect node names from voltage/resistor/cap/inductor lines
    chosen = [p.strip() for p in (probes or []) if p and p.strip()]
    if not chosen:
        nodes = []
        for line in clean_lines[1:]:
            s = line.strip()
            if not s or s.startswith(("*", ".", "+")):
                continue
            toks = s.split()
            if len(toks) >= 3:
                for tok in toks[1:3]:
                    if tok != "0" and tok.lower() != "gnd" and tok not in nodes and re.fullmatch(r"[A-Za-z0-9_]+", tok):
                        nodes.append(tok)
        chosen = [f"v({n})" for n in nodes[:3]] or ["v(1)"]

    # Detect existing .tran line or add a clean default
    tran_line = None
    for line in clean_lines:
        if line.strip().lower().startswith(".tran "):
            tran_line = line.strip()[1:]
            break
    body = "\n".join(l for l in clean_lines if not l.strip().lower().startswith(".tran "))
    tran_cmd = tran_line or "tran 50u 10m 0 50u uic"

    with tempfile.TemporaryDirectory(prefix="t3build_custom_spice_") as tmp:
        wr_path = Path(tmp) / "custom.dat"
        probe_expr = " ".join(chosen[:3])
        wrapped = f"""{body}
.{tran_cmd}

.control
set wr_singlescale
set wr_vecnames
run
wrdata {wr_path.name} {probe_expr}
quit
.endc
.end
"""
        rows, _log = _run_ngspice(wrapped, wr_path)

    n_sig = min(len(chosen), len(rows[0]) - 1) if rows else 0
    times = [r[0] for r in rows]
    packed = _downsample([[round(r[0] * 1000.0, 4), *[round(r[1 + k], 4) for k in range(n_sig)]] for r in rows])
    colors = ("#38bdf8", "#d97757", "#4ade80")
    channels = []
    wf: dict[str, list[float]] = {"tMs": [r[0] for r in packed]}
    metrics = {}
    for k in range(n_sig):
        key = f"ch{k}"
        lbl = chosen[k]
        vals = [r[1 + k] for r in packed]
        wf[key] = vals
        unit = "A" if lbl.lower().startswith("i(") else "V"
        channels.append({"key": key, "label": lbl, "unit": unit, "color": colors[k % len(colors)]})
        # Measured on every solver point: the display samples can miss a short pulse.
        raw = [r[1 + k] for r in rows]
        avg = _time_average(times, raw, times[0]) if times[-1] > times[0] else sum(raw) / len(raw)
        metrics[f"{lbl}_avg"] = round(avg, 4)
        metrics[f"{lbl}_peak"] = round(max(raw, key=abs), 4)
        metrics[f"{lbl}_min"] = round(min(raw), 4)

    result = {
        "ok": True,
        "kind": "custom_spice",
        "engine": ngspice_version(),
        "metrics": metrics,
        "verdict": "pass",
        "checks": [{"id": "spice_converged", "status": "pass", "label": f"Converged cleanly ({len(rows)} time points)"}],
        "channels": channels,
        "waveforms": wf,
        "netlist": netlist,
    }
    if project is not None:
        proj = Path(project)
        inputs = proj / "inputs"
        inputs.mkdir(parents=True, exist_ok=True)
        (inputs / "circuit.cir").write_text(wrapped, encoding="utf-8")
        _save_last(proj, result)
    return result


def main(argv: list[str]) -> dict:
    """CLI entrypoint for `t3build circuit ...`."""
    import argparse

    parser = argparse.ArgumentParser(prog="t3build circuit", description="ngspice electronic circuit & co-simulation")
    sub = parser.add_subparsers(dest="sub", required=True)

    p_st = sub.add_parser("status", help="Check ngspice availability and last simulation")
    p_st.add_argument("project", type=Path, nargs="?")

    p_sim = sub.add_parser("simulate", help="Run real SPICE PWM motor driver transient simulation")
    p_sim.add_argument("project", type=Path)
    p_sim.add_argument("--preset", choices=tuple(MOTOR_PRESETS), default="n20_6v")
    p_sim.add_argument("--supply-v", type=float, default=None)
    p_sim.add_argument("--pwm-duty", type=float, default=75.0)
    p_sim.add_argument("--pwm-freq", type=float, default=2000.0)
    p_sim.add_argument("--load-torque", type=float, default=18.0, help="Mechanical load torque in mN·m")
    p_sim.add_argument("--current-limit", type=float, default=1500.0, help="Supply current limit in mA")
    p_sim.add_argument("--no-diode", action="store_true", help="Omit flyback Schottky diode (test kickback fault)")
    p_sim.add_argument("--duration-ms", type=float, default=12.0)

    p_pcb = sub.add_parser("from-pcb", help="Simulate the SPICE power tree of the project's board")
    p_pcb.add_argument("project", type=Path)
    p_pcb.add_argument("--supply-v", type=float, default=None, help="Default: the voltage the board's rails are named after")
    p_pcb.add_argument("--load-duty", type=float, default=NOMINAL_DUTY)

    p_net = sub.add_parser("netlist", help="Run a custom .cir SPICE netlist file")
    p_net.add_argument("project", type=Path)
    p_net.add_argument("--file", type=Path, required=True)
    p_net.add_argument("--probe", action="append", default=[])

    args = parser.parse_args(argv)
    if args.sub == "status":
        return status(args.project)
    if args.sub == "simulate":
        return simulate_motor_driver(
            args.project,
            preset=args.preset,
            supply_v=args.supply_v,
            pwm_duty=args.pwm_duty,
            pwm_freq_hz=args.pwm_freq,
            load_torque_mnm=args.load_torque,
            current_limit_ma=args.current_limit,
            flyback_diode=not args.no_diode,
            duration_ms=args.duration_ms,
        )
    if args.sub == "from-pcb":
        from . import pcb_gen

        result = simulate_pcb_power_tree(args.project, supply_v=args.supply_v, load_duty=args.load_duty)
        return {**result, "order": pcb_gen.order_state(args.project)}
    code = args.file.read_text(encoding="utf-8", errors="replace")
    return simulate_custom_netlist(args.project, code, probes=args.probe or None)

