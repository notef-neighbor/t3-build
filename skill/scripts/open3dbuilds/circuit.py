"""Real SPICE electronic circuit simulation (ngspice) + MuJoCo 4.2 mechatronics co-simulation.

Supports four workflows in T3 Build:
1. Real-part electro-mechanical motor driver simulation (USB-C / LiPo supply, AO3400 / IRLZ44N MOSFET
   PWM stage, 1N5819 flyback diode, N20 / 130 / 370 DC motor R-L-back-EMF model) with thermal,
   overcurrent, and flyback checks + direct steady-state RPM & torque output for MuJoCo 4.2 Live.
2. Auto-synthesized power-tree & load SPICE simulation directly from an imported EasyEDA / KiCad PCB
   (`pcb_spec.json`), inspecting real regulator, charger, boost, MOSFET, and decoupling parts.
3. Custom SPICE netlist evaluation (`inputs/circuit.cir`) returning multi-channel waveforms.
4. Gadget rail, LED, and GPIO transient checks for firmware feedback.
"""

from __future__ import annotations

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
    },
}

MAX_NETLIST_CHARS = 128 * 1024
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
        cir = proj / "inputs" / "circuit.cir"
        if cir.is_file():
            text = cir.read_text(encoding="utf-8", errors="replace")
            if len(text) <= MAX_NETLIST_CHARS:
                result["netlist"] = text
    return result


def load_result(project: Path) -> dict | None:
    path = Path(project) / "circuit_sim.json"
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else None
    except (OSError, ValueError):
        return None


def _save_result(project: Path, result: dict) -> Path:
    proj = Path(project)
    proj.mkdir(parents=True, exist_ok=True)
    out = proj / "circuit_sim.json"
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    return out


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

    v_sup = float(supply_v if supply_v is not None else spec["ratedV"])
    if not 1.8 <= v_sup <= 36.0:
        raise ValueError("supply_v must be between 1.8 V and 36.0 V")
    duty = max(0.0, min(100.0, float(pwm_duty)))
    freq = max(200.0, min(50000.0, float(pwm_freq_hz)))
    load_nm = max(0.0, float(load_torque_mnm)) / 1000.0
    limit_ma = max(50.0, float(current_limit_ma))
    dur_ms = max(2.0, min(200.0, float(duration_ms)))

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
        _save_result(proj, result)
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
        _save_result(project, result)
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

    p_pcb = sub.add_parser("from-pcb", help="Auto-synthesize and simulate SPICE power tree from pcb_spec.json")
    p_pcb.add_argument("project", type=Path)
    p_pcb.add_argument("--supply-v", type=float, default=5.0)
    p_pcb.add_argument("--load-duty", type=float, default=65.0)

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
        return simulate_pcb_power_tree(args.project, supply_v=args.supply_v, load_duty=args.load_duty)
    code = args.file.read_text(encoding="utf-8", errors="replace")
    return simulate_custom_netlist(args.project, code, probes=args.probe or None)



def simulate_pcb_power_tree(project: Path, *, supply_v: float = 5.0, load_duty: float = 65.0) -> dict:
    """Auto-generate and simulate a real SPICE power-tree netlist from the project's `pcb_spec.json`."""
    proj = Path(project)
    spec = easyeda._load_spec(proj)
    if spec is None:
        raise ValueError("No pcb_spec.json found in this project. Import a KiCad/EasyEDA board first.")

    comps = spec.get("components") or []
    labels = [(c.get("ref", ""), (c.get("label") or c.get("package") or "").upper()) for c in comps]

    has_usb = any("USB" in lbl or c.get("kind") == "usb_c" for c in (spec.get("connectors") or []) for _, lbl in [(0, "")]) or any("USB" in lbl or "CC1" in ref.upper() for ref, lbl in labels)
    has_chg = any("CHG" in ref.upper() or "BQ24" in lbl or "TP4056" in lbl for ref, lbl in labels)
    has_bst = any("BST" in ref.upper() or "TPS61" in lbl or "BOOST" in lbl for ref, lbl in labels)
    has_amp = any("AMP" in ref.upper() or "MAX983" in lbl or "SPK" in ref.upper() for ref, lbl in labels)
    has_fet = any(ref.upper().startswith("Q") or "AO3400" in lbl for ref, lbl in labels)
    cap_count = sum(1 for ref, _ in labels if ref.upper().startswith("C"))
    res_count = sum(1 for ref, _ in labels if ref.upper().startswith("R"))

    v_in = max(3.3, min(20.0, float(supply_v)))
    duty = max(5.0, min(100.0, float(load_duty)))
    c_bulk_u = max(22.0, min(470.0, 22.0 + cap_count * 10.0))
    r_3v3_load = 26.0 if not has_amp else 16.0  # ~125–200 mA logic + amp rail
    r_aux_load = 22.0 if has_bst else 45.0
    # The switch crosses its threshold on both 10 us ramps.
    t_pw = 0.002 * (duty / 100.0) - 10e-6
    pwm = "DC 3.3" if duty == 100 else f"PULSE(0 3.3 2.5m 10u 10u {t_pw:.6e} 2m)"

    board_name = spec.get("source", {}).get("board") or spec.get("source", {}).get("file") or proj.name

    with tempfile.TemporaryDirectory(prefix="t3build_pcb_spice_") as tmp:
        wr_path = Path(tmp) / "pcb_wave.dat"
        netlist = f"""* T3 Build Auto-Synthesized PCB Power Tree — {board_name}
* Detected: {len(comps)} parts ({res_count} R, {cap_count} C) | USB={has_usb} CHG={has_chg} BST={has_bst} AMP={has_amp} FET={has_fet}
Vusb vbus_src 0 PULSE(0 {v_in:.3f} 0.2m 0.3m 0.3m 12m 20m)
Rusb vbus_src vbus 0.18
Cbus vbus 0 {c_bulk_u:.1f}u IC=0

* LDO pass current from VBUS, 250 mV dropout and 0.22 ohm output resistance
Vpass vbus passin 0
Bldo passin v3v3 I=max(0,(min(3.3,v(vbus)-0.25)-v(v3v3))/0.22)
C3v3 v3v3 0 {max(10.0, cap_count * 4.7):.1f}u IC=0
Rload_3v3 v3v3 0 {r_3v3_load:.2f}

* Switched Peripheral / Backlight / Audio Load (PWM MOSFET stage)
Vpwm pwm_g 0 {pwm}
Sload vbus load_sw pwm_g 0 SW_FET
Rload_aux load_sw 0 {r_aux_load:.2f}

.model SW_FET SW(Vt=1.4 Vh=0.1 Ron=0.055 Roff=1e6)

.control
set wr_singlescale
set wr_vecnames
tran 25u 10m 0 25u uic
wrdata {wr_path.name} v(vbus) v(v3v3) i(Vusb) v(load_sw) i(Vpass) v(vbus_src)
quit
.endc
.end
"""
        rows, _log = _run_ngspice(netlist, wr_path)

    if len(rows[-1]) != 7 or rows[-1][0] < 0.009999:
        raise ValueError("Incomplete PCB power transient")
    times, v_bus, v_3v3, source_i, v_sw, pass_i, v_src = zip(*rows)
    times_ms = [t * 1000 for t in times]
    i_bus_ma = [-i * 1000 for i in source_i]
    # Ignore USB ramp and first switching transient. Measure three complete 2 ms periods.
    start = 0.004
    vbus_avg = _time_average(times, v_bus, start)
    v33_avg = _time_average(times, v_3v3, start)
    v33_min = min(v for t, v in zip(times, v_3v3) if t >= start)
    ibus_avg = _time_average(times, i_bus_ma, start)
    ibus_peak = max(i_bus_ma)
    startup_peak = max(i for t, i in zip(times, i_bus_ma) if t < start)
    input_mw = _time_average(times, [v * i for v, i in zip(v_src, i_bus_ma)], start)
    load_mw = _time_average(times, [
        1000 * (v**2 / r_3v3_load + sw**2 / r_aux_load) for v, sw in zip(v_3v3, v_sw)
    ], start)
    ldo_mw = _time_average(times, [
        1000 * (bus - rail) * i for bus, rail, i in zip(v_bus, v_3v3, pass_i)
    ], start)

    checks = []
    if 3.15 <= v33_min <= 3.45:
        checks.append({"id": "rail_3v3", "status": "pass", "label": f"3.3V rail stable ({v33_avg:.2f} V avg, {v33_min:.2f} V min)"})
    else:
        checks.append({"id": "rail_3v3", "status": "fail", "label": f"3.3V rail brownout ({v33_min:.2f} V min < 3.15 V)"})

    if ibus_peak > 1500.0:
        checks.append({"id": "inrush", "status": "warn", "label": f"Inrush / peak current {ibus_peak:.0f} mA — verify USB-C CC & soft-start"})
    else:
        checks.append({"id": "bus_current", "status": "pass", "label": f"USB bus draw {ibus_avg:.0f} mA steady avg / {ibus_peak:.0f} mA overall peak"})

    if ldo_mw > 500.0:
        checks.append({"id": "ldo_heat", "status": "warn", "label": f"LDO dissipation {ldo_mw:.0f} mW — check thermal via stitching"})
    else:
        checks.append({"id": "ldo_cool", "status": "pass", "label": f"LDO thermal loss {ldo_mw:.0f} mW (safe)"})

    verdict = "fail" if any(c["status"] == "fail" for c in checks) else "warn" if any(c["status"] == "warn" for c in checks) else "pass"
    packed = _downsample(
        [[round(times_ms[i], 3), round(v_bus[i], 3), round(v_3v3[i], 3), round(i_bus_ma[i], 1)]
         for i in range(len(times_ms))]
    )

    result = {
        "ok": True,
        "kind": "pcb_power",
        "engine": ngspice_version(),
        "board": board_name,
        "detected": {
            "components": len(comps),
            "resistors": res_count,
            "capacitors": cap_count,
            "usb": has_usb,
            "charger": has_chg,
            "boost": has_bst,
            "audioAmp": has_amp,
            "mosfet": has_fet,
        },
        "params": {"supplyV": round(v_in, 2), "loadDuty": round(duty, 1)},
        "measurement": {
            "steadyWindowMs": [start * 1000, times_ms[-1]], "pwmCycles": 3,
            "avgCurrentMa": "Time-weighted steady-state mean",
            "peakCurrentMa": "Maximum over full transient including startup",
            "startupPeakCurrentMa": "Maximum before steady-state window",
        },
        "metrics": {
            "startupPeakCurrentMa": round(startup_peak, 1),
            "inputPowerMw": round(input_mw, 1),
            "loadPowerMw": round(load_mw, 1),
            "vBusAvgV": round(vbus_avg, 3),
            "v3v3AvgV": round(v33_avg, 3),
            "v3v3MinV": round(v33_min, 3),
            "avgCurrentMa": round(ibus_avg, 1),
            "peakCurrentMa": round(ibus_peak, 1),
            "ldoLossMw": round(ldo_mw, 1),
            "steadyRpm": 0.0,
        },
        "verdict": verdict,
        "checks": checks,
        "channels": [
            {"key": "vBus", "label": "V_bus", "unit": "V", "color": "#38bdf8"},
            {"key": "v3v3", "label": "V_3V3", "unit": "V", "color": "#4ade80"},
            {"key": "iBusMa", "label": "I_bus", "unit": "mA", "color": "#d97757"},
        ],
        "waveforms": {
            "tMs": [r[0] for r in packed],
            "vBus": [r[1] for r in packed],
            "v3v3": [r[2] for r in packed],
            "iBusMa": [r[3] for r in packed],
        },
        "netlist": netlist,
    }
    inputs = proj / "inputs"
    inputs.mkdir(parents=True, exist_ok=True)
    (inputs / "circuit.cir").write_text(netlist, encoding="utf-8")
    _save_result(proj, result)
    return result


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
        metrics[f"{lbl}_avg"] = round(sum(vals) / max(len(vals), 1), 4)
        metrics[f"{lbl}_peak"] = round(max(vals, key=abs), 4)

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
        _save_result(proj, result)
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

    p_pcb = sub.add_parser("from-pcb", help="Auto-synthesize and simulate SPICE power tree from pcb_spec.json")
    p_pcb.add_argument("project", type=Path)
    p_pcb.add_argument("--supply-v", type=float, default=5.0)
    p_pcb.add_argument("--load-duty", type=float, default=65.0)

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
        return simulate_pcb_power_tree(args.project, supply_v=args.supply_v, load_duty=args.load_duty)
    code = args.file.read_text(encoding="utf-8", errors="replace")
    return simulate_custom_netlist(args.project, code, probes=args.probe or None)

