"""EasyEDA and Sculta inside the Studio: the work behind its `PCB` and `Sculta` tabs.

`studio_server` checks who asks and hands the JSON body to `Tools.run`. Nothing here knows about HTTP
except the status codes. `board_summary` and `sculta_source` also feed the page itself (`t3_preview`).
"""

from __future__ import annotations

import base64
import binascii
import json
import math
import os
import re
import secrets
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from urllib.parse import quote, unquote

from . import circuit, easyeda, pcb_gen, pipeline, sculta_bridge
try:
    from . import firmware as firmware_mod
except ImportError:
    firmware_mod = None

ENGINE = Path(__file__).resolve().parents[1] / "engine.py"
MAX_UPLOAD = 25 * 2**20  # bytes of a board file, before Base64
MAX_CODE = 256 * 1024  # characters of a Sculta script. The page carries it inline
MAX_JSON = MAX_CODE * 6 + 64 * 1024  # JSON may write one character as six
MAX_IMPORT_JSON = MAX_UPLOAD * 4 // 3 + 64 * 1024
PATIENCE = 2.0  # seconds to wait for another action before answering "busy"

QUAD, BLUEPRINT, PREVIEW = "sculta_quad.png", "blueprint.svg", "sculta_preview.png"
PCB_LAYOUT, SCHEMATIC = "pcb_layout.svg", "schematic.svg"
ARTIFACT_FILES = (QUAD, BLUEPRINT, PREVIEW, PCB_LAYOUT, SCHEMATIC)
ARTIFACT_FOLDERS = ("exports", "easyeda", "pcb_mfg")
ORDER_ROUTES = ("/pcb/", "/circuit/", "/easyeda/")  # what may change the order state, or shows it
LIDS = ("auto", "screw", "snap")
TALLEST = 8  # components whose height decides the size of a case
LISTED = 16  # with the connectors and those of unknown height


class Refused(ValueError):
    """An answer that is no success. `more` goes into the JSON next to the message."""

    def __init__(self, message, status=400, **more):
        super().__init__(message)
        self.status, self.more = status, more


def explain(exc):
    return (str(exc) if isinstance(exc, ValueError) else f"{type(exc).__name__}: {exc}")[:800]


def publish(project: Path) -> dict:
    """`pipeline.build` in a process of its own → the report of the new version.

    gmsh ends the whole process when a second thread uses it, and the CAD kernel may crash on a hard
    fillet. Neither may take the Studio with it.
    """
    done = subprocess.run(
        [sys.executable, str(ENGINE), "build", str(project)],
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        env={**os.environ, "PYTHONUTF8": "1"},
        check=False,
    )
    if done.returncode < 0 or done.returncode >= 0xC0000000:
        raise ValueError(f"The CAD kernel crashed ({done.returncode}). Simplify the last change")
    if done.returncode:
        lines = [line for line in done.stderr.splitlines() if line.strip()]
        raise ValueError(lines[-1] if lines else f"The CAD engine stopped with code {done.returncode}")
    return pipeline.read_json(pipeline.versions(project)[-1] / "files/report.json")


# What the page shows ---------------------------------------------------------------------------


def board_summary(project: Path) -> dict | None:
    """The board without its outlines, None without a board, or {"error"} for a damaged file."""
    try:
        spec = easyeda._load_spec(project)
    except (OSError, ValueError) as exc:
        return {"error": explain(exc)}
    if spec is None:
        return None
    board, source, parts = spec["board"], spec["source"], spec["components"]
    plugs = {c["ref"] for c in spec["connectors"]}
    ranked = sorted(parts, key=lambda p: -p["height"])
    key = ranked[:TALLEST] + [p for p in ranked[TALLEST:] if p["ref"] in plugs or p["heightSource"] == "default"]
    shown = sorted(key[:LISTED], key=lambda p: -p["height"])
    return {
        "size": board["size"],
        "thickness": board["thickness"],
        "thicknessSource": board["thicknessSource"],
        "source": {k: source.get(k) for k in ("kind", "file", "board")},
        "holes": len(spec["mountingHoles"]),
        "cutouts": len(board["cutouts"]),
        "connectors": [{k: c[k] for k in ("ref", "kind", "side")} for c in spec["connectors"]],
        "componentCount": len(parts),
        "components": [
            {k: p[k] for k in ("ref", "label", "package", "side", "height", "heightSource")} for p in shown
        ],
        "warnings": spec["warnings"][:12],
        "used": reads(design_text(project), "pcb_spec.json"),
        "mfg": pcb_gen.mfg_summary(project),
    }


def sculta_source(project: Path) -> dict:
    """The script to edit: the draft of the Studio, or what a later `sculta eval` brought in."""
    inputs = project / "inputs"
    found = [p for p in (inputs / "sculta_source.sculta", inputs / "sculta_model.sculta") if p.is_file()]
    result = {"available": sculta_bridge.find_sculta() is not None, "code": ""}
    if found:
        code = max(found, key=lambda p: p.stat().st_mtime_ns).read_text(encoding="utf-8", errors="replace")
        result.update({"code": code} if len(code) <= MAX_CODE else {"tooLong": True})
    result["scale"] = sculta_manifest(project).get("scale", 1.0)
    return result


def circuit_summary(project: Path) -> dict:
    """ngspice status, motor presets, last simulation waveforms and saved netlist."""
    return circuit.status(project)


def firmware_summary(project: Path) -> dict:
    """Compiled C/Arduino HIL firmware status, code draft, and last framebuffer state."""
    if firmware_mod is None:
        return {"ok": True, "available": False, "compiled": False, "code": ""}
    try:
        return firmware_mod.status(project)
    except Exception as exc:
        return {"ok": False, "available": False, "error": explain(exc)}


def sculta_manifest(project: Path) -> dict:
    """What the last evaluated script produced."""
    try:
        found = json.loads((project / "inputs" / "sculta_model.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return found if isinstance(found, dict) else {}


# design.py ---------------------------------------------------------------------------------------


def design_text(project: Path) -> str | None:
    file = project / "design.py"
    return file.read_text(encoding="utf-8", errors="replace") if file.is_file() else None


def reads(design, name):
    return bool(design) and name in design


def untouched(design):
    """A generated design.py that nobody edited holds no work of anyone, so it may be replaced unasked."""
    return design == sculta_bridge.DESIGN or design in {easyeda.DESIGN.replace("@@LID@@", lid) for lid in LIDS}


# Files -------------------------------------------------------------------------------------------


def artifact(project: Path, name: str) -> Path | None:
    """A generated file next to the versions, or None for everything else in the project."""
    parts = unquote(name).split("/")
    if any(not p or p.startswith(".") or "\\" in p or not p.isprintable() for p in parts):
        return None
    if len(parts) == 1 and parts[0] in ARTIFACT_FILES:
        base = project / parts[0]
    elif len(parts) > 1 and parts[0] in ARTIFACT_FOLDERS:
        base = project / parts[0]
    else:
        return None
    try:
        # A link leads out of `base`, because only the target is resolved.
        target = project.joinpath(*parts).resolve()
        return target if target.is_relative_to(base) and target.is_file() else None
    except (OSError, ValueError):
        return None


def entry(project, path):
    name = path.relative_to(project).as_posix()
    return {"name": name, "url": "/artifact/" + quote(name), "bytes": path.stat().st_size}


def outputs(project, *names, since=0.0):
    """What was generated before. `stale` marks files older than `since`."""
    found = []
    for name in names:
        path = project / name
        for file in sorted(path.iterdir()) if path.is_dir() else [path]:
            if artifact(project, file.relative_to(project).as_posix()):
                found.append({**entry(project, file), "stale": file.stat().st_mtime < since})
    return found


def stamps(folder):
    return {p: p.stat().st_mtime_ns for p in folder.iterdir() if p.is_file()} if folder.is_dir() else {}


# Reading a request -------------------------------------------------------------------------------


def flag(data, key, default=False):
    value = data.get(key, default)
    if not isinstance(value, bool):
        raise Refused(f"{key} must be true or false")
    return value


def text(data, key, limit=200):
    value = data.get(key)
    if value is None or value == "":
        return None
    if not isinstance(value, str) or len(value) > limit:
        raise Refused(f"{key} must be text of at most {limit} characters")
    return value


def number(data, key, default=None):
    value = data.get(key)
    if value is None:
        return default
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise Refused(f"{key} must be a number")
    return value


def upload(data):
    """(safe file name, content) of an uploaded board."""
    given, encoded = data.get("filename"), data.get("content_b64")
    if not isinstance(given, str) or not isinstance(encoded, str):
        raise Refused("Expected filename and content_b64")
    # Only the last part of a path counts. The end holds the extension, so a long name loses its start.
    name = "".join(c for c in re.split(r"[/\\]", given)[-1] if c.isprintable()).strip(" .")[-80:] or "board"
    try:
        content = base64.b64decode(encoded, validate=True)
    except (binascii.Error, ValueError) as exc:
        raise Refused("content_b64 is not Base64") from exc
    if len(content) > MAX_UPLOAD:
        raise Refused(f"The file is larger than {MAX_UPLOAD // 2**20} MB", 413)
    if not content:
        raise Refused("The file is empty")
    return name, content


# Actions -----------------------------------------------------------------------------------------


class Tools:
    def __init__(self, project: Path, live, built=lambda: None):
        """`built` is called after every new version."""
        self.project, self.live, self.built = project, live, built
        self.lock = threading.Lock()
        self.actions = {
            "/easyeda/start-bridge": self.start_bridge,
            "/easyeda/pull": self.pull,
            "/easyeda/import": self.import_board,
            "/easyeda/update-heights": self.update_heights,
            "/easyeda/enclosure": self.enclosure,
            "/easyeda/export-outline": self.export_outline,
            "/sculta/eval": self.sculta_eval,
            "/sculta/render": self.sculta_render,
            "/sculta/draw": self.sculta_draw,
            "/sculta/convert": self.sculta_convert,
            "/circuit/simulate": self.circuit_simulate,
            "/circuit/from-pcb": self.circuit_from_pcb,
            "/circuit/netlist": self.circuit_netlist,
            "/circuit/gadget": self.circuit_gadget,
            "/pcb/generate": self.pcb_generate,
            "/firmware/flash": self.firmware_flash,
            "/firmware/step": self.firmware_step,
        }
        self.reports = {
            "/easyeda/status": self.easyeda_status,
            "/sculta/status": self.sculta_status,
            "/circuit/status": self.circuit_status,
            "/pcb/status": self.pcb_status,
            "/firmware/status": self.firmware_status,
        }

    def limit(self, path):
        return MAX_IMPORT_JSON if path == "/easyeda/import" else MAX_JSON

    def report(self, path):
        """(status code, answer) of a GET route."""
        return self._answer(path, self.reports[path])

    def run(self, path, data):
        """(status code, answer) of a POST route. They write to the same files, so one runs at a time."""
        if not self.lock.acquire(timeout=PATIENCE):
            return 409, {"ok": False, "code": "busy", "error": "Another action is still running"}
        try:
            return self._answer(path, self.actions[path], data)
        finally:
            self.lock.release()

    def _answer(self, path, action, *data):
        code, answer = self._do(action, *data)
        # Also with a failure: an action that stops halfway may have changed the files.
        if path.startswith(ORDER_ROUTES):
            answer = {**answer, "order": pcb_gen.order_state(self.project)}
        return code, answer

    def _do(self, action, *data):
        try:
            return 200, action(*data)
        except Refused as exc:
            return exc.status, {**exc.more, "ok": False, "error": explain(exc)}
        # design.py is somebody's program and may also raise SystemExit.
        except (Exception, SystemExit) as exc:
            return 422, {"ok": False, "error": explain(exc)}

    def _build(self, answer):
        """Publish a new version. What was done before stays done if the design fails."""
        key, began, problem = secrets.token_hex(3), time.time(), None
        with self.live.exclusive():
            self.live.heal()
            self.live.emit("run.start", run=key, kind="build", by="user", pid=os.getpid())
            try:
                report = publish(self.project)
            except Exception as exc:
                problem = explain(exc)
            finally:
                self.live.emit(
                    "run.end",
                    run=key,
                    ok=not problem,
                    seconds=round(time.time() - began, 1),
                    **({"error": {"message": problem}} if problem else {}),
                )
        if problem:
            raise Refused(problem, 422, **{**answer, "stage": "build", "built": None})
        self.built()
        return {**answer, "built": report["version"], "printWarnings": report["printWarnings"]}

    def _finish(self, answer, build):
        return self._build(answer) if build and answer["ok"] and not answer.get("needsForce") else answer

    # EasyEDA ---------------------------------------------------------------------------------

    def easyeda_status(self):
        return {
            **easyeda.status(),
            "spec": board_summary(self.project),
            "pcbGen": pcb_gen.mfg_summary(self.project),
            "outputs": outputs(self.project, "easyeda", "pcb_mfg"),
        }

    def start_bridge(self, _):
        easyeda.start_bridge()
        return self.easyeda_status()

    def _with_board(self, answer, enclosure, force, build):
        """After a new board: add the case if it is wanted, then build."""
        design = design_text(self.project)
        if answer["ok"] and enclosure and "design" not in answer and not reads(design, "pcb_spec.json"):
            if design is None or force or untouched(design):
                made = easyeda.scaffold_enclosure(self.project, force=design is not None)
                answer = {**answer, **{k: made[k] for k in ("design", "lid", "backup") if k in made}}
                answer["warnings"] = made["warnings"]  # without the remark that design.py was kept
            else:
                answer = {**answer, **self._own_design("the case")}
        if answer["ok"]:
            answer = {**answer, "summary": board_summary(self.project)}
        return self._finish(answer, build)

    def _own_design(self, what):
        return {
            "needsForce": True,
            "built": None,
            "hint": f"design.py is a design of its own, so {what} was not written. force replaces it and keeps a copy",
        }

    def pull(self, data):
        enclosure, force, build = flag(data, "enclosure"), flag(data, "force"), flag(data, "build")
        answer = easyeda.pull(self.project, window=text(data, "window"), scaffold=enclosure)
        return self._with_board(answer, enclosure, force, build)

    def import_board(self, data):
        name, content = upload(data)
        enclosure, force, build = flag(data, "enclosure"), flag(data, "force"), flag(data, "build")
        board, thickness = text(data, "board"), number(data, "thickness")
        with tempfile.TemporaryDirectory(prefix="open3dbuilds-board-") as folder:
            file = Path(folder) / name
            file.write_bytes(content)
            answer = easyeda.import_pcb(self.project, file, board=board, thickness=thickness)
        return self._with_board(answer, enclosure, force, build)

    def _spec(self):
        spec = easyeda._load_spec(self.project)
        if spec is None:
            raise Refused("This project has no board yet. Import one or pull it from EasyEDA", 422)
        return spec

    def update_heights(self, data):
        heights, rebuild = data.get("heights"), flag(data, "rebuild")
        if not isinstance(heights, dict) or not heights:
            raise Refused('Expected heights like {"U1": 3.2}')
        spec = self._spec()
        parts = {p["ref"]: p for p in spec["components"]}
        unknown = sorted(set(heights) - set(parts))
        if unknown:
            raise Refused(f"No such component: {', '.join(unknown)[:200]}", 422)
        plugs = {c["ref"]: c for c in spec["connectors"]}
        border = easyeda._flatten(spec["board"]["outline"])
        for ref in heights:
            height, part = number(heights, ref), parts[ref]
            if height is None:
                raise Refused(f"{ref} must be a number")
            changed = {**part, "height": float(height), "heightSource": "user"}
            # Everything the import derived from the height follows it. A value set by hand stays.
            if part["keepout"] == (part["height"] >= 2.0 or ref in plugs):
                changed["keepout"] = height >= 2.0 or ref in plugs
            if ref in plugs:
                before, after = (
                    easyeda._connector(p, border, spec["board"]["thickness"]) or {} for p in (part, changed)
                )
                for key in ("zCenter", "opening"):
                    if key in before and key in after and _near(plugs[ref][key], before[key]):
                        plugs[ref][key] = after[key]
            part.update(changed)
        spec = easyeda.validate_spec(spec)
        easyeda._write_spec(self.project, spec)
        answer = {"ok": True, "updated": sorted(heights), "summary": board_summary(self.project)}
        return self._finish(answer, rebuild)

    def enclosure(self, data):
        lid, force, build = text(data, "lid") or "auto", flag(data, "force"), flag(data, "build")
        self._spec()
        design = design_text(self.project)
        if design is not None and not force and not untouched(design):
            asked = self._own_design("the case")
            return {**asked, "ok": False, "error": asked["hint"]}
        answer = easyeda.scaffold_enclosure(self.project, lid=lid, force=design is not None)
        return self._finish(answer, build)

    def export_outline(self, data):
        answer = easyeda.export_outline(
            self.project,
            part=text(data, "part"),
            push=flag(data, "push"),
            replace=flag(data, "replace"),
            window=text(data, "window"),
        )
        links = {k: entry(self.project, Path(v)) for k, v in answer["files"].items()}
        return {**answer, "urls": {k: v["url"] for k, v in links.items()}, "links": list(links.values())}

    # Sculta ----------------------------------------------------------------------------------

    def sculta_status(self):
        done = pipeline.versions(self.project)
        built = (done[-1] / "files/report.json").stat().st_mtime if done else 0.0
        source = sculta_source(self.project)
        return {
            **sculta_bridge.status(),
            "code": source["code"] or None,
            "scale": source["scale"],
            "outputs": outputs(self.project, PREVIEW) + outputs(self.project, QUAD, BLUEPRINT, "exports", since=built),
        }

    def sculta_eval(self, data):
        code, title = text(data, "code", MAX_CODE), text(data, "title")
        scale, force, build = number(data, "scale", 1.0), flag(data, "force"), flag(data, "build", True)
        if not code or not code.strip():
            raise Refused("The script is empty")
        inputs = self.project / "inputs"
        if inputs.is_symlink():
            raise Refused("inputs/ cannot be a symlink", 422)
        # Saved first, so that a script with a mistake in it is not lost.
        easyeda._write(inputs / "sculta_source.sculta", code)
        title = title or sculta_manifest(self.project).get("title")
        design = design_text(self.project)
        answer = sculta_bridge.eval_to_project(
            self.project, code=code, title=title, scale=scale, force=force or untouched(design)
        )
        if not reads(design_text(self.project), "sculta_model"):
            answer.update(self._own_design("the Sculta model"))
        answer["previewUrl"] = "/artifact/" + PREVIEW
        return self._finish(answer, build)

    def _drawn(self, answer, name):
        return {**answer, **entry(self.project, self.project / name)}

    def sculta_render(self, data):
        size, view = number(data, "size", 1024), text(data, "view") or "quad"
        return self._drawn(
            sculta_bridge.render_quad(self.project, out=self.project / QUAD, size=size, view=view), QUAD
        )

    def sculta_draw(self, data):
        out = self.project / BLUEPRINT
        return self._drawn(sculta_bridge.draw_blueprint(self.project, out=out, part=text(data, "part")), BLUEPRINT)

    def sculta_convert(self, data):
        formats = data.get("formats")
        if not isinstance(formats, list) or not all(isinstance(f, str) for f in formats):
            raise Refused('Expected formats like ["usdz", "obj"]')
        folder = self.project / "exports"
        before = stamps(folder)
        answer = sculta_bridge.convert_model(self.project, formats=formats, part=text(data, "part"))
        for info in answer["files"].values():
            info["url"] = entry(self.project, Path(info["path"]))["url"]
        # OBJ and glTF come with side files that belong to the download.
        written = sorted(p for p, stamp in stamps(folder).items() if before.get(p) != stamp)
        return {**answer, "links": [entry(self.project, p) for p in written]}

    # Circuit (ngspice SPICE + MuJoCo co-sim) -------------------------------------------------

    def circuit_status(self):
        return circuit.status(self.project)

    def circuit_simulate(self, data):
        return circuit.simulate_motor_driver(
            self.project,
            preset=text(data, "preset") or "n20_6v",
            supply_v=number(data, "supplyV"),
            pwm_duty=number(data, "pwmDuty", 75.0),
            pwm_freq_hz=number(data, "pwmFreqHz", 2000.0),
            load_torque_mnm=number(data, "loadTorqueMnm", 18.0),
            current_limit_ma=number(data, "currentLimitMa", 1500.0),
            flyback_diode=flag(data, "flybackDiode", True),
            duration_ms=number(data, "durationMs", 3.0),
        )

    def circuit_from_pcb(self, data):
        return circuit.simulate_pcb_power_tree(
            self.project,
            supply_v=number(data, "supplyV"),
            load_duty=number(data, "loadDuty", circuit.NOMINAL_DUTY),
        )

    def circuit_netlist(self, data):
        code = text(data, "netlist", circuit.MAX_NETLIST_CHARS)
        if not code:
            raise Refused("Netlist is empty")
        probes = data.get("probes")
        if probes is not None and (not isinstance(probes, list) or not all(isinstance(p, str) for p in probes)):
            raise Refused("probes must be a list of strings")
        return circuit.simulate_custom_netlist(self.project, code, probes=probes)

    def circuit_gadget(self, data):
        fn = getattr(circuit, "simulate_gadget_electrical", None)
        if fn is None:
            raise Refused("Gadget electrical simulator is not available yet", 503)
        return fn(
            self.project,
            supply_v=number(data, "supplyV", 5.0),
            backlight_pct=number(data, "backlightPct", 60.0),
            led_on=flag(data, "ledOn", True),
            led_r_ohm=number(data, "ledROhm", 330.0),
            wifi_tx=flag(data, "wifiTx", False),
            speaker_pct=number(data, "speakerPct", 0.0),
            motor_duty_pct=number(data, "motorDutyPct", 0.0),
            btn_pressed=flag(data, "btnPressed", False),
        )

    # Firmware HIL (Real clang-compiled C/Arduino + Live ngspice electrical feedback) ---------

    def _elec_from_gpio(self, gpio: dict | None, led_r_ohm: float = 330.0) -> dict | None:
        fn = getattr(circuit, "simulate_gadget_electrical", None)
        if fn is None or not circuit.find_ngspice() or not isinstance(gpio, dict):
            return None
        led = gpio.get("led") or [0, 0, 0]
        led_on = any(int(c) > 20 for c in led) if isinstance(led, list) else bool(led)
        btn_pressed = any(gpio.get(k) == 0 for k in ("btn_a", "btn_b", "btn_action"))
        try:
            return fn(
                self.project,
                supply_v=5.0,
                backlight_pct=float(gpio.get("backlightPct", 60.0)),
                led_on=led_on,
                led_r_ohm=float(led_r_ohm),
                wifi_tx=bool(gpio.get("wifiTx", False)),
                speaker_pct=float(gpio.get("speakerPct", 0.0)),
                motor_duty_pct=float(gpio.get("motorPwmPct", 0.0)),
                btn_pressed=btn_pressed,
            )
        except Exception as exc:
            return {"ok": False, "error": explain(exc)}

    def firmware_status(self):
        if firmware_mod is None:
            return {"ok": True, "available": False, "compiled": False, "code": ""}
        return firmware_mod.status(self.project)

    def firmware_flash(self, data):
        if firmware_mod is None:
            raise Refused("Firmware HIL engine is not installed", 503)
        code = text(data, "code", MAX_CODE)
        language = text(data, "language") or "auto"
        res = firmware_mod.flash(self.project, code=code, language=language)
        if not res.get("ok"):
            return res
        st = res.get("state") or {}
        elec = self._elec_from_gpio(st.get("gpio"), number(data, "ledROhm", 330.0))
        if elec:
            res["electrical"] = elec
        return res

    def firmware_step(self, data):
        if firmware_mod is None:
            raise Refused("Firmware HIL engine is not installed", 503)
        buttons = data.get("buttons") if isinstance(data.get("buttons"), dict) else None
        touch = data.get("touch") if isinstance(data.get("touch"), dict) else None
        enc = int(number(data, "encoderDelta", 0) or 0)
        dt_ms = int(number(data, "dtMs", 60) or 60)
        reset = flag(data, "reset", False)
        run_elec = flag(data, "checkElectrical", True)
        led_r = float(number(data, "ledROhm", 330.0) or 330.0)
        v3v3 = float(number(data, "v3v3", 3.28) or 3.28)
        total_ma = float(number(data, "totalMa", 95.0) or 95.0)
        brownout = flag(data, "brownout", False)
        st = firmware_mod.step(
            self.project,
            buttons=buttons,
            touch=touch,
            encoder_delta=enc,
            dt_ms=dt_ms,
            reset=reset,
            v3v3=v3v3,
            total_ma=total_ma,
            brownout=brownout,
        )
        if run_elec and st.get("ok"):
            elec = self._elec_from_gpio(st.get("gpio"), led_r)
            if elec:
                st["electrical"] = elec
                if elec.get("brownout") and not brownout:
                    # Inject real ngspice brownout straight back into the MCU firmware!
                    m = elec.get("metrics") or {}
                    st2 = firmware_mod.step(
                        self.project,
                        buttons=buttons,
                        touch=touch,
                        encoder_delta=0,
                        dt_ms=40,
                        v3v3=float(m.get("v3v3MinV", 2.75)),
                        total_ma=float(m.get("totalCurrentMa", 520.0)),
                        brownout=True,
                    )
                    st2["electrical"] = elec
                    st2["brownoutEvent"] = {
                        "v3v3MinV": float(m.get("v3v3MinV", 2.75)),
                        "totalCurrentMa": float(m.get("totalCurrentMa", 520.0)),
                        "t": round(time.time(), 3),
                    }
                    return st2
            elif getattr(circuit, "find_ngspice", None) and not circuit.find_ngspice():
                st["electricalStatus"] = "uncalculated"
        return st

    # Code-to-PCB Manufacturing Pack (Pure-Rust t3-pcb -> JLCPCB + KiCad + Enclosure) --------

    def pcb_status(self):
        return pcb_gen.mfg_summary(self.project)

    def pcb_generate(self, data):
        template = text(data, "template") or "pwm_motor_controller"
        spec = data.get("spec")
        if spec is not None and not isinstance(spec, dict):
            raise Refused("spec must be a JSON object")
        enclosure = flag(data, "enclosure", True)
        simulate = flag(data, "simulate", True)
        force = flag(data, "force", False)
        build = flag(data, "build", False)
        design = design_text(self.project)
        allow_overwrite = force or design is None or untouched(design)
        res = pcb_gen.generate_pcb(
            self.project,
            template=template,
            spec=spec,
            enclosure=enclosure and allow_overwrite,
            simulate=simulate,
            force_enclosure=allow_overwrite and design is not None,
        )
        res["mfg"] = pcb_gen.mfg_summary(self.project)
        res["summary"] = board_summary(self.project)
        if enclosure and not allow_overwrite:
            res.update(self._own_design("the case"))
        return self._finish(res, build)


def _near(a, b):
    a, b = (v if isinstance(v, (list, tuple)) else [v] for v in (a, b))
    return len(a) == len(b) and all(math.isclose(x, y, abs_tol=0.01) for x, y in zip(a, b))
