"""Firmware test bench: compiles C or Arduino-style code for this computer and steps it tick by tick.

`flash` saves PROJECT/inputs/firmware.c and compiles it with clang together with
assets/firmware/t3_hal.h into PROJECT/.live/fw_bin. `step` sends one tick of buttons, touch, dial and
supply voltage to that program and returns its pins, serial output and screen as a PNG data URL.

The firmware runs as a normal process with the rights of the user. There is no sandbox, so flash only
code you would also run yourself. Standard library only, Python 3.9 or later.
"""

from __future__ import annotations

import atexit
import base64
import hashlib
import json
import math
import os
import re
import select
import shutil
import struct
import subprocess
import threading
import time
import zlib
from pathlib import Path

ASSETS = Path(__file__).resolve().parents[2] / "assets" / "firmware"
HAL = ASSETS / "t3_hal.h"
HAL_RS = ASSETS / "t3_hal.rs"
STARTER = ASSETS / "starter_gadget.c"
STARTER_RS = ASSETS / "starter_gadget.rs"

SCREEN_W, SCREEN_H = 240, 160
BUTTONS = ("btn_a", "btn_b", "btn_action")
MAX_CODE_CHARS = 512 * 1024
COMPILE_TIMEOUT_S = 40.0
FIRST_TICK_TIMEOUT_S = 15.0  # macOS checks a new program once before it starts
TICK_TIMEOUT_S = 3.0  # a tick takes about a millisecond, so this only ends endless loops
CPLUSPLUS = re.compile(r"\bSerial\s*\.|\bclass\s+\w+|\btemplate\s*<|\bnamespace\b|\w::\w")
RUST_HINT = re.compile(r"\b(?:fn\s+(?:main|setup|tick|loop_tick)\s*\(|impl\s+Firmware\b|use\s+t3_hal\b|let\s+mut\s+\w+)")


class FirmwareError(RuntimeError):
    """The running firmware crashed, hung or sent something unreadable."""


def find_compiler() -> str | None:
    env = os.environ.get("T3_FIRMWARE_CC")
    if env and Path(env).is_file():
        return env
    if Path("/usr/bin/clang").is_file():
        return "/usr/bin/clang"
    return shutil.which("clang") or shutil.which("gcc")


def find_rust_compiler() -> str | None:
    env = os.environ.get("T3_FIRMWARE_RUSTC")
    if env and Path(env).is_file():
        return env
    for candidate in ("/opt/homebrew/bin/rustc", "/usr/local/bin/rustc", str(Path.home() / ".cargo/bin/rustc")):
        if Path(candidate).is_file():
            return candidate
    return shutil.which("rustc")


def detect_language(code: str | None = None, file: Path | None = None, language: str | None = None) -> str:
    lang = (language or "auto").strip().lower()
    if lang in ("c", "cpp", "c++", "arduino"):
        return "c"
    if lang in ("rust", "rs"):
        return "rust"
    if file is not None:
        ext = Path(file).suffix.lower()
        if ext == ".rs":
            return "rust"
        if ext in (".c", ".cc", ".cpp", ".cxx", ".ino"):
            return "c"
    if code and RUST_HINT.search(code):
        return "rust"
    return "c"


def _paths(project, language: str = "c"):
    live = project / ".live"
    fname = "firmware.rs" if language == "rust" else "firmware.c"
    return project / "inputs" / fname, live / "fw_bin", live / "fw_bin.json"


def _read(path):
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except (FileNotFoundError, NotADirectoryError):
        return None


def _plain(path, project):
    """Refuse links that would lead a write out of the project."""
    for part in (path.parent, path):
        if part.is_symlink():
            raise ValueError(f"{part.relative_to(project)} cannot be a symlink")


def _key(code, compiler, language: str = "c"):
    hal_file = HAL_RS if language == "rust" else HAL
    h = hashlib.sha256()
    for part in (language, code, hal_file.read_text(encoding="utf-8"), compiler):
        h.update(part.encode("utf-8") + b"\0")
    return h.hexdigest()


def _stamp(project):
    try:
        data = json.loads(_paths(project)[2].read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def _rs_str(path: Path) -> str:
    return str(path).replace("\\", "\\\\").replace('"', '\\"')


def _diagnostic(text, project):
    """Keep file names and line numbers without exposing local build paths."""
    for base in (project / "inputs", ASSETS, project):
        text = text.replace(str(base) + os.sep, "")
    # Some linkers start a diagnostic with the absolute path to the executable.
    text = re.sub(r"(?m)^/(?:[^/:\n]+/)+([^/:\n]+):", r"\1:", text)
    # Apple ld prints bare firmware-<hash>.o names, GNU ld may print full temp paths.
    return re.sub(r"(?<![\w.-])(?:[^\s'\"\x60:()]+[/\\])?[\w.-]+\.o\b", "object file", text).strip()


def _compile(project, code, compiler, language: str = "c"):
    """Returns {"ok", "warnings"} or {"ok": False, "error", "diagnostics"}. Keeps the old binary on errors."""
    source, binary, stamp = _paths(project, language)
    key = _key(code, compiler, language)
    old = _stamp(project)
    if binary.is_file() and old.get("key") == key:
        return {"ok": True, "warnings": _diagnostic(old.get("warnings", ""), project),
                "cached": True, "language": language, "compiler": compiler}
    _plain(binary, project)
    binary.parent.mkdir(parents=True, exist_ok=True)
    temp = binary.with_name(f"fw_bin.{os.getpid()}.{threading.get_ident()}")
    wrapper = None
    if language == "rust":
        wrapper = binary.with_name(f"fw_wrap_{os.getpid()}_{threading.get_ident()}.rs")
        auto_main = "" if re.search(r"\bfn\s+main\s*\(", code) else "\nfn main() { t3_hal::run_fns(setup, loop_tick); }\n"
        wrapper.write_text(
            f'#[path = "{_rs_str(HAL_RS)}"]\npub mod t3_hal;\n'
            f'#[allow(unused_imports)]\nuse t3_hal::*;\n'
            f'include!("{_rs_str(source)}");\n{auto_main}',
            encoding="utf-8",
        )
        command = [
            compiler, "--crate-name", "t3_firmware", "-C", "opt-level=2", "--edition=2021",
            "--color=never", str(wrapper), "-o", str(temp),
        ]
    else:
        lang_flags = ["-x", "c++", "-std=gnu++17"] if CPLUSPLUS.search(code) else ["-x", "c", "-std=gnu11"]
        command = [
            compiler, "-O2", "-Wall", "-fdiagnostics-color=never", "-DT3_HAL_MAIN",
            "-I", str(ASSETS), "-include", str(HAL), *lang_flags, str(source), "-o", str(temp), "-lm",
        ]  # fmt: skip
    started = time.perf_counter()
    try:
        run = subprocess.run(
            command, capture_output=True, text=True, errors="replace", timeout=COMPILE_TIMEOUT_S, check=False
        )
        said = run.stderr
        if wrapper:
            # include! already gives user spans their exact firmware.rs line numbers.
            # rustc also points at generated glue for missing or mistyped callbacks.
            if str(wrapper) in said:
                said = re.sub(re.escape(str(wrapper)) + r"(?::\d+:\d+)?", "generated Rust wrapper", said)
                # Keep the generated snippet aligned with rustc's carets, without a spurious line number.
                said = re.sub(r"(?m)^ *\d+(?= \| fn main\(\) \{ t3_hal::run_fns)",
                              lambda m: " " * len(m[0]), said)
                if auto_main:
                    said += "\nDefine fn setup(hal: &mut Hal) and fn loop_tick(hal: &mut Hal), or supply fn main()."
        said = _diagnostic(said, project)
        if run.returncode:
            if language == "c" and re.search(r"undefined (?:symbols?|reference)", said, re.I):
                if re.search(r"\b_?(?:setup|loop)\b", said):
                    said += "\nDefine both void setup(void) {} and void loop(void) {} in firmware.c."
            return {"ok": False, "error": "Compile failed", "diagnostics": said or "The compiler gave no reason", "language": language}
        # A new file instead of new content: macOS kills programs whose signed file changes under them.
        os.replace(temp, binary)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Compile failed", "diagnostics": "The compiler took too long", "language": language}
    except OSError as exc:
        message = _diagnostic(f"{Path(compiler).name}: {exc.strerror or exc}", project)
        return {"ok": False, "error": "Compile failed", "diagnostics": message, "language": language}
    finally:
        temp.unlink(missing_ok=True)
        if wrapper:
            wrapper.unlink(missing_ok=True)
    stamp.write_text(
        json.dumps({"key": key, "warnings": said, "language": language, "compiler": compiler}),
        encoding="utf-8",
    )
    return {
        "ok": True,
        "warnings": said,
        "cached": False,
        "language": language,
        "compiler": compiler,
        "compileMs": round((time.perf_counter() - started) * 1000),
    }


def png(rgb: bytes, width: int, height: int) -> bytes:
    """Raw RGB24 to a PNG file."""
    if len(rgb) != width * height * 3:
        raise ValueError("The picture does not have the expected size")
    stride = width * 3
    rows = b"".join(b"\0" + rgb[i : i + stride] for i in range(0, len(rgb), stride))

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    head = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", head) + chunk(b"IDAT", zlib.compress(rows, 1)) + chunk(b"IEND", b"")
    )


class _Runner:
    """The one firmware process of a project. Callers hold `lock`."""

    def __init__(self, project):
        self.project = project
        self.lock = threading.RLock()
        self.process = None
        self.running = None  # identity of the binary the process was started from
        self.buffer = b""
        self.last = None
        self.log = None

    def stop(self):
        process, self.process, self.running, self.buffer = self.process, None, None, b""
        if process:
            for stream in (process.stdin, process.stdout):
                try:
                    stream.close()
                except OSError:
                    pass
            try:
                process.wait(0.3)  # it ends by itself when stdin closes
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if self.log:
            self.log.close()
            self.log = None

    def start(self):
        binary = _paths(self.project)[1]
        info = binary.stat()
        identity = (info.st_ino, info.st_mtime_ns)
        if self.process and self.process.poll() is None and self.running == identity:
            return False
        self.stop()
        env = {k: v for k, v in os.environ.items() if not k.startswith("T3_HAL_")}
        self.log = open(binary.with_name("fw_stderr.log"), "w+b")  # noqa: SIM115  Lives as long as the process.
        self.process = subprocess.Popen(
            [str(binary)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=self.log,
            cwd=str(binary.parent),
            env=env,
            bufsize=0,
        )
        self.running = identity
        return True

    def failed(self, what):
        code = self.process.poll() if self.process else None
        if code is not None and code < 0:
            what += f" (signal {-code})"
        said = ""
        if self.log:
            self.log.seek(0)
            said = _diagnostic(self.log.read().decode("utf-8", "replace"), self.project)[-600:]
        self.stop()
        return FirmwareError(what + (f": {said}" if said else ""))

    def line(self, timeout):
        fd = self.process.stdout.fileno()
        end = time.monotonic() + timeout
        chunks = [self.buffer]
        while b"\n" not in chunks[-1]:
            left = end - time.monotonic()
            if left <= 0 or not select.select([fd], [], [], left)[0]:
                raise self.failed(f"The firmware did not answer within {timeout:g} s. Is there an endless loop?")
            data = os.read(fd, 1 << 18)
            if not data:
                try:
                    self.process.wait(1)
                except subprocess.TimeoutExpired:
                    pass
                raise self.failed("The firmware crashed")
            chunks.append(data)
        line, _, self.buffer = b"".join(chunks).partition(b"\n")
        return line

    def tick(self, message):
        fresh = self.start()
        try:
            self.process.stdin.write(json.dumps(message, separators=(",", ":")).encode("ascii") + b"\n")
        except OSError as exc:
            raise self.failed("The firmware crashed") from exc
        raw = self.line(FIRST_TICK_TIMEOUT_S if fresh else TICK_TIMEOUT_S)
        try:
            state = json.loads(raw.decode("utf-8", "replace"))
            picture = png(base64.b64decode(state.pop("screenB64")), state["screenW"], state["screenH"])
        except (ValueError, KeyError, TypeError) as exc:
            raise self.failed("The firmware sent an unreadable answer") from exc
        state["screenPng"] = "data:image/png;base64," + base64.b64encode(picture).decode("ascii")
        self.last = state
        return state


_runners: dict[str, _Runner] = {}
_guard = threading.Lock()


def _runner(project) -> _Runner:
    with _guard:
        return _runners.setdefault(str(project), _Runner(project))


def _number(value, low, high, name):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return max(low, min(high, value))


def _message(buttons, touch, encoder_delta, dt_ms, reset, v3v3, total_ma, brownout):
    buttons = buttons or {}
    unknown = sorted(set(buttons) - set(BUTTONS))
    if unknown:
        raise ValueError(f"Unknown button(s) {', '.join(unknown)}. Use {', '.join(BUTTONS)}")
    message = {
        "dtMs": _number(dt_ms, 0, 1000, "dt_ms"),
        "buttons": {name: int(bool(buttons.get(name))) for name in BUTTONS},
        "encoderDelta": int(_number(encoder_delta, -1000, 1000, "encoder_delta")),
        "brownout": int(bool(brownout)),
        "reset": int(bool(reset)),
        "v3v3": round(_number(v3v3, 0, 20, "v3v3"), 4),
        "totalMa": round(_number(total_ma, 0, 1e6, "total_ma"), 2),
    }
    if touch:
        message["touch"] = {
            "x": round(_number(touch.get("x", 0), 0, SCREEN_W - 1, "touch x")),
            "y": round(_number(touch.get("y", 0), 0, SCREEN_H - 1, "touch y")),
            "down": int(bool(touch.get("down", 0))),
        }
    return message


def status(project: Path | None = None) -> dict:
    """`compiled`: the current code is the flashed one. `flashed`: some program is there to step."""
    cc = find_compiler()
    rc = find_rust_compiler()
    # Studio embeds this response in the portable index.html, including compiler labels.
    compilers = {"c": Path(cc).name if cc else None, "rust": Path(rc).name if rc else None}
    starter_c = _read(STARTER) or ""
    starter_rs = _read(STARTER_RS) or ""
    result = {
        "ok": True,
        "available": bool(cc or rc),
        "compiler": compilers["c"] or compilers["rust"],
        "language": "c" if cc else ("rust" if rc else "c"),
        "compilers": compilers,
        "languages": {"c": bool(cc), "rust": bool(rc)},
        "starters": {"c": starter_c, "rust": starter_rs},
        "codes": {"c": starter_c, "rust": starter_rs},
        "code": starter_c,
        "source": STARTER.name,
        "compiled": False,
        "flashed": False,
        "lastState": None,
    }
    if project is None:
        if rc and not cc:
            result.update(code=starter_rs, source=STARTER_RS.name)
        return result
    project = Path(project).resolve()
    src_c, binary, _ = _paths(project, "c")
    src_rs, _, _ = _paths(project, "rust")
    code_c = _read(src_c)
    code_rs = _read(src_rs)
    if code_c is not None:
        result["codes"]["c"] = code_c
    if code_rs is not None:
        result["codes"]["rust"] = code_rs
    stamp = _stamp(project)
    lang = stamp.get("language") if stamp.get("language") in ("c", "rust") else None
    if not lang:
        lang = "rust" if (code_rs is not None and code_c is None) else "c"
    result["language"] = lang
    active_src = src_rs if lang == "rust" else src_c
    active_code = code_rs if lang == "rust" else code_c
    active_cc = rc if lang == "rust" else cc
    result["compiler"] = compilers[lang]
    if active_code is not None:
        result.update(code=active_code, source=active_src.relative_to(project).as_posix())
    else:
        # No project file yet. Studio uses this sentinel to keep the Firmware tab optional.
        result.update(code=starter_rs if lang == "rust" else starter_c, source="starter")
    result["flashed"] = binary.is_file()
    if active_code is not None and active_cc and result["flashed"]:
        result["compiled"] = stamp.get("key") == _key(active_code, active_cc, lang)
    with _guard:
        runner = _runners.get(str(project))
    if runner:
        result["lastState"] = runner.last
    return result


def flash(project: Path, *, code: str | None = None, file: Path | None = None, language: str | None = None) -> dict:
    """Save, compile and start the firmware (C/Arduino via clang or Rust via rustc)."""
    project = Path(project).resolve()
    if not project.is_dir():
        raise ValueError(f"No such project: {project}")
    if file is not None:
        code = Path(file).read_text(encoding="utf-8")
    if (language or "auto").strip().lower() == "auto" and not (code or "").strip() and file is None:
        stamp_lang = _stamp(project).get("language")
        if stamp_lang in ("c", "rust"):
            lang = stamp_lang
        elif _paths(project, "rust")[0].is_file() and not _paths(project, "c")[0].is_file():
            lang = "rust"
        else:
            lang = "c"
    else:
        lang = detect_language(code, file=file, language=language)
    source = _paths(project, lang)[0]
    if not (code or "").strip():
        starter = STARTER_RS if lang == "rust" else STARTER
        code = _read(source) or starter.read_text(encoding="utf-8")
    if len(code) > MAX_CODE_CHARS:
        raise ValueError(f"The firmware is longer than {MAX_CODE_CHARS // 1024} KB")
    compiler = find_rust_compiler() if lang == "rust" else find_compiler()
    if not compiler:
        hint = "Install Rust: brew install rust (or rustup.rs)" if lang == "rust" else "Install clang: xcode-select --install"
        err = "No Rust compiler" if lang == "rust" else "No C compiler"
        return {"ok": False, "error": err, "diagnostics": hint, "language": lang}

    runner = _runner(project)
    with runner.lock:
        _plain(source, project)
        if _read(source) != code:
            source.parent.mkdir(parents=True, exist_ok=True)
            source.write_text(code, encoding="utf-8")
        built = _compile(project, code, compiler, lang)
        if not built["ok"]:
            return {**built, "compiled": False}
        runner.stop()  # flashing restarts the chip, also with the same program
        try:
            state = runner.tick(_message(None, None, 0, 0, False, 3.28, 95.0, False))
        except FirmwareError as exc:
            return {"ok": False, "compiled": True, "language": lang, "error": str(exc), "diagnostics": str(exc)}
        return {
            **built,
            "compiled": True,
            "binary": str(_paths(project, lang)[1]),
            "state": {**state, "screenPngDataUrl": state["screenPng"]},
        }


def step(
    project: Path,
    *,
    buttons=None,
    touch=None,
    encoder_delta=0,
    dt_ms=60,
    reset=False,
    v3v3=3.28,
    total_ma=95.0,
    brownout=False,
) -> dict:
    """One tick. The process stays warm in between, and the last flashed program keeps running even if
    inputs/firmware.c has changed since."""
    project = Path(project).resolve()
    message = _message(buttons, touch, encoder_delta, dt_ms, reset, v3v3, total_ma, brownout)
    runner = _runner(project)
    with runner.lock:
        src_c, binary, _ = _paths(project, "c")
        src_rs, _, _ = _paths(project, "rust")
        if not binary.is_file():
            if not src_c.is_file() and not src_rs.is_file():
                return {"ok": False, "error": "No firmware yet. Flash it first"}
            built = flash(project)
            if not built["ok"]:
                return built
        try:
            return dict(runner.tick(message))
        except FirmwareError as exc:
            return {"ok": False, "error": str(exc)}


def close(project: Path) -> None:
    with _guard:
        runner = _runners.pop(str(Path(project).resolve()), None)
    if runner:
        with runner.lock:
            runner.stop()


@atexit.register
def _close_all():
    for project in list(_runners):
        close(Path(project))


def main(argv: list[str]) -> dict:
    """CLI entrypoint for `t3build firmware ...`."""
    import argparse

    parser = argparse.ArgumentParser(prog="t3build firmware", description="Compile and step real firmware")
    sub = parser.add_subparsers(dest="sub", required=True)
    p_status = sub.add_parser("status", help="Compiler, saved code and whether it is flashed")
    p_status.add_argument("project", type=Path, nargs="?")
    p_flash = sub.add_parser("flash", help="Compile inputs/firmware.c or firmware.rs (or --file) and start it")
    p_flash.add_argument("project", type=Path)
    p_flash.add_argument("--file", type=Path, help="A .c, .ino, or .rs file. Replaces inputs/firmware.<ext>")
    p_flash.add_argument("--lang", choices=("auto", "c", "rust"), default="auto", help="Firmware language")
    p_step = sub.add_parser("step", help="Boot the flashed firmware, then run ticks with the given input")
    p_step.add_argument("project", type=Path)
    p_step.add_argument("--btn", action="append", default=[], choices=BUTTONS, help="Held down, repeatable")
    p_step.add_argument("--touch", type=float, nargs=2, metavar=("X", "Y"), help="0-239 and 0-159")
    p_step.add_argument("--encoder", type=int, default=0, help="Detents of the dial, on the first tick")
    p_step.add_argument("--ticks", type=int, default=1)
    p_step.add_argument("--dt-ms", type=float, default=60)
    p_step.add_argument("--v3v3", type=float, default=3.28)
    p_step.add_argument("--total-ma", type=float, default=95.0)
    p_step.add_argument("--brownout", action="store_true")
    p_step.add_argument("--reset", action="store_true")
    p_step.add_argument("--png", type=Path, help="Save the screen here instead of printing it")
    args = parser.parse_args(argv)

    if args.sub == "status":
        return status(args.project)
    try:
        if args.sub == "flash":
            return flash(args.project, file=args.file, language=args.lang)
        # Every command starts a new process, so the first tick after boot has no input.
        result = step(args.project, dt_ms=0)
        serial = result.get("serial", [])
        for i in range(max(1, min(args.ticks, 10000))):
            if not result["ok"]:
                break
            result = step(
                args.project,
                buttons=dict.fromkeys(args.btn, 1),
                touch={"x": args.touch[0], "y": args.touch[1], "down": 1} if args.touch else None,
                encoder_delta=args.encoder if i == 0 else 0,
                dt_ms=args.dt_ms,
                reset=args.reset and i == 0,
                v3v3=args.v3v3,
                total_ma=args.total_ma,
                brownout=args.brownout,
            )
            serial += result.get("serial", [])
        if result["ok"]:
            result["serial"] = serial[-200:]
            if args.png:
                args.png.write_bytes(base64.b64decode(result.pop("screenPng").partition(",")[2]))
                result["screenFile"] = str(args.png.resolve())
        return result
    finally:
        close(args.project)
