#!/usr/bin/env python3
"""T3 Build: design printable parts with an agent while a canvas shows every step.

Start with `open`, describe the parts with `plan`, then edit design.py and call `step` after each
change. The project folder follows the command. For easyeda, sculta, circuit, pcb and firmware,
put it after the subcommand.
Python 3.9+, no packages needed here.
CAD work runs in its own environment, which uv installs on first use.
"""

from __future__ import annotations

import argparse
import base64
import gzip
import json
import os
import re
import secrets
import shutil
import subprocess
import sys
import time
import urllib.request
import webbrowser
from contextlib import nullcontext
from pathlib import Path

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from open3dbuilds import environment  # noqa: E402
from open3dbuilds.live import Live, read_json, running  # noqa: E402

ENGINE = HERE / "engine.py"
EXAMPLES = HERE.parent / "assets" / "examples"
VIEWS = ("iso", "front", "back", "left", "right", "top", "bottom")
DIRECT = (
    "build verify history restore inspect printers check-printers import-printers slice-check selftest physics section trajectory "
    "preview-html "
    "easyeda"
).split()


def show(data):
    print(json.dumps(data, ensure_ascii=False, indent=2))


# The CAD engine ----------------------------------------------------------------------------------


def engine(arguments, project=None, body=None):
    """Run engine.py in its own environment. Strength studies need gmsh, which is GPL software, so it
    is installed only when a design asks for one."""
    file = project / "design.py" if project else None
    asks = file and file.is_file() and re.search(r"\.stress\(", file.read_text(encoding="utf-8"))
    python = environment.wait(project, bool(asks) or "--full" in arguments)
    return subprocess.run(
        [python, str(ENGINE), *arguments],
        input=body,
        capture_output=True,
        text=True,
        encoding="utf-8",
        env={**os.environ, "PYTHONUTF8": "1"},  # Windows would use the encoding of its language
        check=False,
    )


def ask(live, kind, arguments, body=None):
    """The answer of an engine command, and what went wrong if anything did."""
    done = engine([kind, str(live.project), *arguments], live.project, body)
    try:
        result = json.loads(done.stdout)
    except ValueError:
        result = None
    problem = result.get("error") if isinstance(result, dict) else None
    if done.returncode and not problem:
        lines = [line for line in done.stderr.strip().splitlines() if line.strip()]
        message = lines[-1] if lines else f"The CAD engine stopped with code {done.returncode}"
        if done.returncode < 0 or done.returncode >= 0xC0000000:
            sign = f"signal {-done.returncode}" if done.returncode < 0 else hex(done.returncode)
            message = f"The CAD kernel crashed ({sign}). Simplify the last change"
        problem = {"message": message[-800:]}
    return result, problem


def tracked(live, kind, arguments, by, body=None):
    """Run the engine between run.start and run.end, whatever happens to it."""
    key = secrets.token_hex(3)
    with live.exclusive(by):
        live.heal()
        live.emit("run.start", run=key, kind=kind, by=by, pid=os.getpid())
        began, result, problem = time.time(), None, {"message": "The run stopped unexpectedly"}
        try:
            result, problem = ask(live, kind, arguments, body)
        except KeyboardInterrupt:
            problem = {"message": "Interrupted"}
        except (OSError, ValueError) as exc:
            problem = {"message": str(exc)}
        finally:
            news = result.get("parts") if kind == "step" and isinstance(result, dict) else None
            live.emit(
                "run.end",
                run=key,
                ok=not problem,
                seconds=round(time.time() - began, 1),
                **({"error": problem} if problem else {}),
                **({"parts": news} if news else {}),
            )
    return result, problem


# The canvas --------------------------------------------------------------------------------------


def server(live):
    """The running server of this project, or None."""
    info = read_json(live.root / "server.json") or {}
    return info if info.get("pid") and running(info["pid"]) else None


def viewers(live):
    info = server(live)
    seen = read_json(live.root / "viewers.json") or {}
    return seen.get("viewers", 0) if info and seen.get("pid") == info["pid"] else 0


def canvas_state(live):
    """Where the canvas is, and whether anybody has it open."""
    info = server(live)
    if not info:
        return {"canvas": "closed, run open to show it"}
    return {"canvas": info["url"], **({} if viewers(live) else {"watching": False})}


def respond(live, result, by="agent"):
    """Every answer to the agent carries the canvas and whatever the person wrote meanwhile."""
    notes = live.collect() if by == "agent" else []
    show({**result, **canvas_state(live), **({"notes": notes} if notes else {})})


def answers(info):
    try:
        with urllib.request.urlopen(info["url"] + "ping", timeout=2) as reply:
            return json.load(reply).get("app") == "open3dbuilds"
    except (OSError, ValueError):
        return False


def _daemon_info(live, filename):
    info = read_json(live.root / filename) or {}
    return info if info.get("pid") and running(info["pid"]) else None


def _start_daemon(
    live,
    cmd,
    *,
    log_name,
    probe,
    err_prefix,
    err_suffix="",
    python=None,
    timeout=15,
    poll=0.08,
    match_pid=False,
):
    """Spawn a detached local HTTP server and wait until its info file reports a live PID."""
    live.root.mkdir(parents=True, exist_ok=True)
    log = live.root / log_name
    with open(str(log), "wb") as stream:
        if python is None:
            child = environment.detached(cmd, stream)
        else:
            options = {"creationflags": 0x00000208} if os.name == "nt" else {"start_new_session": True}
            child = subprocess.Popen(
                [python, *cmd],
                stdin=subprocess.DEVNULL,
                stdout=stream,
                stderr=stream,
                close_fds=True,
                **options,
            )
    deadline = time.time() + timeout
    while time.time() < deadline and child.poll() is None:
        info = probe(live)
        if info and (not match_pid or info["pid"] == child.pid or os.name == "nt"):
            return info
        time.sleep(poll)
    reason = log.read_text(encoding="utf-8", errors="replace").strip().splitlines()
    raise ValueError(err_prefix + (f": {reason[-1]}" if reason else "") + err_suffix)


def _stop_daemon(live, probe, stop_name, key):
    info = probe(live)
    if not info:
        return {key: "was not open"}
    (live.root / stop_name).touch()
    deadline = time.time() + 6
    while running(info["pid"]) and time.time() < deadline:
        time.sleep(0.1)
    return {key: "still closing" if running(info["pid"]) else "closed"}


def _open_browser(url, allow):
    if not allow:
        return False
    try:
        return bool(webbrowser.open(url))
    except webbrowser.Error:
        return False


def open_canvas(args, live):
    created = live.create(
        fresh=args.fresh,
        title=args.title,
        lang=args.lang,
    )
    if args.foreground:
        from open3dbuilds.server import serve

        print("The canvas runs until you press Ctrl+C.", file=sys.stderr)
        serve(live.project, args.port)
        return None
    info = server(live)
    if info and args.port and args.port != info["port"]:
        close_canvas(live)
        info = None
    if not info:
        info = _start_daemon(
            live,
            [str(HERE / "cli.py"), "serve", str(live.project), "--port", str(args.port)],
            log_name="server.log",
            probe=server,
            err_prefix="The canvas server could not start",
            err_suffix=(
                ". If this shell is sandboxed, run the open command outside the sandbox. "
                "All other commands work without a network connection"
            ),
            timeout=12,
            poll=0.05,
            match_pid=True,
        )
    installing = environment.begin(live.project)
    watching = viewers(live)
    opened = _open_browser(info["url"], not args.no_browser and not watching)
    return {
        "canvas": info["url"],
        "port": info["port"],
        "project": str(live.project),
        "session": "new" if created else "continued",
        "browser": "already open" if watching else "opened" if opened else "open the address by hand",
        "engine": environment.describe(installing),
        "uiHint": (
            "Do NOT open this legacy white canvas URL in preview_open. "
            "After your first design.py + `t3build step`, run `t3build studio <project> --no-browser` "
            "and open the dark T3 Build Studio `url` in preview_open (plus `inlineHtml` in html_render)."
        ),
    }


def close_canvas(live):
    return _stop_daemon(live, server, "stop", "canvas")


def physics_server(live):
    return _daemon_info(live, "physics_server.json")


def physics_info(info):
    """What the running physics server simulates."""
    try:
        with urllib.request.urlopen(info["url"] + "physics/info", timeout=2) as reply:
            return json.load(reply)
    except (OSError, ValueError):
        return {}


def open_live_physics(args, live):
    info = physics_server(live)
    state = physics_info(info) if info else {}
    other = args.mode not in ("auto", state.get("mode")) or (args.free_base and not state.get("freeBase"))
    if info and (other or (args.port and args.port != info["port"])):
        close_live_physics(live)
        info = None
    if not info:
        cmd = [str(ENGINE), "serve-physics", str(live.project), "--port", str(args.port), "--mode", args.mode]
        if args.assembled:
            cmd.append("--assembled")
        if args.free_base:
            cmd.append("--free-base")
        info = _start_daemon(
            live,
            cmd,
            python=environment.wait(live.project, False),
            log_name="physics_server.log",
            probe=physics_server,
            err_prefix="Live MuJoCo physics server could not start",
        )
        state = physics_info(info)
    opened = _open_browser(info["url"], not args.no_browser)
    inline_html = info.get("inlineHtml") or (
        str(live.project / "t3_preview.html") if (live.project / "t3_preview.html").is_file() else None
    )
    show = [{"tool": "preview_open", "url": info["url"], "keepOpen": True}]
    if inline_html:
        show.append({"tool": "html_render", "file": inline_html})
    return {
        "ok": True,
        "engine": f"{info.get('engine', 'MuJoCo')} (live interactive)",
        "mode": state.get("mode"),
        "url": info["url"],
        "port": info["port"],
        "pid": info["pid"],
        "project": str(live.project),
        "inlineHtml": inline_html,
        "show": show,
        "browser": "opened" if opened else "open in T3 Preview with preview_open(url)",
        "nextAction": (
            "Execute every item in `show` now: open `url` in T3 Code sidebar via preview_open (leave tab open), "
            "AND render `inlineHtml` inline in chat via html_preview + html_render (visible on mobile & desktop)."
        ),
    }


def close_live_physics(live):
    return _stop_daemon(live, physics_server, "physics_stop", "livePhysics")


def studio_server(live):
    return _daemon_info(live, "studio_server.json")


def open_studio(args, live):
    info = studio_server(live)
    if info and args.port and args.port != info["port"]:
        close_studio(live)
        info = None
    if not info:
        info = _start_daemon(
            live,
            [str(ENGINE), "serve-studio", str(live.project), "--port", str(args.port)],
            python=environment.wait(live.project, False),
            log_name="studio_server.log",
            probe=studio_server,
            err_prefix="Studio server could not start",
        )
    opened = _open_browser(info["url"], not args.no_browser)
    inline_html = info.get("inlineHtml")
    if not inline_html:
        candidate = live.project / "t3_preview.html"
        if candidate.is_file():
            inline_html = str(candidate)
    show = [{"tool": "preview_open", "url": info["url"], "keepOpen": True}]
    if inline_html:
        show.append({"tool": "html_render", "file": inline_html})
    return {
        "ok": True,
        "url": info["url"],
        "port": info["port"],
        "pid": info["pid"],
        "project": str(live.project),
        "inlineHtml": inline_html,
        "show": show,
        "browser": "opened" if opened else "open in T3 Preview with preview_open(url)",
        "nextAction": (
            "Execute every item in `show` now: open `url` in T3 Code sidebar via preview_open (leave tab open), "
            "AND render `inlineHtml` inline in chat via html_preview + html_render (visible on mobile & desktop)."
        ),
    }


def close_studio(live):
    return _stop_daemon(live, studio_server, "studio_stop", "studio")


def look(live, view, part, plates, everything=False):
    """Ask the open page for a picture, so that the agent can check the shape itself."""
    if not viewers(live):
        raise ValueError("No browser shows the canvas. Run open first")
    key = secrets.token_hex(4)
    data = {"part": part, "plates": plates, "all": everything}
    live.emit("look", id=key, view=view, **{k: v for k, v in data.items() if v})
    path = live.root / "shots" / (key + ".png")
    deadline = time.time() + 20
    while time.time() < deadline:
        if path.is_file():
            return {"image": str(path), "view": view}
        time.sleep(0.1)
    raise ValueError("The canvas did not answer. Is its tab still open?")


def replay(live, target):
    """One HTML file that plays the whole session anywhere, without a server."""
    from open3dbuilds.server import ASSETS, PAGE

    keep = (
        "session",
        "design",
        "plan",
        "say",
        "run.start",
        "run.end",
        "params",
        "op",
        "part",
        "part.gone",
    )
    keep += ("checks", "motion", "plates", "release", "note", "note.read", "note.done")
    raw_events = [{k: v for k, v in e.items() if k not in ("n", "pid")} for e in live.events(*keep)]
    proj_str = str(live.project.resolve())
    proj_raw = str(live.project)
    proj_aliases = [proj_str, proj_raw]
    if proj_str.startswith("/private/"):
        proj_aliases.append(proj_str[len("/private"):])
    home_str = str(Path.home().resolve())
    home_raw = str(Path.home())
    replacements = [
        *((p, "<project>") for p in dict.fromkeys(proj_aliases) if p),
        *((h, "~") for h in dict.fromkeys((home_str, home_raw)) if h),
    ]

    def _scrub(obj):
        if isinstance(obj, str):
            for old, new in replacements:
                if old in obj:
                    obj = obj.replace(old, new)
            return obj
        if isinstance(obj, list):
            return [_scrub(item) for item in obj]
        if isinstance(obj, dict):
            return {k: _scrub(v) for k, v in obj.items()}
        return obj

    events = []
    open_runs = {}
    for ev in raw_events:
        cleaned = dict(ev)
        # Never embed local source code snippets or local filesystem paths in a shared replay HTML.
        if cleaned.get("type") == "run.end":
            open_runs.pop(cleaned.get("run"), None)
            if isinstance(cleaned.get("error"), dict):
                cleaned["error"] = {k: v for k, v in cleaned["error"].items() if k != "source"}
        elif cleaned.get("type") == "run.start":
            open_runs[cleaned.get("run")] = cleaned
        events.append(_scrub(cleaned))
    for run_id, start_ev in open_runs.items():
        events.append({"type": "run.end", "run": run_id, "ok": False, "t": start_ev.get("t", 0)})
    names = set(re.findall(r'"(?:mesh|removed|added)":"([0-9a-f]{20})"', live.log.read_text("utf-8")))
    meshes = {
        name: base64.b64encode(
            gzip.compress((live.meshes / f"{name}.bin").read_bytes(), 9, mtime=0)
        ).decode()
        for name in sorted(names)
        if (live.meshes / f"{name}.bin").is_file()
    }
    page = (PAGE / "index.html").read_text(encoding="utf-8")
    data = json.dumps({"events": events, "meshes": meshes}, ensure_ascii=False, separators=(",", ":"))
    page = page.replace(
        "<!-- replay -->",
        '<script id="replay" type="application/json">' + data.replace("<", "\\u003c") + "</script>",
    )
    for name, path in ASSETS.items():
        text = path.read_text(encoding="utf-8")
        if name.endswith(".css"):
            page = page.replace(f'<link rel="stylesheet" href="app/{name}">', f"<style>{text}</style>")
        else:
            code = text.replace("</script", "<\\/script")
            page = page.replace(f'<script src="app/{name}"></script>', f"<script>{code}</script>")
    if 'src="app/' in page or 'href="app/' in page:
        raise ValueError("The canvas page references a file that the replay does not include")
    target.write_text(page, encoding="utf-8")
    return {"replay": str(target.resolve()), "megabytes": round(target.stat().st_size / 1e6, 1)}


# Commands ----------------------------------------------------------------------------------------


def parse(argv):
    parser = argparse.ArgumentParser(
        prog="t3build", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = parser.add_subparsers(dest="command", required=True, metavar="COMMAND")

    def command(name, text):
        made = commands.add_parser(name, help=text, description=text)
        made.add_argument("project", type=Path)
        return made

    c = command("open", "Open the canvas in the browser. Creates the project folder if needed")
    c.add_argument("--title")
    c.add_argument("--lang", type=str.lower, choices=("ja", "zh", "en"), help="Override automatic language detection")
    c.add_argument("--fresh", action="store_true", help="Clear the canvas. Keeps design.py and versions")
    c.add_argument("--no-browser", action="store_true")
    c.add_argument("--port", type=int, default=0)
    c.add_argument("--foreground", action="store_true", help="Stay attached until Ctrl+C")

    c = command("plan", "Show what is going to be built before there is any geometry")
    c.add_argument("--title")
    c.add_argument("--summary")
    c.add_argument(
        "--size", nargs=3, type=float, metavar=("X", "Y", "Z"), help="Rough size of what is made, in mm"
    )
    c.add_argument("--part", action="append", default=[], metavar="ID=LABEL")

    c = command("step", "Run design.py and show what changed. Returns sizes, checks and new notes")
    c.add_argument("--say", metavar="TEXT", help="One line for the person watching")
    c.add_argument("--next", metavar="TEXT", help="What you do after this step. The canvas shows it")
    c.add_argument("--set", action="append", default=[], metavar="KEY=NUMBER", help="Change a parameter")
    c.add_argument("--by", default="agent", help=argparse.SUPPRESS)

    c = command("try", "Run design.py like step, but show and store nothing")
    c.add_argument("--set", action="append", default=[], metavar="KEY=NUMBER", help="Try other values")
    c.add_argument(
        "--limits", action="store_true", help="Also build the model at both ends of every parameter"
    )

    c = command("say", "Write one line to the person watching")
    c.add_argument("text")

    c = command("doing", "Name what you are doing now. The canvas shows it until the next step")
    c.add_argument("text")

    c = command("notes", "Read new notes from the canvas")
    c.add_argument("--wait", type=float, default=0, metavar="SECONDS", help="Wait for the next note")
    c.add_argument("--all", action="store_true", help="Include notes that were read before")

    c = command("reply", "Mark a note as done and answer it")
    c.add_argument("note", metavar="NOTE_ID")
    c.add_argument("text")

    c = command("look", "Save a picture of the canvas to check the shape")
    c.add_argument("--view", choices=VIEWS, default="iso")
    c.add_argument("--part", help="Show only this part")
    c.add_argument("--plates", action="store_true", help="Show the print plates")
    c.add_argument("--all", action="store_true", help="Get reference parts completely into the picture")

    command("status", "Canvas address, last run and unread notes")
    command("close", "Close the canvas, studio and live physics servers. The project stays")
    c = command("live-physics", "Start an interactive real-time MuJoCo 4.2 physics server (turn, grab, drop, tilt)")
    c.add_argument("--port", type=int, default=0)
    c.add_argument("--assembled", action="store_true", help="Keep dynamic parts rigidly bonded")
    c.add_argument(
        "--mode",
        choices=("auto", "mechanism", "free"),
        default="auto",
        help="auto turns the mechanism if the design has one, otherwise moves free parts",
    )
    c.add_argument("--free-base", action="store_true", help="Let the base of the mechanism move too")
    c.add_argument("--no-browser", action="store_true")
    c.add_argument("--stop", action="store_true", help="Stop the running live physics server")
    c = command("studio", "Open the full-viewport T3 Build Studio (Editor/Try it/FEA/Build it/PCB/Circuit/Firmware/Sculta)")
    c.add_argument("--port", type=int, default=0)
    c.add_argument("--no-browser", action="store_true")
    c.add_argument("--stop", action="store_true", help="Stop the running studio server")
    c = command("replay", "Write the whole session as one HTML file that plays without a server")
    c.add_argument("-o", "--output", type=Path)
    c = command("init", "Start from an example, or from a STEP, STL, OBJ, 3MF, SVG or DXF file")
    c.add_argument("--example", choices=sorted(p.stem for p in EXAMPLES.glob("*.py")), default="starter")
    c.add_argument("--from-file", type=Path, metavar="FILE")
    for name in ("--width", "--thickness", "--scale"):
        c.add_argument(name, type=float, help="With --from-file: calibrate the size, in mm")
    c = commands.add_parser(
        "setup", help="Install the CAD engine now. Every other command does it if needed"
    )
    c.add_argument("project", type=Path, nargs="?", help="Show the progress on this canvas")
    c.add_argument("--studies", action="store_true", help="Include the packages for strength studies")
    checks = "Check T3 Build, CadQuery, FEA, MuJoCo, ngspice, Sculta, EasyEDA, t3-pcb and firmware compilers"
    commands.add_parser("doctor", help=checks, description=checks)
    components = ("skill", "mujoco", "ngspice", "easyeda", "pcb")
    update = commands.add_parser("update", help="Update T3 Build skill or companion engines (skill, mujoco, ngspice, easyeda, pcb)")
    # Older argparse versions validate the empty list itself against choices for nargs="*".
    update.add_argument("components", nargs="*", metavar="{" + ",".join(components) + "}",
                        help="Update only these engines (default: all)")
    text = "Draft a sanitized GitHub issue about T3 Build. Sends nothing without --submit"
    c = commands.add_parser("report", help=text, description=text)
    c.add_argument("project", type=Path, nargs="?", help="Add the last error, physics and board results of this project")
    c.add_argument("--title", required=True)
    c.add_argument("--summary", required=True)
    c.add_argument("--kind", choices=("bug", "feature", "feedback"), default="bug")
    c.add_argument("--repro", metavar="TEXT", help="Steps that lead to the problem")
    c.add_argument("--include-design", action="store_true", help="Add design.py, up to 8 KB")
    c.add_argument("--include-board", action="store_true", help="Add the board spec, up to 8 KB")
    c.add_argument("--label", action="append", default=[], metavar="L", help="GitHub label (repeatable)")
    c.add_argument("--repo", metavar="OWNER/REPO", help="Default: the T3 Build repository")
    c.add_argument("--submit", action="store_true", help="Create the issue with gh. Only after the person approved the draft")
    c.add_argument("-o", "--output", type=Path, metavar="FILE", help="Default: issue_draft.md in the project")
    c = commands.add_parser("serve")  # internal, started by open
    c.add_argument("project", type=Path)
    c.add_argument("--port", type=int, default=0)
    for name, text in (
        ("build", "Run every check and publish a version with STEP, STL, 3MF and drawings"),
        ("verify", "Reopen the published files and compare them with the design"),
        ("history", "List published versions"),
        ("restore", "Go back to a published version, or copy it to a new folder"),
        ("inspect", "Measure a STEP, STL, OBJ, 3MF, SVG or DXF file"),
        ("printers", "List printers and their usable volume"),
        ("check-printers", "Test whether the last version fits other printers"),
        ("import-printers", "Add the printers of a slicer on this computer"),
        ("slice-check", "Slice the plates with a slicer on this computer, on request only"),
        ("selftest", "Test the installation in a temporary folder"),
        ("physics", "Run a MuJoCo physics test (drop, stability, push, mechanism, contact-trial)"),
        ("section", "Export a 2D cross-section with joint axes and part transforms as JSON or SVG"),
        ("trajectory", "Import an external solver trajectory JSON for 3D replay in Studio"),
        ("preview-html", "Export a compact interactive 3D HTML viewer for T3 Code html_render"),
        ("easyeda", "Read a circuit board, scaffold its enclosure, send the outline back (EasyEDA Pro, KiCad)"),
        ("sculta", "Model with a Sculta script; render, draw and convert the latest version"),
        ("circuit", "Run real ngspice SPICE circuit & motor-driver co-simulation (PWM, PCB power tree, netlist)"),
        ("pcb", "Generate autorouted JLCPCB Gerber/BOM/CPL + KiCad PCB + auto-enclosure from code/spec"),
        ("firmware", "Compile & run real C/Arduino or Rust HIL firmware with touchscreen, buttons, LEDs & ngspice electrical check"),
    ):
        commands.add_parser(name, help=text, add_help=False)
    if argv and (argv[0] in DIRECT or argv[0] in ("sculta", "circuit", "pcb", "firmware")):
        return argparse.Namespace(command=argv[0], rest=argv[1:])
    args = parser.parse_args(argv)
    if args.command == "update":
        for component in args.components:
            if component not in components:
                update.error(f"invalid component {component!r} (choose from {', '.join(components)})")
    return args


def folder(rest, at):
    """The project among the options of a command that parses them itself, if it is there."""
    given = rest[at] if len(rest) > at else "-"
    return None if given.startswith("-") else Path(given).resolve()


def sculta(rest):
    """Needs only the Sculta binary, so it works before the CAD engine is installed."""
    from open3dbuilds.sculta_bridge import main as bridge

    project = folder(rest, 1)
    live = Live(project) if project and project.is_dir() else None
    with live.busy("sculta") if live else nullcontext():
        result = bridge(rest)
    show(result)
    return 1 if result.get("ok") is False else 0


def circuit_cmd(rest):
    """Runs ngspice SPICE simulation directly without needing the CAD engine."""
    from open3dbuilds.circuit import main as run_circuit

    project = folder(rest, 1)
    live = Live(project) if project and project.is_dir() else None
    with live.busy("circuit") if live else nullcontext():
        result = run_circuit(rest)
    show(result)
    return 1 if result.get("ok") is False else 0


def pcb_cmd(rest):
    """Runs Code-to-PCB generation (Pure-Rust t3-pcb -> JLCPCB Gerbers/BOM/CPL + KiCad + enclosure)."""
    from open3dbuilds.pcb_gen import main as run_pcb

    project = folder(rest, 1)
    live = Live(project) if project and project.is_dir() else None
    with live.busy("pcb") if live else nullcontext():
        result = run_pcb(rest)
    show(result)
    return 1 if result.get("ok") is False else 0


def firmware_cmd(rest):
    """Compiles & runs C/Arduino or Rust firmware HIL simulation directly."""
    from open3dbuilds.firmware import main as run_fw

    project = folder(rest, 1)
    live = Live(project) if project and project.is_dir() else None
    with live.busy("firmware") if live else nullcontext():
        result = run_fw(rest)
    show(result)
    return 1 if result.get("ok") is False else 0


def direct(name, rest):
    """Engine commands take their own options. Those that publish a version show up on the canvas."""
    by = "agent"
    if "--by" in rest:
        at = rest.index("--by")
        by = rest[at + 1]
        rest = rest[:at] + rest[at + 2 :]
    body = sys.stdin.read() if "--from-stdin" in rest else None
    project = folder(rest, 1 if name == "easyeda" else 0)  # easyeda has a subcommand in front of it
    live = Live(project) if project and project.is_dir() else None
    publishes = name == "build" or (name == "restore" and "--to" not in rest)
    if publishes and live and live.active and not {"-h", "--help"} & set(rest):
        result, problem = tracked(live, name, rest[1:], by, body)
        if problem:
            raise ValueError(problem["message"])
        respond(live, result, by)
        return 0
    with live.busy(name) if live else nullcontext():
        done = engine([name, *rest], project, body)
    sys.stdout.write(done.stdout)
    sys.stderr.write(done.stderr)
    return done.returncode


def start(args, project):
    """A first design.py. The folder may exist already, because open creates it."""
    if (project / "design.py").exists():
        raise ValueError(f"{project} already has a design.py")
    if args.from_file:
        sizes = [(k, getattr(args, k)) for k in ("width", "thickness", "scale")]
        options = [f"--{k}={v!r}" for k, v in sizes if v is not None]
        done = engine(["init", str(project), "--from-file", str(args.from_file.resolve()), *options])
        sys.stdout.write(done.stdout)
        sys.stderr.write(done.stderr)
        return done.returncode
    (project / "inputs").mkdir(parents=True, exist_ok=True)
    shutil.copyfile(str(EXAMPLES / f"{args.example}.py"), str(project / "design.py"))
    show({"design": str(project / "design.py"), "example": args.example})
    return 0


def main(argv):
    args = parse(argv)
    if args.command in DIRECT:
        return direct(args.command, args.rest)
    if args.command == "sculta":
        return sculta(args.rest)
    if args.command == "circuit":
        return circuit_cmd(args.rest)
    if args.command == "pcb":
        return pcb_cmd(args.rest)
    if args.command == "firmware":
        return firmware_cmd(args.rest)
    if args.command == "setup":
        show(environment.setup(args.project, args.studies))
        return 0
    if args.command == "doctor":
        from open3dbuilds.doctor import doctor

        res = doctor()
        upd = res.get("update") or {}
        if upd.get("available"):
            sys.stderr.write(
                f"[T3 Build] Update available: v{upd.get('current')} -> v{upd.get('latest')} — run: {upd.get('command', 't3build update skill')}\n"
            )
        show(res)
        return 0 if res.get("ok") else 1
    if args.command == "report":
        from open3dbuilds.report import DEFAULT_REPO, draft_report

        show(
            draft_report(
                args.project,
                title=args.title,
                summary=args.summary,
                kind=args.kind,
                repro=args.repro,
                include_design=args.include_design,
                include_board=args.include_board,
                labels=args.label,
                repo=args.repo or DEFAULT_REPO,
                submit=args.submit,
                output=args.output,
            )
        )
        return 0
    if args.command == "update":
        from open3dbuilds.doctor import update

        res = update(args.components or None)
        show(res)
        return 0 if res.get("ok") else 1
    live = Live(args.project)
    if args.command == "init":
        return start(args, live.project)
    if args.command == "open":
        live.project.mkdir(parents=True, exist_ok=True)
        result = open_canvas(args, live)
        if result:
            show(result)
        return 0
    if not live.project.is_dir():
        raise ValueError(f"No such project folder: {live.project}")
    if args.command == "try":
        live.let_through()
        options = [f"--set={pair}" for pair in args.set] + ["--limits"] * args.limits
        with live.busy("try"):
            result, problem = ask(live, "try", options)
        result = result if isinstance(result, dict) else {"ok": False, "error": problem}
        notes = live.collect()
        show({**result, **({"notes": notes} if notes else {})})
        return 0 if result.get("ok") else 1
    if args.command == "live-physics":
        show(close_live_physics(live) if args.stop else open_live_physics(args, live))
        return 0
    if args.command == "studio":
        if not args.stop:
            try:
                from open3dbuilds.doctor import check_update

                upd = check_update()
                if upd.get("available"):
                    sys.stderr.write(
                        f"[T3 Build] Update available: v{upd.get('current')} -> v{upd.get('latest')} — run: {upd.get('command', 't3build update skill')}\n"
                    )
            except Exception:
                pass
        show(close_studio(live) if args.stop else open_studio(args, live))
        return 0
    if args.command in ("plan", "step", "say", "doing") and not live.active:
        live.create()  # The canvas can be opened later and then shows everything so far.
    if not live.active:
        raise ValueError("This project has no canvas yet. Run open first")
    if args.command == "serve":
        from open3dbuilds.server import serve

        serve(live.project, args.port)
        return 0
    if args.command == "plan":
        parts = []
        for item in args.part:
            key, _, label = item.partition("=")
            if not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_-]{0,60}", key):
                raise ValueError(f"Use --part id=Label with a short ASCII id, not {item!r}")
            parts.append({"id": key, "label": label or key})
        data = {"title": args.title, "summary": args.summary, "size": args.size, "parts": parts or None}
        live.emit("plan", **{k: v for k, v in data.items() if v is not None})
        respond(live, {"planned": len(parts)})
        return 0
    if args.command in ("say", "doing"):
        live.emit(args.command, text=args.text[:2000])
        respond(live, {})
        return 0
    if args.command == "step":
        if args.say:
            live.emit("say", text=args.say[:2000])
        result, problem = tracked(live, "step", [f"--set={pair}" for pair in args.set], args.by)
        result = result if isinstance(result, dict) else {"ok": False, "error": problem}
        if args.next and result.get("ok"):
            live.emit("doing", text=args.next[:2000])
        respond(live, result, args.by)
        return 0 if result.get("ok") else 1
    if args.command == "notes":
        notes = live.wait(args.wait) if args.wait else live.collect()
        if args.all:
            from open3dbuilds.live import present

            notes = [present(n) for n in live.inbox(everything=True)]
        show({"notes": notes})
        return 0
    if args.command == "reply":
        known = {n["id"] for n in live.inbox(everything=True)}
        if args.note not in known:
            raise ValueError(f"No note {args.note}. Known notes: {', '.join(sorted(known)) or 'none'}")
        live.emit("note.done", ids=[args.note], text=args.text[:2000])
        show({"done": args.note})
        return 0
    if args.command == "look":
        show(look(live, args.view, args.part, args.plates, args.all))
        return 0
    if args.command == "close":
        res = close_canvas(live)
        if physics_server(live):
            res.update(close_live_physics(live))
        if studio_server(live):
            res.update(close_studio(live))
        show(res)
        return 0
    if args.command == "replay":
        show(replay(live, args.output or live.project / "replay.html"))
        return 0
    last = next(iter([*live.events("run.end")][-1:]), None)
    st_info = studio_server(live)
    show(
        {
            "project": str(live.project),
            **canvas_state(live),
            "studio": st_info["url"] if st_info else "closed",
            "viewers": viewers(live),
            "engine": environment.describe(),
            "lastRun": {k: last[k] for k in ("ok", "seconds", "error") if k in last} if last else None,
            "unreadNotes": len(live.inbox()),
            "openNotes": len(
                [
                    n
                    for n in live.inbox(everything=True)
                    if n.get("status") != "done" and n.get("kind") != "param"
                ]
            ),
        }
    )
    return 0


if __name__ == "__main__":
    for stream in (sys.stdin, sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    try:
        sys.exit(main(sys.argv[1:]))
    except (ValueError, OSError) as exc:
        sys.exit(f"t3build: {exc}")
    except KeyboardInterrupt:
        sys.exit(130)
