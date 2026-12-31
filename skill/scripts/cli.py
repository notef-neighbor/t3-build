#!/usr/bin/env python3
"""T3 Build: design printable parts with an agent while a Studio shows the result.

Start with `open`, describe the parts with `plan`, then edit design.py and call `step` after each
change. The project folder follows the command. For easyeda, sculta, circuit, pcb, firmware
and robot, put it after the subcommand.
Python 3.9+, no packages needed here.
CAD work runs in its own environment, which uv installs on first use.
"""

from __future__ import annotations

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

import commands  # noqa: E402
from open3dbuilds import environment  # noqa: E402
from open3dbuilds.live import Live, read_json, running  # noqa: E402

ENGINE = HERE / "engine.py"
EXAMPLES = HERE.parent / "assets" / "examples"
DIRECT = (
    "build verify history restore inspect printers check-printers import-printers slice-check selftest physics section trajectory "
    "preview-html look easyeda"
).split()


def show(data):
    print(json.dumps(data, ensure_ascii=False, indent=2))


# The CAD engine ----------------------------------------------------------------------------------


def engine(arguments, project=None):
    """Run engine.py in its own environment. Strength studies need gmsh, which is GPL software, so it
    is installed only when a design asks for one."""
    file = project / "design.py" if project else None
    asks = file and file.is_file() and re.search(r"\.stress\(", file.read_text(encoding="utf-8"))
    python = environment.wait(bool(asks) or "--full" in arguments)
    return subprocess.run(
        [python, str(ENGINE), *arguments],
        capture_output=True,
        text=True,
        encoding="utf-8",
        env={**os.environ, "PYTHONUTF8": "1"},  # Windows would use the encoding of its language
        check=False,
    )


def ask(live, argv):
    """The answer of an engine command, and what went wrong if anything did."""
    done = engine(argv, live.project)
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


def tracked(live, argv):
    """Run the engine between run.start and run.end, whatever happens to it."""
    key = secrets.token_hex(3)
    with live.exclusive():
        live.heal()
        live.emit("run.start", run=key, kind=argv[0], pid=os.getpid())
        began, result, problem = time.time(), None, {"message": "The run stopped unexpectedly"}
        try:
            result, problem = ask(live, argv)
        except KeyboardInterrupt:
            problem = {"message": "Interrupted"}
        except (OSError, ValueError) as exc:
            problem = {"message": str(exc)}
        finally:
            live.emit(
                "run.end",
                run=key,
                ok=not problem,
                seconds=round(time.time() - began, 1),
                **({"error": problem} if problem else {}),
            )
    return result, problem


# The Studio --------------------------------------------------------------------------------------


def respond(live, result):
    """Every answer to the agent carries whatever the person wrote meanwhile."""
    notes = live.collect()
    show({**result, **({"notes": notes} if notes else {})})


def studio_server(live):
    """The running Studio of this project, or None."""
    info = read_json(live.root / "studio_server.json") or {}
    return info if info.get("pid") and running(info["pid"]) else None


def physics_info(info):
    """What the engine of the Studio simulates. The first question builds it, which may take a while."""
    with urllib.request.urlopen(info["url"] + "physics/info", timeout=120) as reply:
        return json.load(reply)


def start_studio(args, live, port):
    """Spawn the detached server and wait until its info file reports a live process."""
    python = environment.wait()
    log = live.root / "studio_server.log"
    live.root.mkdir(parents=True, exist_ok=True)
    flags = ["--assembled"] * args.assembled + ["--free-base"] * args.free_base
    with open(str(log), "wb") as stream:
        child = subprocess.Popen(
            [python, str(ENGINE), "serve-studio", str(live.project), f"--port={port}", f"--mode={args.mode}", *flags],
            stdin=subprocess.DEVNULL,
            stdout=stream,
            stderr=stream,
            close_fds=True,
            **({"creationflags": 0x00000208} if os.name == "nt" else {"start_new_session": True}),
        )
    deadline = time.time() + 15
    while time.time() < deadline and child.poll() is None:
        if info := studio_server(live):
            return info
        time.sleep(0.08)
    reason = log.read_text(encoding="utf-8", errors="replace").strip().splitlines()
    raise ValueError("Studio server could not start" + (f": {reason[-1]}" if reason else ""))


def open_studio(args, live):
    info, port, state = studio_server(live), args.port, {}
    if info and port and port != info["port"]:
        close_studio(live)
        info = None
    if args.tab == "try":
        info = info or start_studio(args, live, port)
        state = physics_info(info)
        loose = state.get("mode") == "free" and info.get("assembled", True) != args.assembled
        other = args.mode not in ("auto", state.get("mode")) or (args.free_base and not state.get("freeBase"))
        if loose or other or not state.get("available"):
            # At the same address, so that an open tab goes on.
            close_studio(live)
            info = start_studio(args, live, info["port"])
            state = physics_info(info)
        if not state.get("available"):
            raise ValueError(f"The Studio runs at {info['url']}, but live physics does not: {state.get('reason')}")
    info = info or start_studio(args, live, port)
    url = info["url"] + (f"?tab={args.tab}" if args.tab else "")
    try:
        opened = not args.no_browser and webbrowser.open(url)
    except webbrowser.Error:
        opened = False
    page = live.project / "t3_preview.html"
    inline_html = info.get("inlineHtml") or (str(page) if page.is_file() else None)
    show = [{"tool": "preview_open", "url": url, "keepOpen": True}]
    if inline_html:
        show.append({"tool": "html_render", "file": inline_html})
    return {
        "ok": True,
        **({"engine": f"{state['engine']} (live interactive)", "mode": state["mode"]} if state else {}),
        "url": url,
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
    info = studio_server(live)
    if not info:
        return {"studio": "was not open"}
    (live.root / "studio_stop").touch()
    deadline = time.time() + 6
    while running(info["pid"]) and time.time() < deadline:
        time.sleep(0.1)
    return {"studio": "still closing" if running(info["pid"]) else "closed"}


# Commands ----------------------------------------------------------------------------------------


def parse(argv):
    return commands.parse(argv, __doc__)


def local(command, args):
    """Needs no CAD engine, so it works before that is installed."""
    live = Live(args.project) if getattr(args, "project", None) and args.project.is_dir() else None
    with live.busy(args.command) if live else nullcontext():
        try:
            result = command.call(args)
        except (OSError, ValueError) as exc:
            result = {"ok": False, "error": str(exc)}
    show(result)
    return 1 if result.get("ok") is False else 0


def direct(args, argv):
    """The engine answers. A command that publishes a version shows up in the Studio."""
    project = args.project.resolve() if getattr(args, "project", None) else None
    live = Live(project) if project and project.is_dir() else None
    if live and live.active and (args.command == "build" or (args.command == "restore" and not args.to)):
        result, problem = tracked(live, argv)
        if problem:
            raise ValueError(problem["message"])
        respond(live, result)
        return 0
    with live.busy(args.command) if live else nullcontext():
        done = engine(argv, project)
    sys.stdout.write(done.stdout)
    sys.stderr.write(done.stderr)
    return done.returncode


def setup(args):
    show(environment.setup(args.studies))
    return 0


def tell_update(found):
    if found.get("available"):
        command = found.get("command", "t3build update skill")
        sys.stderr.write(f"[T3 Build] Update available: v{found.get('current')} -> v{found.get('latest')} — run: {command}\n")


def check(args):
    from open3dbuilds.doctor import doctor

    result = doctor()
    tell_update(result.get("update") or {})
    show(result)
    return 0 if result.get("ok") else 1


def update(args):
    from open3dbuilds import doctor

    result = doctor.update(args.components or None)
    show(result)
    return 0 if result.get("ok") else 1


def start(args, live, argv):
    """A first design.py. The folder may exist already, because open creates it."""
    project = live.project
    if (project / "design.py").exists():
        raise ValueError(f"{project} already has a design.py")
    if args.from_file:
        return direct(args, argv)
    (project / "inputs").mkdir(parents=True, exist_ok=True)
    shutil.copyfile(str(EXAMPLES / f"{args.example}.py"), str(project / "design.py"))
    show({"design": str(project / "design.py"), "example": args.example})
    return 0


def open_project(args, live, argv):
    live.project.mkdir(parents=True, exist_ok=True)
    created = live.create(fresh=args.fresh, title=args.title, lang=args.lang)
    installing = environment.begin()
    answer = {"session": "new" if created else "continued", "engine": environment.describe(installing)}
    if installing or not (live.project / "design.py").is_file():
        hint = "Write a first design.py, run step, then run studio to show it"
        show({"project": str(live.project), **answer, "studio": "closed", "nextAction": hint})
    else:
        show({**open_studio(args, live), **answer})
    return 0


def studio(args, live, argv):
    if args.stop:
        return close(args, live, argv)
    try:
        from open3dbuilds.doctor import check_update

        tell_update(check_update())
    except Exception:
        pass
    show(open_studio(args, live))
    return 0


def close(args, live, argv):
    show(close_studio(live))
    return 0


def attempt(args, live, argv):
    with live.busy("try"):
        result, problem = ask(live, argv)
    result = result if isinstance(result, dict) else {"ok": False, "error": problem}
    respond(live, result)
    return 0 if result.get("ok") else 1


def plan(args, live, argv):
    parts = []
    for item in args.part or ():
        key, _, label = item.partition("=")
        if not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_-]{0,60}", key):
            raise ValueError(f"Use --part id=Label with a short ASCII id, not {item!r}")
        parts.append({"id": key, "label": label or key})
    data = {"title": args.title, "summary": args.summary, "size": args.size, "parts": parts or None}
    live.emit("plan", **{k: v for k, v in data.items() if v is not None})
    respond(live, {"planned": len(parts)})
    return 0


def tell(args, live, argv):
    live.emit(args.command, text=args.text[:2000])
    respond(live, {})
    return 0


def step(args, live, argv):
    if args.say:
        live.emit("say", text=args.say[:2000])
    result, problem = tracked(live, argv)
    result = result if isinstance(result, dict) else {"ok": False, "error": problem}
    if args.next and result.get("ok"):
        live.emit("doing", text=args.next[:2000])
    respond(live, result)
    return 0 if result.get("ok") else 1


def notes(args, live, argv):
    found = live.wait(args.wait) if args.wait else live.collect()
    if args.all:
        from open3dbuilds.live import present

        found = [present(n) for n in live.inbox(everything=True)]
    show({"notes": found})
    return 0


def reply(args, live, argv):
    known = {n["id"] for n in live.inbox(everything=True)}
    if args.note not in known:
        raise ValueError(f"No note {args.note}. Known notes: {', '.join(sorted(known)) or 'none'}")
    live.emit("note.done", ids=[args.note], text=args.text[:2000])
    show({"done": args.note})
    return 0


def status(args, live, argv):
    last = next(iter([*live.events("run.end")][-1:]), None)
    server = studio_server(live)
    todo = [n for n in live.inbox(everything=True) if n.get("status") != "done" and n.get("kind") != "param"]
    show(
        {
            "project": str(live.project),
            "studio": server["url"] if server else "closed",
            "engine": environment.describe(),
            "lastRun": {k: last[k] for k in ("ok", "seconds", "error") if k in last} if last else None,
            "unreadNotes": len(live.inbox()),
            "openNotes": len(todo),
        }
    )
    return 0


ANYWHERE = {"setup": setup, "doctor": check, "update": update}
NEW_FOLDER = {"init": start, "open": open_project}
NO_SESSION = {"try": attempt, "studio": studio, "live-physics": studio}
SESSION = {"plan": plan, "step": step, "say": tell, "doing": tell, "notes": notes, "reply": reply, "status": status, "close": close}


def main(argv):
    args = parse(argv)
    name = args.command
    if name in DIRECT:
        return direct(args, argv)
    if name in ANYWHERE:
        return ANYWHERE[name](args)
    command = commands.of(args)
    if command.run:
        return local(command, args)
    live = Live(args.project)
    if name in NEW_FOLDER:
        return NEW_FOLDER[name](args, live, argv)
    if not live.project.is_dir():
        raise ValueError(f"No such project folder: {live.project}")
    if name in NO_SESSION:
        return NO_SESSION[name](args, live, argv)
    if name in ("plan", "step", "say", "doing") and not live.active:
        live.create()  # The Studio can be opened later and then shows everything so far.
    if not live.active:
        raise ValueError("This project has no session yet. Run open first")
    return SESSION[name](args, live, argv)


if __name__ == "__main__":
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    try:
        sys.exit(main(sys.argv[1:]))
    except (ValueError, OSError) as exc:
        sys.exit(f"t3build: {exc}")
    except KeyboardInterrupt:
        sys.exit(130)
