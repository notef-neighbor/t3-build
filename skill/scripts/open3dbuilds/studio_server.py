"""Full-viewport T3 Build Studio HTTP server for T3 Code's side-by-side Preview pane.

Serves `t3_preview.render_html(project, full_viewport=True, live_server=True)` of the newest version,
Pin-to-Edit `POST /note` into `<project>/.live/events.jsonl`, manufacturing downloads, `/live-status`
for the Following Agent banner, and `/physics/*` backed by one lazily created MuJoCo engine.
`/fea/move-site` solves a strength study again with its load at another place, see `stress`.
`/easyeda/*`, `/sculta/*` and `/artifact/*` belong to the PCB and Sculta tabs, see `studio_tools`.
"""

from __future__ import annotations

import contextlib
import json
import os
import re
import secrets
import signal
import threading
import time
import unicodedata
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, quote, unquote

from . import __version__, pcb_gen, stress, t3_preview
from .live import Live, read_json, remove, running, write_private
from .pcb_gen import _PACK_INPUTS, ORDER_FILES
from .pipeline import UNBUILT, merge, revision, saved_settings, source_files, unbuilt_source_edits, versions
from .studio_tools import Tools, artifact
from .t3_preview import export_preview, render_html

MAX_BODY = 64 * 1024
MAX_DISCARD = 200 * 2**20
DOING_SECONDS = 120  # a "doing" line counts as work in progress for this long
LOCAL_HOST = re.compile(r"(127\.0\.0\.1|localhost|\[::1\])(:\d+)?")
BUILD_TRIES = 3  # engines built in a row for a design that changes meanwhile
# Everything besides the revision that the page shows.
PAGE_SOURCES = (
    "settings.json",
    "try_physics.json",
    "external_trajectory.json",
    "pcb_spec.json",
    "pcb_layout.svg",
    "circuit_sim.json",
    "inputs/pcb_spec.json",
    "inputs/circuit.cir",
    "inputs/firmware.c",
    "inputs/firmware.rs",
    "inputs/sculta_source.sculta",
    "inputs/sculta_model.sculta",
    "pcb_mfg/preflight.json",
    "pcb_mfg/power.json",
    *("pcb_mfg/" + name for name in _PACK_INPUTS),
)
SCENE_DATA = re.compile(r'(<script id="scene-data" type="application/json">)(.*?)(</script>)', re.S)
# The style of the page in a chat and of the page that fills a browser tab, as `render_html` sets it.
FRAME = {
    "@@BODY_BG@@": ("transparent", "#111110"),
    "@@STUDIO_HEIGHT@@": ("540px; min-height: 400px", "100vh"),
    "@@STUDIO_BORDER@@": ("1px solid var(--border, rgba(255,255,255,0.12))", "0"),
    "@@STUDIO_RADIUS@@": ("var(--radius, 12px)", "0"),
}
INLINE_TYPES = {".png": "image/png", ".svg": "image/svg+xml"}


def _kit_name(title, version):
    """Match fileStem() in the offline preview, including the 60 code point limit."""
    title = unicodedata.normalize("NFC", title or "")
    clean = "".join(c if c in "_-" or unicodedata.category(c)[0] in "LMN" else " " for c in title)
    stem = re.sub(" +", "-", clean)[:60].strip("-") or "t3-build"
    return f"{stem}-{version}.zip"


def create_engine(project: Path, **kwargs):
    """Imported here so that the Studio also works without MuJoCo."""
    from .live_physics import LivePhysicsEngine

    engine = LivePhysicsEngine(project, **kwargs)
    try:
        engine.start()
    except Exception:
        engine.close()
        raise
    return engine


_design_lock = threading.Lock()


def _running_design(rev):
    """Before the first build, page and engine both run design.py, and neither runpy nor the CAD kernel is made for two at once."""
    return _design_lock if rev.startswith(UNBUILT) else contextlib.nullcontext()


def _newest(paths) -> int:
    return max((p.stat().st_mtime_ns for p in paths if p.is_file()), default=0)


def _own_preview(project: Path):
    """(text, scene) of a t3_preview.html that shows design.py as it is now, or None.

    Only before the first build. A version is read from its files, so its page never runs design.py.
    """
    page = project / "t3_preview.html"
    rev = revision(project)
    if not rev.startswith(UNBUILT) or not page.is_file():
        return None
    code = (*t3_preview.PANELS.iterdir(), Path(t3_preview.__file__))
    if page.stat().st_mtime_ns < _newest((*(project / name for name in PAGE_SOURCES), *code)):
        return None
    try:
        text = page.read_text(encoding="utf-8")
        data = json.loads(SCENE_DATA.search(text).group(2))
        return (text, data) if (data["revision"], data["t3BuildVersion"]) == (rev, __version__) else None
    except (OSError, ValueError, AttributeError, KeyError, TypeError):
        return None


def _live_page(project: Path):
    """What `render_html(project, full_viewport=True, live_server=True)` returns, without a run of design.py, or None."""
    found = _own_preview(project)
    if not found:
        return None
    text, data = found
    chat = tab = (t3_preview.PANELS / "studio.css").read_text(encoding="utf-8")
    for token, (inline, full) in FRAME.items():
        chat, tab = chat.replace(token, inline), tab.replace(token, full)
    if text.count(chat) != 1:
        return None
    data.update(liveServer=True, boardImages={},
                params=t3_preview._sliders({p["key"]: p for p in data["params"]}, saved_settings(project)))
    raw = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("<", r"\u003c")
    return SCENE_DATA.sub(lambda m: m[1] + raw + m[3], text.replace(chat, tab), count=1), data


def _inline_page(project: Path) -> str | None:
    """The page for the chat. One that is up to date stays as it is."""
    page, built = project / "t3_preview.html", versions(project)
    if built:
        fresh = page.is_file() and page.stat().st_mtime_ns >= _newest([built[-1] / "files" / "report.json"])
    else:
        fresh = _own_preview(project)
    if not fresh:
        with contextlib.suppress(OSError):  # a folder that cannot be written still has a Studio
            export_preview(project)
    return str(page) if page.is_file() else None


class Pages:
    """The newest version and its rendered page."""

    def __init__(self, project: Path):
        self.project = project
        self.lock = threading.Lock()
        self.key = None
        self.html = b""
        self.title = project.name
        self.params = []

    def latest(self) -> Path | None:
        found = versions(self.project)
        return found[-1] if found else None

    def _key(self):
        """What the page depends on."""
        stamps = []
        for name in PAGE_SOURCES:
            try:
                stamps.append((self.project / name).stat().st_mtime_ns)
            except OSError:
                stamps.append(None)
        return revision(self.project), *stamps

    def page(self) -> bytes:
        with self.lock:
            key = self._key()
            if key != self.key:
                try:
                    with _running_design(key[0]):
                        html, data = _live_page(self.project) or render_html(self.project, full_viewport=True, live_server=True)
                except (Exception, SystemExit):
                    # design.py is often half edited, and may end with SystemExit. The last good page is more useful than an error.
                    if not self.html:
                        raise
                else:
                    self.html, self.title, self.params = html.encode("utf-8"), data["title"], data["params"]
                self.key = key
            return self.html


class Physics:
    """At most one engine. It runs on until the engine of a newer revision works, so a half edited design.py never stops it."""

    def __init__(self, project: Path, *, engine_kwargs: dict | None = None, stop_event=None):
        self.project = project
        self.engine_kwargs = dict(engine_kwargs or {})
        self.stop_event = stop_event
        self.lock = threading.Lock()  # guards the fields below and is never held while an engine is built
        self.building = threading.Lock()
        self.engine = None
        self.closed = False
        self.viewers = 0
        self._revision = None
        self._failed_rev = None
        self._stale_reason = None

    def _version_key(self) -> str:
        return revision(self.project)

    def _settled(self, rev) -> bool:
        """Whether there is nothing to build for this revision."""
        with self.lock:
            if self.engine and rev == self._revision:
                self._failed_rev = self._stale_reason = None  # a broken edit was taken back
            return self.closed or bool(self.engine) and rev in (self._revision, self._failed_rev)

    def _build(self) -> str | None:
        """Swaps in an engine of the current revision, or says why there is none."""
        for _ in range(BUILD_TRIES):
            rev = self._version_key()
            if self._settled(rev):
                return None
            try:
                with _running_design(rev):
                    fresh = create_engine(self.project, **self.engine_kwargs)
                    if self.stop_event is not None:
                        fresh._stop_server = self.stop_event
            except (Exception, SystemExit) as exc:
                reason = f"{type(exc).__name__}: {exc}"[:400]
                with self.lock:
                    if self.engine:
                        self._failed_rev, self._stale_reason = rev, reason
                return reason
            if self._version_key() != rev:
                self._end(fresh)  # it may contain either revision
                continue
            with self.lock:
                if self.closed:
                    old = fresh
                else:
                    old, self.engine, self._revision = self.engine, fresh, rev
                    self._failed_rev = self._stale_reason = None
            self._end(old)
            return None
        return "The design keeps changing"

    def get(self):
        """(engine, None) or (None, reason). Building one may take seconds; other requests wait for it."""
        reason = None
        if not self._settled(self._version_key()):
            with self.building:
                reason = self._build()
        with self.lock:
            if self.closed:
                return None, "Studio is closing"
            return (self.engine, None) if self.engine else (None, reason)

    def running(self):
        """Like get(), but never waits while there is an engine, so that a drag goes on during an edit."""
        engine = self.engine
        return (engine, None) if engine else self.get()

    def _state(self) -> dict:
        return {"revision": self._revision, "stale": bool(self._stale_reason), "staleReason": self._stale_reason}

    def state(self) -> dict:
        with self.lock:
            return self._state()

    def info(self) -> dict:
        _, reason = self.get()
        with self.lock:
            if not self.engine:
                return {"available": False, "reason": reason}
            return {**self.engine.info(), **self._state()}

    def stream(self, handler, asked=None):
        """The states of the engine. `asked` is the revision that the page shows; it never gets the poses of another one."""
        reason = None
        if asked is None or asked != self.state()["revision"]:
            reason = self.get()[1]
        with self.lock:
            engine, state = self.engine, self._state()
            serve = engine and asked in (None, state["revision"])
            if serve:
                self.viewers += 1
        if not engine:
            return handler.unavailable(reason or "Studio is closing")
        if not serve:
            return handler.refuse(409, "The design changed. Reload the page")
        out = handler.wfile
        handler.wfile = EventStream(out, self.state, state["revision"])
        try:
            return engine.serve_sse(handler)
        finally:
            handler.wfile = out
            with self.lock:
                self.viewers -= 1

    def refresh(self):
        """Replace the engine if it is outdated."""
        if self.engine:
            self.get()

    def close(self):
        with self.lock:
            self.closed = True
            engine, self.engine = self.engine, None
        self._end(engine)

    @staticmethod
    def _end(engine):
        # An engine that fails to close must not end the thread that follows the sources.
        with contextlib.suppress(Exception):
            if engine:
                engine.close()


class EventStream:
    """The output of an engine's event stream. Adds an `info` event between two messages when the design broke or works again."""

    def __init__(self, out, state, shown):
        self.out, self.state = out, state
        self.said = {"revision": shown, "stale": False, "staleReason": None}

    def write(self, data):
        if data.startswith((b"data:", b":")):  # not into the HTTP headers
            state = self.state()
            if state != self.said:
                self.said = state
                data = f"event: info\ndata: {json.dumps(state, ensure_ascii=False)}\n\n".encode() + data
        return self.out.write(data)

    def flush(self):
        self.out.flush()


class Status:
    """What the agent does at the moment, for `/live-status`."""

    def __init__(self, live: Live):
        self.live = live
        self.lock = threading.Lock()
        self.stamp = None
        self.log = {}
        self.edits = (None, False)  # stamps of the sources, whether they changed since the newest version
        self._update: dict | None = None
        threading.Thread(target=self._probe_update, daemon=True).start()

    def _probe_update(self):
        try:
            from .doctor import check_update

            info = check_update()
            if info.get("available"):
                self._update = info
        except Exception:
            pass

    def _unbuilt(self) -> bool:
        """`unbuilt_source_edits`, which reads every source, only after one of them changed. The page asks every 1.5 s."""
        project = self.live.project
        try:
            stamps = [revision(project), *((str(f), s.st_mtime_ns, s.st_size) for f in
                      (*source_files(project), project / "settings.json") if f.is_file() for s in [f.stat()])]
        except (OSError, ValueError):
            return self.edits[1]  # design.py is missing, for a moment while an editor replaces it
        if stamps != self.edits[0]:
            self.edits = stamps, unbuilt_source_edits(project)
        return self.edits[1]

    def _read_log(self) -> dict:
        try:
            stat = self.live.log.stat()
            stamp = (stat.st_size, stat.st_mtime_ns)
        except OSError:
            return {"run": None, "ended": -1, "doing": None, "text": None, "unread": 0, "replies": []}
        with self.lock:
            if stamp != self.stamp:
                run, ended, doing, text = None, -1, None, None
                replies = []
                for event in self.live.events("run.start", "run.end", "doing", "say", "note.done"):
                    kind = event["type"]
                    if kind == "run.start":
                        run = event
                    elif kind == "run.end":
                        ended = event["n"]
                        if run and event.get("run") in (None, run.get("run")):
                            run = None
                    elif kind == "note.done":
                        replies.append({
                            "ids": list(event.get("ids") or []),
                            "text": str(event.get("text") or ""),
                            "t": event.get("t"),
                        })
                    else:
                        text = str(event.get("text") or "").strip() or text
                        if kind == "doing":
                            doing = event
                self.log = {
                    "run": run,
                    "ended": ended,
                    "doing": doing,
                    "text": text,
                    "unread": len(self.live.inbox()),
                    "replies": replies[-24:],
                }
                self.stamp = stamp
            return self.log

    def _agent(self, log) -> dict:
        run, doing = log["run"], log["doing"]
        busy_path = self.live.root / "busy.json"
        busy = read_json(busy_path) or {}
        # Processes end without a trace in the log, so this part is never cached.
        # A build that the person started in the Studio is not the agent's work.
        if run and run.get("by") != "user" and running(run.get("pid")):
            kind, since = run.get("kind"), run.get("t")
        elif running(busy.get("pid")):
            kind = busy.get("kind")
            try:
                since = round(busy_path.stat().st_mtime, 3)
            except OSError:
                since = None
        elif doing and doing["n"] > log["ended"] and time.time() - (doing.get("t") or 0) < DOING_SECONDS:
            kind, since = None, doing.get("t")
        else:
            return {"active": False, "kind": None, "label": None, "since": None}
        return {"active": True, "kind": kind, "label": log["text"] or kind, "since": since}

    def read(self) -> dict:
        log = self._read_log()
        waiting = read_json(self.live.root / "listening.json") or {}
        rev = revision(self.live.project)
        out = {
            "agent": self._agent(log),
            "listening": waiting.get("until", 0) > time.time() and running(waiting.get("pid")),
            "version": UNBUILT if rev.startswith(UNBUILT) else rev,
            "revision": rev,
            "unreadNotes": log["unread"],
            "replies": log.get("replies") or [],
        }
        if self._unbuilt():
            out["unbuiltEdits"] = True
        if self._update and self._update.get("available"):
            out["update"] = self._update
        return out


def make_handler(live: Live, pages: Pages, physics: Physics, status: Status, tools: Tools):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return

        def handle_one_request(self):
            try:
                super().handle_one_request()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                self.close_connection = True

        def reply(self, code, body, mime="application/json", **headers):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            for key, value in headers.items():
                self.send_header(key.replace("_", "-"), value)
            self.end_headers()
            self.wfile.write(body)

        def refuse(self, code, message):
            self.reply(code, {"ok": False, "error": message})

        def local(self):
            """Stops other sites that point a domain at 127.0.0.1."""
            return bool(LOCAL_HOST.fullmatch(self.headers.get("Host", "")))

        def body(self, limit=MAX_BODY):
            """The request body, or None when its length is missing, wrong or above the limit."""
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                return None
            return self.rfile.read(length) if 0 <= length <= limit else None

        def discard(self, length):
            """Read what is too large anyway. A browser that cannot finish sending never sees the answer."""
            left = min(length, MAX_DISCARD)
            while left > 0 and (chunk := self.rfile.read(min(left, 2**16))):
                left -= len(chunk)

        def record(self, limit=MAX_BODY):
            """The body as a JSON object, or None."""
            raw = self.body(limit)
            try:
                data = json.loads(raw.decode("utf-8")) if raw else None
            except ValueError:
                return None
            return data if isinstance(data, dict) else None

        def do_GET(self):
            path, _, query = self.path.partition("?")
            if not self.local():
                return self.refuse(403, "Only available on this computer")
            if path in ("/", "/index.html"):
                try:
                    return self.reply(200, pages.page(), "text/html; charset=utf-8")
                except (Exception, SystemExit) as exc:
                    return self.refuse(500, f"{type(exc).__name__}: {exc}"[:400])
            if path == "/ping":
                return self.reply(200, {"app": "open3dbuilds-studio", "title": pages.title})
            if path == "/live-status":
                return self.reply(200, status.read())
            if path == "/physics/info":
                return self.reply(200, physics.info())
            if path in ("/physics/stream", "/stream"):
                return physics.stream(self, parse_qs(query).get("revision", [None])[0])
            if path.startswith("/download/"):
                return self.download(path[len("/download/") :])
            if path in tools.reports:
                return self.reply(*tools.report(path))
            if path.startswith("/artifact/"):
                return self.artifact(path[len("/artifact/") :])
            return self.refuse(404, "Unknown address")

        def do_POST(self):
            path = self.path.partition("?")[0]
            if not self.local():
                self.body()
                return self.refuse(403, "Only available on this computer")
            # Notes reach the agent as instructions, so no other site may write one.
            origin = self.headers.get("Origin")
            if origin is not None and origin != f"http://{self.headers.get('Host')}":
                self.body()
                return self.refuse(403, "Foreign origin")
            if path in ("/physics/cmd", "/cmd"):
                engine, reason = physics.running()
                if engine:
                    return engine.serve_cmd(self)
                self.body()
                return self.unavailable(reason)
            if path in tools.actions:
                return self.tool(path)
            note = self.record()
            if path == "/param":
                return self.param(note or {})
            if path == "/fea/move-site":
                return self.move_site(note)
            if path != "/note":
                return self.refuse(404, "Unknown address")
            return self.note(note)

        def tool(self, path):
            limit = tools.limit(path)
            length = self.headers.get("Content-Length", "")
            if length.isdecimal() and int(length) > limit:
                self.discard(int(length))
                return self.refuse(413, f"At most {limit // 1024} KB are accepted here")
            data = self.record(limit)
            if data is None:
                return self.refuse(400, "Expected a JSON object")
            return self.reply(*tools.run(path, data))

        def unavailable(self, reason):
            self.reply(503, {"ok": False, "available": False, "reason": reason, "error": reason})

        def download(self, name):
            latest = pages.latest()
            target = None
            if latest:
                try:
                    root = latest.resolve()
                    target = (root / unquote(name).lstrip("/")).resolve()
                    if not target.is_relative_to(root) or not target.is_file():
                        target = None
                except (OSError, ValueError):
                    target = None
            if not target:
                return self.refuse(404, "No such file in this version")
            if target == root / "kit.zip":
                report = read_json(root / "files" / "report.json", {})
                return self.attach(target, _kit_name(report.get("title", pages.project.name), latest.name))
            return self.attach(target)

        def attach(self, target, filename=None):
            filename = filename or target.name
            label = re.sub(r"[^\w .-]+", "_", filename, flags=re.ASCII)
            encoded = quote(filename, safe="")
            return self.reply(
                200,
                target.read_bytes(),
                "application/octet-stream",
                Content_Disposition=f"attachment; filename=\"{label}\"; filename*=UTF-8''{encoded}",
            )

        def artifact(self, name):
            target = artifact(pages.project, name)
            if not target:
                return self.refuse(404, "No such generated file")
            mime = INLINE_TYPES.get(target.suffix.lower())
            if not mime:
                filename = None
                try:
                    rel = target.resolve().relative_to(pages.project.resolve())
                except ValueError:
                    rel = None
                if rel is not None and rel.parts and rel.parts[0] == "pcb_mfg":
                    # Check the resolved target path so percent-encoded URLs (%2F, %70, ...) can never bypass order gating.
                    key = {file: key for key, file in ORDER_FILES.items()}.get(target.name.lower())
                    filename = key and pcb_gen.order_state(pages.project)["download"][key]
                return self.attach(target, filename)
            # An SVG opened on its own could otherwise run scripts with the rights of this page.
            policy = "sandbox; default-src 'none'; style-src 'unsafe-inline'; img-src data:"
            return self.reply(200, target.read_bytes(), mime, Content_Security_Policy=policy)

        def param(self, data):
            """A slider of the Editor. The value is saved like one of `step --set`, and the agent gets a note."""
            key, value = data.get("key"), data.get("value")
            spec = next((p for p in pages.params if p["key"] == key), None)
            if not spec or type(value) not in (int, float) or not spec["min"] <= value <= spec["max"]:
                return self.refuse(400, "Unknown parameter or a value outside its limits")
            if spec["integer"]:
                value = round(value)
            # A run that is still going writes the settings it began with, so the slider waits for its end.
            with live.exclusive("user"):
                settings = merge(saved_settings(live.project), {"params": {key: value}})
                settings.setdefault("pinned", sorted(settings["params"]))
                write_private(live.project / "settings.json", settings)
            # A slider that moves again before the agent looked updates its note.
            known = next((n for n in live.inbox() if n.get("key") == key), {})
            nid, was = known.get("id") or "n_" + secrets.token_hex(3), known.get("was", spec["value"])
            live.emit("note", id=nid, kind="param", key=key, label=spec["label"], value=value, was=was)
            spec["value"] = value
            return self.reply(200, {"ok": True, "id": nid, "value": value})

        def move_site(self, data):
            """The load arrow of a strength study was dropped somewhere else. `revision` is what the page shows."""
            if data is None:
                return self.refuse(400, "Expected a JSON object of at most 64 KB")
            if data.get("revision") not in (None, revision(live.project)):
                return self.refuse(409, "The design changed. Reload the page")
            try:
                moved = stress.move_load_site(live.project, data.get("study"), data.get("loadOriginMm"),
                                              data.get("loadDir"), data.get("loadN"))  # fmt: skip
            except stress.StudyNotFound as exc:
                return self.refuse(404, str(exc))
            except ValueError as exc:
                return self.refuse(400, str(exc))
            except Exception as exc:
                return self.refuse(500, f"{type(exc).__name__}: {exc}"[:400])
            return self.reply(200, {"ok": True, **moved})

        def note(self, note):
            if note is None:
                return self.refuse(400, "Expected a JSON object of at most 64 KB")
            nid = "n_" + secrets.token_hex(3)
            extra = {}
            if isinstance(note.get("stroke"), list):
                extra["stroke"] = note["stroke"][:256]
            if isinstance(note.get("camera"), dict):
                extra["camera"] = note["camera"]
            if isinstance(note.get("kind"), str):
                extra["noteKind"] = note["kind"][:40]
            if isinstance(note.get("pin"), int) and not isinstance(note.get("pin"), bool):
                extra["pin"] = note["pin"]
            live.emit(
                "note",
                id=nid,
                kind="note",
                part=note.get("part"),
                label=note.get("label"),
                point=note.get("point"),
                text=str(note.get("text") or "")[:2000],
                **extra,
            )
            return self.reply(200, {"ok": True, "id": nid})

    return Handler


def serve_studio(project: Path, port: int = 0, **engine_kwargs):
    """`engine_kwargs` go to LivePhysicsEngine."""
    if hasattr(signal, "SIGPIPE") and threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGPIPE, signal.SIG_IGN)
    project = Path(project).resolve()
    live = Live(project)
    live.root.mkdir(parents=True, exist_ok=True)
    if not live.active:
        live.create()
    info_path = live.root / "studio_server.json"
    stop_flag = live.root / "studio_stop"
    remove(stop_flag)
    stop_event = threading.Event()

    # In this order design.py runs at most once: the page of the server comes out of the page for the chat.
    inline_html = _inline_page(project)
    pages = Pages(project)
    pages.page()
    physics = Physics(project, engine_kwargs=engine_kwargs, stop_event=stop_event)
    status = Status(live)
    tools = Tools(project, live, built=physics.refresh)

    handler = make_handler(live, pages, physics, status, tools)
    httpd = ThreadingHTTPServer(("127.0.0.1", port), handler)
    actual_port = httpd.server_address[1]
    url = f"http://127.0.0.1:{actual_port}/"
    meta = {"pid": os.getpid(), "port": actual_port, "url": url, "title": pages.title, "inlineHtml": inline_html,
            "assembled": engine_kwargs.get("assembled", True)}  # fmt: skip
    write_private(info_path, meta)

    def watch():
        while not stop_event.is_set() and not stop_flag.exists():
            time.sleep(0.1)
        httpd.shutdown()

    def follow():
        while not physics.closed:
            # Without a viewer the next request does it, so that not every save of a file runs the design.
            if physics.viewers:
                physics.refresh()
            time.sleep(0.2)

    # Two threads, because building an engine takes seconds and must not delay `studio --stop`.
    for task in (watch, follow):
        threading.Thread(target=task, daemon=True).start()
    try:
        httpd.serve_forever()
    finally:
        physics.close()
        httpd.server_close()
        if (read_json(info_path) or {}).get("pid") == os.getpid():
            remove(info_path)
        remove(stop_flag)
