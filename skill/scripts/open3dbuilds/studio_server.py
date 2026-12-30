"""Full-viewport T3 Build Studio HTTP server for T3 Code's side-by-side Preview pane.

Serves `t3_preview.render_html(project, full_viewport=True, live_server=True)` of the newest version,
Pin-to-Edit `POST /note` into `<project>/.live/events.jsonl`, manufacturing downloads, `/live-status`
for the Following Agent banner, and `/physics/*` backed by one lazily created MuJoCo engine.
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
from urllib.parse import quote, unquote

from .live import Live, read_json, remove, running, write_private
from .pcb_gen import _PACK_INPUTS
from .pipeline import versions
from .studio_tools import Tools, artifact, board_summary, circuit_summary
from .t3_preview import _order_download, render_html

MAX_BODY = 64 * 1024
MAX_DISCARD = 200 * 2**20
DOING_SECONDS = 120  # a "doing" line counts as work in progress for this long
LOCAL_HOST = re.compile(r"(127\.0\.0\.1|localhost|\[::1\])(:\d+)?")
UNBUILT = "live"  # what the page shows as version before the first build
# Everything besides the version that the page shows.
PAGE_SOURCES = (
    "try_physics.json",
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
    *("pcb_mfg/" + name for name in _PACK_INPUTS),
)
INLINE_TYPES = {".png": "image/png", ".svg": "image/svg+xml"}


def _kit_name(title, version):
    """Match fileStem() in the offline preview, including the 60 code point limit."""
    title = unicodedata.normalize("NFC", title or "")
    clean = "".join(c if c in "_-" or unicodedata.category(c)[0] in "LMN" else " " for c in title)
    stem = re.sub(" +", "-", clean)[:60].strip("-") or "t3-build"
    return f"{stem}-{version}.zip"


def create_engine(project: Path):
    """Imported here so that the Studio also works without MuJoCo."""
    from .live_physics import LivePhysicsEngine

    engine = LivePhysicsEngine(project)
    try:
        engine.start()
    except Exception:
        engine.close()
        raise
    return engine


class Pages:
    """The newest version and its rendered page."""

    def __init__(self, project: Path):
        self.project = project
        self.lock = threading.Lock()
        self.key = None
        self.html = b""
        self.title = project.name

    def latest(self) -> Path | None:
        found = versions(self.project)
        return found[-1] if found else None

    def version(self) -> str:
        latest = self.latest()
        return latest.name if latest else UNBUILT

    def _key(self):
        """What the page depends on. design.py counts only until there is a version."""
        version = self.version()
        sources = [*PAGE_SOURCES, *(["design.py"] if version == UNBUILT else [])]
        stamps = []
        for name in sources:
            try:
                stamps.append((self.project / name).stat().st_mtime_ns)
            except OSError:
                stamps.append(None)
        return version, *stamps

    def page(self) -> bytes:
        with self.lock:
            key = self._key()
            if key != self.key:
                try:
                    html, data = render_html(self.project, full_viewport=True, live_server=True)
                except (Exception, SystemExit):
                    # design.py is often half edited, and may end with SystemExit. The last good page is more useful than an error.
                    if not self.html:
                        raise
                else:
                    self.html, self.title = html.encode("utf-8"), data["title"]
                self.key = key
            return self.html


class Physics:
    """At most one engine, and only for the version that is newest."""

    def __init__(self, project: Path, version):
        self.project = project
        self.version = version
        self.lock = threading.Lock()
        self.engine = None
        self.built_for = None
        self.closed = False

    def _version_key(self):
        version = self.version()
        if version != UNBUILT:
            return version
        try:
            mtime = (self.project / "design.py").stat().st_mtime_ns
        except OSError:
            mtime = None
        return version, mtime

    def get(self):
        """(engine, None) or (None, reason). Building one may take seconds; other requests wait for it."""
        with self.lock:
            if self.closed:
                return None, "Studio is closing"
            version = self._version_key()
            if self.engine and self.built_for != version:
                self._drop()
            if not self.engine:
                try:
                    self.engine = create_engine(self.project)
                except Exception as exc:
                    return None, f"{type(exc).__name__}: {exc}"[:400]
                self.built_for = version
            return self.engine, None

    def refresh(self):
        """End the engine of an older version. Its streams end too, so open pages notice."""
        with self.lock:
            if self.engine and self.built_for != self._version_key():
                self._drop()

    def close(self):
        with self.lock:
            self.closed = True
            if self.engine:
                self._drop()

    def _drop(self):
        engine, self.engine = self.engine, None
        # An engine that fails to close must not end the thread that watches for `studio --stop`.
        with contextlib.suppress(Exception):
            engine.close()


class Status:
    """What the agent does at the moment, for `/live-status`."""

    def __init__(self, live: Live, version):
        self.live = live
        self.version = version
        self.lock = threading.Lock()
        self.stamp = None
        self.log = {}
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
        out = {
            "agent": self._agent(log),
            "listening": waiting.get("until", 0) > time.time() and running(waiting.get("pid")),
            "version": self.version(),
            "unreadNotes": log["unread"],
            "replies": log.get("replies") or [],
        }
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
            path = self.path.split("?", 1)[0]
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
                engine, reason = physics.get()
                return self.reply(200, engine.info() if engine else {"available": False, "reason": reason})
            if path == "/physics/stream":
                engine, reason = physics.get()
                return engine.serve_sse(self) if engine else self.unavailable(reason)
            if path.startswith("/download/"):
                return self.download(path[len("/download/") :])
            if path in tools.reports:
                return self.reply(*tools.report(path))
            if path.startswith("/artifact/"):
                return self.artifact(path[len("/artifact/") :])
            return self.refuse(404, "Unknown address")

        def do_POST(self):
            if not self.local():
                self.body()
                return self.refuse(403, "Only available on this computer")
            # Notes reach the agent as instructions, so no other site may write one.
            origin = self.headers.get("Origin")
            if origin is not None and origin != f"http://{self.headers.get('Host')}":
                self.body()
                return self.refuse(403, "Foreign origin")
            if self.path == "/physics/cmd":
                engine, reason = physics.get()
                if engine:
                    return engine.serve_cmd(self)
                self.body()
                return self.unavailable(reason)
            if self.path in tools.actions:
                return self.tool(self.path)
            note = self.record()
            if self.path != "/note":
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
                if name.lstrip("/") == "pcb_mfg/jlcpcb_order_pack.zip":
                    try:
                        from .pcb_gen import mfg_summary

                        pcb = board_summary(pages.project)
                        mfg = (pcb or {}).get("mfg") or mfg_summary(pages.project)
                        info = _order_download(
                            pcb,
                            mfg,
                            circuit_summary(pages.project),
                            "en",
                        )
                        if info.get("circuitFailed"):
                            filename = "INSPECT_ONLY_DO_NOT_ORDER_jlcpcb.zip"
                    except Exception:
                        pass
                return self.attach(target, filename)
            # An SVG opened on its own could otherwise run scripts with the rights of this page.
            policy = "sandbox; default-src 'none'; style-src 'unsafe-inline'; img-src data:"
            return self.reply(200, target.read_bytes(), mime, Content_Security_Policy=policy)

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


def serve_studio(project: Path, port: int = 0):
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

    pages = Pages(project)
    pages.page()
    physics = Physics(project, pages.version)
    status = Status(live, pages.version)
    tools = Tools(project, live, built=physics.refresh)

    httpd = ThreadingHTTPServer(("127.0.0.1", port), make_handler(live, pages, physics, status, tools))
    actual_port = httpd.server_address[1]
    url = f"http://127.0.0.1:{actual_port}/"
    write_private(
        info_path,
        {"pid": os.getpid(), "port": actual_port, "url": url, "title": pages.title},
    )

    def watch():
        while not stop_flag.exists():
            physics.refresh()
            time.sleep(0.2)
        httpd.shutdown()

    threading.Thread(target=watch, daemon=True).start()
    try:
        httpd.serve_forever()
    finally:
        physics.close()
        httpd.server_close()
        if (read_json(info_path) or {}).get("pid") == os.getpid():
            remove(info_path)
        remove(stop_flag)
