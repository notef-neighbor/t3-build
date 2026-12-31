"""`t3build report`: a sanitized GitHub issue draft, sent only when the caller asks for it with submit=True.

A draft makes no network request and never starts gh. Needs no CAD engine, so that a failed installation
can be reported too. Standard library only, Python 3.9 or later.
"""

from __future__ import annotations

import json
import os
import platform
import re
import shutil
import subprocess
from pathlib import Path
from urllib.parse import quote

from . import __version__, environment
from .easyeda import _write
from .live import Live, read_json

DEFAULT_REPO = "notef-neighbor/t3-build"
KINDS = ("bug", "feature", "feedback")
DRAFT = "issue_draft.md"
MAX_TITLE = 200
MAX_ATTACHMENT = 8 * 1024  # bytes of design.py or of the board spec
# Encoded bytes of the body in the link. GitHub and some browsers refuse links above about 8 KB, and a
# title of 200 Japanese characters needs 1.8 KB of that.
MAX_URL_BODY = 5500
REDACTED = "<REDACTED>"

_HOMES = re.compile(r"""(?i)(?:/Users/|/home/|[A-Za-z]:[\\/]+Users[\\/]+)[^\\/\s"'<>]+""")
_SECRETS = (
    # The lookbehind keeps words like desk-organizer-tray, which contain "sk-".
    (re.compile(r"(?<![A-Za-z0-9])sk-[A-Za-z0-9_-]{12,}"), REDACTED),
    (re.compile(r"gh[opsur]_[A-Za-z0-9_]{10,}|github_pat_[A-Za-z0-9_]{10,}|AIza[A-Za-z0-9_-]{16,}"), REDACTED),
    (re.compile(r"(?<=://)[^/\s:@<>]+:[^/\s@]+(?=@)"), REDACTED),  # https://user:password@host in the setup log
    (
        re.compile(
            r"""(?i)(authorization\\*["']?\s*[:=]\s*\\*["']?(?:bearer|basic|token)\s+"""
            r"""|(?:api[_-]?key|access[_-]?key|token|secret|password|passwd)\\*["']?\s*[:=]\s*)"""
            r"""(?!\\*["']?<REDACTED>)(\\*"[^"\n]*"|\\*'[^'\n]*'|[^\s"']+)"""
        ),
        r"\g<1>" + REDACTED,
    ),
)


def _forms(path):
    """The spellings under which an absolute path can appear in a message."""
    found = []
    for form in (str(path.resolve()), os.path.abspath(str(path))):
        if len(form) < 4:  # "/" or "C:\\" would match everywhere
            continue
        plain = form[len("/private"):] if form.startswith("/private/") else form
        for name in (form, "/private" + plain, plain):
            found += [name, name.replace("\\", "\\\\")]  # the second one as written in JSON
    return sorted(set(found), key=len, reverse=True)


class _Scrubber:
    """Removes paths and credentials, and counts them."""

    def __init__(self, project=None):
        self.count = 0
        home, names = _forms(Path.home()), []
        if project is not None:
            own = [p for p in _forms(Path(project)) if p not in home]
            inside = ["~" + p[len(h) :] for p in own for h in home if p.startswith((h + "/", h + "\\"))]
            names = [(p, "<project>") for p in own + inside]
        names += [(h, "~") for h in home]
        # /Users/al must not match the beginning of /Users/alice or /Users/al.smith.
        end = r"(?![A-Za-z0-9_-]|\.[A-Za-z0-9_])"
        self.rules = [(re.compile(re.escape(name) + end), short) for name, short in names]
        self.rules += [(_HOMES, "~"), *_SECRETS]

    def text(self, text):
        text = str(text).encode("utf-8", "replace").decode("utf-8")
        for pattern, short in self.rules:
            text, n = pattern.subn(short, text)
            self.count += n
        return text

    def data(self, data):
        """Before json.dumps, whose escaped quotes would hide the end of a credential."""
        if isinstance(data, dict):
            return {self.text(k): self.data(v) for k, v in data.items()}
        if isinstance(data, list):
            return [self.data(v) for v in data]
        return self.text(data) if isinstance(data, str) else data


def sanitize_text(text: str, project: Path | None = None) -> str:
    """Text without local paths, user names in paths, and credentials. Safe to apply twice."""
    return _Scrubber(project).text(text)


# Diagnostics -------------------------------------------------------------------------------------


def _collect(read, *args):
    """A damaged project is a reason to report, so no diagnostic may stop the report."""
    try:
        return read(*args)
    except Exception as exc:
        return {"unreadable": f"{type(exc).__name__}: {exc}"[:300]}


def _engines():
    from .doctor import doctor

    # offline: the normal doctor looks for updates and starts to install a missing engine.
    health = doctor(offline=True)
    found = {k: health.get(k) for k in ("ok", "coreReady", "electronicsReady", "missing", "coreMissing", "optionalMissing")}
    version = ((health.get("checks") or {}).get("pcb_gen") or {}).get("version")
    return {**found, **({"t3-pcb": version} if version else {})}


def _setup_problem():
    if environment.ready():
        return None
    log = environment.cache() / "setup.log"
    return log.read_text(encoding="utf-8", errors="replace").strip()[-900:] if log.is_file() else None


def _last_error(project, with_code):
    kinds, failed, recovered = {}, None, False
    for event in Live(project).events("run.start", "run.end"):
        if event["type"] == "run.start":
            kinds[event.get("run")] = event.get("kind")
        elif event.get("ok") is False:
            failed, recovered = event, False
        else:
            recovered = True
    if not failed:
        return None
    error = failed.get("error")
    if isinstance(error, dict):
        keep = ("type", "message", "file", "line", *(("source",) if with_code else ()))
        error = {k: error[k] for k in keep if error.get(k) is not None}
    found = {"command": kinds.get(failed.get("run")), "error": error, "interrupted": failed.get("interrupted")}
    return {**{k: v for k, v in found.items() if v}, "laterRunSucceeded": recovered}


def _without_frames(data):
    if isinstance(data, dict):
        return {k: _without_frames(v) for k, v in data.items() if k not in ("frames", "trajectoryMm", "ja")}
    return [_without_frames(v) for v in data] if isinstance(data, list) else data


def _physics(project):
    result = read_json(project / "try_physics.json")
    if not isinstance(result, dict):
        return None
    return _without_frames({k: result[k] for k in ("mode", "revision", "stable", "warnings", "scope") if k in result})


def _order(project):
    from .circuit import POWER_FILE
    from .pcb_gen import order_state

    order, power = order_state(project), read_json(project / POWER_FILE)
    found = {}
    if order["state"] != "absent":
        found["order"] = {k: order[k] for k in ("state", "blocked", "shorted", "reasons")}
    if isinstance(power, dict):
        checks = [c for c in power.get("checks") or [] if c.get("status") in ("warn", "fail")]
        found["power"] = {
            "verdict": power.get("verdict"),
            "checks": [{k: c.get(k) for k in ("id", "label", "status")} for c in checks],
        }
    return found or None


def _attachment(project, names, scrub):
    """(name, sanitized text) of the first file that exists. Cut after sanitizing, so that no half of a secret stays."""
    path = next((project / name for name in names if (project / name).is_file()), None)
    if not path:
        return None
    text = scrub.text(path.read_text(encoding="utf-8", errors="replace"))
    raw = text.encode("utf-8")
    if len(raw) > MAX_ATTACHMENT:
        text = raw[:MAX_ATTACHMENT].decode("utf-8", "ignore") + "\n[cut after 8 KB]"
    return path.relative_to(project).as_posix(), text


# The issue ---------------------------------------------------------------------------------------


def _fenced(text, language=""):
    longest = max((len(ticks) for ticks in re.findall(r"`{3,}", text)), default=2)
    fence = "`" * (longest + 1)
    return f"{fence}{language}\n{text.rstrip()}\n{fence}"


def _body(project, scrub, kind, summary, repro, include_design, include_board):
    system = f"{platform.system()} {platform.machine()}"
    parts = [
        "## Environment",
        f"- T3 Build: {__version__}\n- OS: {system}\n- Python: {platform.python_version()}\n- Kind: {kind}",
        "## Summary",
        summary.strip(),
    ]
    if repro and repro.strip():
        parts += ["## Reproduction / Steps", repro.strip()]
    found = {"doctor": _collect(_engines), "setupLog": _collect(_setup_problem)}
    if project:
        found["lastError"] = _collect(_last_error, project, include_design)
        found["physics"] = _collect(_physics, project)
        found["board"] = _collect(_order, project)
    found = scrub.data({k: v for k, v in found.items() if v is not None})
    parts += ["## Diagnostics", _fenced(json.dumps(found, ensure_ascii=False, indent=2), "json")]
    for wanted, title, names in (
        (include_design, "Design", ("design.py",)),
        (include_board, "Board", ("pcb_mfg/board_spec.json", "pcb_spec.json", "inputs/pcb_spec.json")),
    ):
        file = _attachment(project, names, scrub) if wanted and project else None
        if file:
            parts += [f"## {title}: `{file[0]}`", _fenced(file[1], "python" if title == "Design" else "json")]
    parts += ["---", "_Drafted by `t3build report`. Local paths and credentials were removed automatically._"]
    return scrub.text("\n\n".join(parts) + "\n")


def _short_body(body):
    """The body for the link. GitHub answers 414 if it is too long."""
    if len(quote(body, safe="")) <= MAX_URL_BODY:
        return body
    note = f"\n\n_Shortened for the link. The full report is in `{DRAFT}`: paste it here before you submit._\n"
    room = MAX_URL_BODY - len(quote(note, safe="")) - 40  # 40: a closing fence
    end = 0
    for end, char in enumerate(body):
        room -= len(quote(char, safe=""))
        if room < 0:
            break
    head = body[:end]
    head = head[: head.rfind("\n")] if head.rfind("\n") > end // 2 else head
    opened = None
    for ticks in re.findall(r"(?m)^`{3,}", head):
        opened = ticks if opened is None else None if ticks == opened else opened
    return head + (f"\n{opened}" if opened else "") + note


def _issue_url(repo, title, body, labels):
    query = [("title", title), ("body", _short_body(body)), *([("labels", ",".join(labels))] if labels else [])]
    return f"https://github.com/{repo}/issues/new?" + "&".join(f"{k}={quote(v, safe='')}" for k, v in query)


def _submit(repo, title, labels, draft):
    """{"submitted": True, "issueUrl"} or {"submitted": False, "reason"}."""
    gh = shutil.which("gh")
    if not gh:
        return {"submitted": False, "reason": "GitHub CLI (gh) is not installed"}
    # GH_HOST of a company server would send the report there.
    env = {**os.environ, "GH_HOST": "github.com", "GH_PROMPT_DISABLED": "1"}

    def run(*arguments, timeout):
        return subprocess.run([gh, *arguments], stdin=subprocess.DEVNULL, capture_output=True, text=True,
                              encoding="utf-8", errors="replace", timeout=timeout, env=env, check=False)  # fmt: skip

    try:
        if run("auth", "status", "--hostname", "github.com", timeout=10).returncode:
            return {"submitted": False, "reason": "gh is not signed in to github.com. Run gh auth login"}
    except (OSError, subprocess.SubprocessError) as exc:
        return {"submitted": False, "reason": f"gh auth status failed ({type(exc).__name__})"}
    create = ("issue", "create", "--repo", repo, "--title", title, "--body-file", str(draft))
    dropped = []
    try:
        done = run(*create, *(x for label in labels for x in ("--label", label)), timeout=60)
        # Only an error about labels proves that no issue was made. A second try after another one could duplicate it.
        if done.returncode and labels and "label" in done.stderr.lower():
            dropped, done = labels, run(*create, timeout=60)
    except subprocess.TimeoutExpired:
        return {"submitted": False, "reason": f"gh did not answer in time. Look at https://github.com/{repo}/issues "
                                              "before you try again, the issue may exist"}  # fmt: skip
    except (OSError, subprocess.SubprocessError) as exc:
        return {"submitted": False, "reason": f"gh issue create failed ({type(exc).__name__})"}
    if done.returncode:
        problem = sanitize_text(done.stderr.strip()[-400:]) or f"exit code {done.returncode}"
        return {"submitted": False, "reason": f"gh issue create failed: {problem}"}
    url = re.search(r"https://\S+/issues/\d+", done.stdout)
    return {"submitted": True, "issueUrl": url.group(0) if url else None, **({"labelsDropped": dropped} if dropped else {})}


def draft_report(
    project: Path | None = None,
    *,
    title: str,
    summary: str,
    kind: str = "bug",
    repro: str | None = None,
    include_design: bool = False,
    include_board: bool = False,
    labels: list[str] | None = None,
    repo: str | None = None,
    submit: bool = False,
    output: Path | None = None,
) -> dict:
    """Write the draft and return it with a pre-filled GitHub link. Only submit=True sends it, through gh."""
    if kind not in KINDS:
        raise ValueError(f"Invalid kind {kind!r}. Use {', '.join(KINDS)}")
    title = " ".join(str(title or "").split())
    if not title or len(title) > MAX_TITLE:
        raise ValueError(f"The title needs 1 to {MAX_TITLE} characters")
    if not str(summary or "").strip():
        raise ValueError("The summary is empty")
    repo = repo or DEFAULT_REPO
    if not re.fullmatch(r"[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+", repo):
        raise ValueError(f"Invalid repo {repo!r}. Use OWNER/REPO")

    given = Path(project).expanduser() if project else None
    folder = given if given and given.is_dir() else None
    scrub = _Scrubber(given)
    clean_title = scrub.text(title)
    clean_labels = []
    for label in labels or []:
        for name in str(label).split(","):  # gh and the link both separate labels with commas
            name = scrub.text(name.strip())
            if name and name not in clean_labels:
                clean_labels.append(name)
    body = _body(folder, scrub, kind, str(summary), repro, include_design, include_board)

    draft = Path(output).expanduser() if output else (folder or environment.cache()) / DRAFT
    draft = draft.resolve()
    _write(draft, body)
    result = {
        "ok": True,
        "submitted": False,
        "repo": repo,
        "kind": kind,
        "title": clean_title,
        "labels": clean_labels,
        "draftPath": str(draft),
        "githubUrl": _issue_url(repo, clean_title, body, clean_labels),
        "body": body,
        "redactions": scrub.count,
    }
    if given and not folder:
        result["warning"] = f"No such project folder: {given}. The report has no project diagnostics"
    if not submit:
        result["nextAction"] = (
            "Review this sanitized draft with the user. Only re-run with --submit (submit=true) after explicit "
            "user approval, or open githubUrl in a browser."
        )
        return result
    result.update(_submit(repo, clean_title, clean_labels, draft))
    result["nextAction"] = (
        "Give the user issueUrl." if result["submitted"] else
        "The issue was not created. Give the user the reason and githubUrl, which opens the pre-filled issue in a browser."
    )  # fmt: skip
    return result
