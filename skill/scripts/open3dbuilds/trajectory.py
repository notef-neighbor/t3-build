"""Motion that another solver computed, checked and stored for the replay in Studio."""

from __future__ import annotations

import json
import math
import re
from pathlib import Path

FORMAT = "t3build-trajectory-v1"
OUTPUT = "external_trajectory.json"
MAX_BYTES = 25 * 1024 * 1024
MAX_FRAMES = 2000
PLAYBACK_FRAMES = 600  # 10 s at 60 Hz. Studio interpolates between frames
MM_PER_UNIT = {"mm": 1., "m": 1000.}
MARKER_RADIUS_MM, MARKER_COLOR = 1., "#f59e0b"


def _number(value, name):
    try:
        number = math.nan if isinstance(value, (bool, str)) else float(value)
    except (TypeError, OverflowError):
        number = math.nan
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    return number


def _vector(value, count, name, scale=1.):
    if not isinstance(value, (list, tuple)) or len(value) != count:
        raise ValueError(f"{name} must be a list of {count} finite numbers")
    # Converted units need no more than a nanometre. + 0. turns -0.0 into 0.0.
    return [round(_number(_number(v, name) * scale, name), 6) + 0. for v in value]


def _quaternion(value, name):
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise ValueError(f"{name} must be a list of 4 finite numbers [w, x, y, z]")
    quat = [_number(v, name) for v in value]
    length = math.hypot(*quat)
    if not 1e-9 < length < math.inf:
        raise ValueError(f"{name} must not be zero")
    return [v / length + 0. for v in quat]


def _pose(value, name, scale):
    if not isinstance(value, dict) or ("origin" in value) == ("translation" in value):
        raise ValueError(f"{name} needs either origin or translation, and an optional quat [w, x, y, z]")
    key = "origin" if "origin" in value else "translation"
    return dict(origin=_vector(value[key], 3, f"{name}.{key}", scale),
                quat=_quaternion(value.get("quat", [1, 0, 0, 0]), f"{name}.quat"))


def _marker(value, name, scale):
    if isinstance(value, (list, tuple)):
        value = dict(pos=value)
    if not isinstance(value, dict) or "pos" not in value:
        raise ValueError(f"{name} must be [x, y, z] or an object with pos")
    # The stored form uses the short names r and c.
    radius = value.get("radius", value.get("r"))
    radius = MARKER_RADIUS_MM if radius is None else _number(_number(radius, f"{name}.radius") * scale, f"{name}.radius")
    color = value.get("color", value.get("c", MARKER_COLOR))
    if radius <= 0:
        raise ValueError(f"{name}.radius must be positive")
    if not isinstance(color, str) or not re.fullmatch(r"#[0-9a-fA-F]{6}", color):
        raise ValueError(f"{name}.color must look like #rrggbb")
    marker = dict(pos=_vector(value["pos"], 3, f"{name}.pos", scale), r=radius, c=color.lower())
    if value.get("id") is not None:
        marker["id"] = str(value["id"])
    return marker


def _frames(data, scale):
    frames = data.get("frames")
    if not isinstance(frames, list) or not frames:
        raise ValueError("frames must be a non-empty list")
    if len(frames) > MAX_FRAMES:
        raise ValueError(f"frames holds {len(frames)} entries, at most {MAX_FRAMES} are allowed")
    dt = _number(data.get("dt_s", 1 / 30), "dt_s")
    if dt <= 0:
        raise ValueError("dt_s must be positive")
    result, order = [], {}
    for i, frame in enumerate(frames):
        name = f"frames[{i}]"
        if not isinstance(frame, dict):
            raise ValueError(f"{name} must be an object")
        t = _number(frame.get("t", i * dt), f"{name}.t")
        if t < 0 or result and t <= result[-1]["t"]:
            raise ValueError(f"{name}.t must be non-negative and later than the frame before")
        parts = frame.get("parts") or {}
        if not isinstance(parts, dict):
            raise ValueError(f"{name}.parts must be an object of poses by part id")
        key = "markers" if frame.get("markers") is not None else "probes"
        markers = frame.get(key) or []
        if not isinstance(markers, list):
            raise ValueError(f"{name}.{key} must be a list")
        markers = [_marker(m, f"{name}.{key}[{k}]", scale) for k, m in enumerate(markers)]
        if all("id" in m for m in markers):
            # Studio pairs markers by their place in the list, while a solver may list them in any order.
            for m in markers:
                order.setdefault(m["id"], len(order))
            markers.sort(key=lambda m: order[m["id"]])
        result.append(dict(t=t, parts={pid: _pose(pose, f"{name}.parts.{pid}", scale) for pid, pose in parts.items()},
                           markers=markers))
    return result


def _describe(frames):
    return dict(durationS=round(frames[-1]["t"] - frames[0]["t"], 6), frameCount=len(frames),
                markerCount=max(len(f["markers"]) for f in frames),
                animatedParts=list(dict.fromkeys(pid for f in frames for pid in f["parts"])))


def _read(path, max_bytes=math.inf):
    size = path.stat().st_size
    if size > max_bytes:
        raise ValueError(f"{path.name} has {size / 2**20:.1f} MB, at most {MAX_BYTES >> 20} MB are allowed")

    def refuse(constant):
        raise ValueError(f"{constant} is not a finite number")

    try:
        data = json.loads(path.read_text(encoding="utf-8"), parse_constant=refuse)
    except RecursionError as exc:
        raise ValueError(f"{path.name} is nested too deeply") from exc
    except ValueError as exc:
        raise ValueError(f"{path.name} is not valid JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError(f"{path.name} must hold a JSON object with frames")
    return data


def _text(value, name):
    if value is not None and not isinstance(value, str):
        raise ValueError(f"{name} must be text")
    return (value or "").strip()


def import_trajectory(project: Path, file: Path, *, source: str | None = None, notes: str | None = None) -> dict:
    """Check the result of any other solver, store it in the project and refresh the page.

    Poses and markers are in assembly coordinates, like the model: an origin of [0, 0, 0] without
    rotation leaves a part where it was designed.
    """
    from . import scene
    from .physics import write_atomic
    from .pipeline import revision
    from .t3_preview import export_preview

    project, file = Path(project).resolve(), Path(file).expanduser()
    if not file.is_file():
        raise ValueError(f"No trajectory file at {file}")
    data = _read(file, MAX_BYTES)
    if data.get("format", FORMAT) != FORMAT:
        raise ValueError(f"Unknown trajectory format {data['format']!r}. Expected {FORMAT}")
    units = data.get("units", "mm")
    if not isinstance(units, str) or units not in MM_PER_UNIT:
        raise ValueError(f"units must be mm or m, not {units!r}")
    frames = _frames(data, MM_PER_UNIT[units])
    given = len(frames)
    if given > PLAYBACK_FRAMES:
        step = (given - 1) / (PLAYBACK_FRAMES - 1)
        frames = [frames[round(i * step)] for i in range(PLAYBACK_FRAMES)]
    stamp = revision(project)
    known = {part["id"] for part in scene.load(project, include_reference_from_source=False)["parts"]}
    head = dict(
        external=True, source=_text(source, "source") or _text(data.get("source"), "source") or "External solver",
        notes=_text(data.get("notes") if notes is None else notes, "notes"), units="mm", revision=stamp,
        **_describe(frames))
    if given > len(frames):
        head["sourceFrameCount"] = given
    payload = dict(format=FORMAT, **head, frames=frames)
    out = project / OUTPUT
    # Not indented: a line per number would make the file many times larger.
    write_atomic(out, json.dumps(payload, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")
    page = export_preview(project, output=project / "t3_preview.html")["html"]
    summary = dict(ok=True, **head, output=str(out), inlineHtml=page, show=[
        dict(tool="preview_open", via=f"t3build studio {project} --no-browser", keepOpen=True),
        dict(tool="html_render", file=page)])
    warnings = []
    unknown = [pid for pid in head["animatedParts"] if pid not in known]
    if unknown:
        warnings.append(f"The project has no part {', '.join(unknown)}, so nothing shows this motion. "
                        f"Its parts are: {', '.join(sorted(known))}.")
    if given > len(frames):
        warnings.append(f"Kept {len(frames)} of {given} frames for playback.")
    return dict(summary, warnings=warnings) if warnings else summary


def load_trajectory(project: Path) -> dict | None:
    """The stored trajectory, or None if there is none that a page can play."""
    try:
        data = _read(Path(project) / OUTPUT)
        if data.get("format") != FORMAT or data.get("units") != "mm":
            return None
        frames = _frames(data, 1.)
        texts = {key: _text(data.get(key), key) for key in ("source", "notes", "revision")}
        return {**data, **texts, "external": True, **_describe(frames), "frames": frames}
    except (OSError, ValueError):
        return None
