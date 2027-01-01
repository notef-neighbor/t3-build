"""Build in a staging directory, publish only a complete revision."""

from __future__ import annotations

import base64
import hashlib
import html
import json
import re
import runpy
import shutil
import tempfile
import uuid
from datetime import datetime, timezone

UTC = timezone.utc
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

from . import __version__
from .live import Live, locked, patient, swap
from .printers import updated

ROOT = Path(__file__).resolve().parents[2]
NOTE = "note.txt"  # beside files/ of a version, so that verify still finds the exact kit
UNBUILT = "live"  # the version of a project without a build, and how its revisions begin


def dumps(data, pretty=False):
    return json.dumps(
        data,
        ensure_ascii=False,
        allow_nan=False,
        indent=2 if pretty else None,
        separators=None if pretty else (",", ":"),
    )


def write_json(path, data):
    path.write_text(dumps(data, True) + "\n", encoding="utf-8")


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def versions(project):
    return sorted(
        (
            v
            for v in (project / "versions").glob("v*")
            if re.fullmatch(r"v\d{3,}", v.name) and (v / "files/report.json").is_file()
        ),
        key=lambda v: int(v.name[1:]),
    )


def summary(project):
    return [
        dict(
            version=v.name,
            **{k: r[k] for k in ("title", "revision", "sourceHash", "time", "settings")},
            **({"note": (v / NOTE).read_text("utf-8").strip()} if (v / NOTE).is_file() else {}),
        )
        for v in versions(project)
        for r in [read_json(v / "files/report.json")]
    ]


def source_files(project):
    src = project / "design.py"
    if not src.is_file() or src.is_symlink():
        raise ValueError(f"Expected a regular design.py in {project}")
    yield src
    inputs = project / "inputs"
    if inputs.is_symlink():
        raise ValueError("inputs/ cannot be a symlink")
    if inputs.is_dir():
        for item in sorted(inputs.rglob("*")):
            if item.is_symlink():
                raise ValueError(f"Remove symlinks from inputs/: {item.name}")
            if item.is_file() and not any(
                name.startswith(".") for name in item.relative_to(inputs).parts
            ):
                yield item


_NON_CAD_INPUTS = frozenset({"circuit.cir", "firmware.c", "firmware.rs"})


def _revision_files(project):
    """Files that affect CAD geometry/parameters before the first build (excludes SPICE/firmware drafts)."""
    drafts = {project / "inputs" / name for name in _NON_CAD_INPUTS}
    files = [path for path in source_files(project) if path not in drafts]
    settings = project / "settings.json"
    if settings.is_file():
        files.append(settings)
    return files


def fingerprint(project, files=None):
    h = hashlib.sha256()
    for path in (source_files(project) if files is None else files):
        h.update(path.relative_to(project).as_posix().encode() + b"\0")
        h.update(hashlib.sha256(path.read_bytes()).digest())
    return h.hexdigest()


_live_revisions = {}  # project -> (stamps of its CAD sources, revision)
_LARGE_REVISION_BYTES = 256 * 1024  # small CAD sources hash in ~30 us, avoiding coarse mtime races


def revision(project: Path) -> str:
    """What the page and the physics engine show: the newest version, or before the first build the state of the CAD sources."""
    built = versions(project)
    if built:
        return built[-1].name
    try:
        files = _revision_files(project)
        stats = [(f, f.stat()) for f in files]
        if sum(s.st_size for _, s in stats) <= _LARGE_REVISION_BYTES:
            return f"{UNBUILT}-{fingerprint(project, files)[:12]}"
        stamps = [(str(f), s.st_mtime_ns, s.st_size, s.st_ino) for f, s in stats]
        known_stamps, found = _live_revisions.get(project, (None, None))
        if stamps != known_stamps:
            found = f"{UNBUILT}-{fingerprint(project, files)[:12]}"
            _live_revisions[project] = stamps, found
        return found
    except (OSError, ValueError):
        return UNBUILT  # design.py is missing, for a moment while an editor replaces it or for good


def unbuilt_source_edits(project) -> bool:
    """Whether design.py, inputs/ or a parameter or sketch in settings.json changed after the newest version was built.

    Physics, exports and the page then still show the older shape. A project without a version always
    shows its source, and one without a readable design.py has nothing to build.
    """
    project = Path(project)
    built = versions(project)
    if not built:
        return False
    path = built[-1] / "files/report.json"
    report = read_json(path)
    try:
        if "sourceHash" not in report:  # versions of older releases
            return any(f.stat().st_mtime > path.stat().st_mtime for f in source_files(project))
        if fingerprint(project) != report["sourceHash"]:
            return True
        meta = (report.get("robot") or report).get("partMeta", {})
        for pm in meta.values():
            if pm.get("locked") and pm.get("sourcePath") and pm.get("sourceSha256"):
                src = Path(pm["sourcePath"])
                if not src.is_absolute():
                    src = (project / src).resolve()
                if not src.is_file() or hashlib.sha256(src.read_bytes()).hexdigest() != pm["sourceSha256"]:
                    return True
        # Colors and the printer do not change what physics and exports use.
        saved, built = saved_settings(project), report.get("settings", {})
        return bool(saved) and any(saved.get(key) != built.get(key) for key in ("params", "sketches"))
    except (OSError, ValueError):
        return False


def copy_source(project, folder):
    for path in source_files(project):
        dest = folder / path.relative_to(project)
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, dest)


def saved_settings(project):
    path = project / "settings.json"
    return read_json(path) if path.exists() else {}


def merge(settings, patch):
    if any(
        k
        not in (
            "params",
            "bed",
            "sketches",
            "colors",
            "colorLimit",
            "printIds",
            "printer",
            "nozzle",
            "reserve",
            "margin",
            "sliceOverrides",
            "embedSettings",
            "keepouts",
            "assembled",
            "singleColor",
        )
        for k in patch
    ):
        raise ValueError("Unknown change request field")
    if not isinstance(patch.get("params", {}), dict) or not isinstance(patch.get("sketches", []), list):
        raise TypeError("Invalid parameter or sketch data")
    params = patch.get("params", {})
    merged = {**updated(settings, patch), "params": {**settings.get("params", {}), **params}}
    if "pinned" in settings:
        merged["pinned"] = sorted({*settings["pinned"], *params})
    return merged


def page(report, work, project=None):
    from .t3_preview import render_html

    # `verify` reads the report from here.
    raw = dumps({"report": report}).replace("<", r"\u003c")
    zip_b64 = base64.b64encode((work / "kit.zip").read_bytes()).decode("ascii")
    extra_scripts = (
        f'<script id="project" type="application/json">{raw}</script>\n'
        f'<script id="archive" type="application/octet-stream">{zip_b64}</script>\n'
    )
    rendered, _ = render_html(
        project or work,
        full_viewport=True,
        version_dir=work,
        version_name=report["version"],
        extra_scripts=extra_scripts,
    )
    (work / "index.html").write_text(rendered, encoding="utf-8")


def known(d, asked):
    unknown = sorted(set(asked) - d.params.keys())
    if unknown:
        raise ValueError(f"Unknown parameter(s): {', '.join(unknown)}. This design has {list(d.params)}")


def check_poses(robot, t):
    """Parts that share space in a pose of d.pose, for the report, with a sentence for each pair.

    A warning and no error: a pose is a target for a controller, and the parts can still be printed.
    """
    from .robot import pose_overlaps

    names = list(robot.poses)
    try:
        overlaps = pose_overlaps(robot)
    except (ImportError, ValueError) as exc:  # without the solver nobody can tell where a pose puts the parts
        return dict(checked=0, names=names, overlaps=[]), [
            t(f"未能检查姿势中的干涉：{exc}", f"The poses could not be checked for interference: {exc}",
              f"ポーズの干渉を確認できませんでした: {exc}")
        ]
    return dict(checked=len(names), names=names, overlaps=overlaps), [
        t(f"姿势“{o['pose']}”中 {o['a']} 与 {o['b']} 重叠 {o['volumeMm3']:.10g} mm³，请调整 d.pose 或零件形状",
          f"Pose \"{o['pose']}\": {o['a']} and {o['b']} overlap by {o['volumeMm3']:.10g} mm³. "
          "Change d.pose(...) or the parts",
          f"ポーズ「{o['pose']}」で {o['a']} と {o['b']} が {o['volumeMm3']:.10g} mm³ 重なっています。"
          "d.pose(...) か部品の形を直してください")
        for o in overlaps
    ]


def _motion_keepout_poses(motions: dict, samples: int, prefix: str = "") -> list[tuple[str, dict]]:
    """Sample 4×4 transforms for moving parts along a drive or scenario."""
    import numpy as np

    from .geometry import at

    times = {round(t, 14) for t in np.linspace(0, 1, max(1, samples))}
    for m in motions.values():
        times.update(round(f[0], 14) for f in m.get("frames", []))
    out = []
    for t in sorted(times):
        label = f"{prefix}{t:.1%} stroke" if t or prefix else "rest"
        mats = {k: at(m, t) for k, m in motions.items() if t and m}
        out.append((label, mats))
    return out


def _robot_keepout_poses(robot) -> list[tuple[str, dict]]:
    """Compute per-part 3×4 CAD-assembly-frame transforms for every named robot pose."""
    import mujoco
    import numpy as np

    compiled = robot.compile()
    model = compiled.load()
    data0, data, frames = mujoco.MjData(model), mujoco.MjData(model), compiled.frames(model)
    mujoco.mj_forward(model, data0)
    rest = {
        key: (data0.xmat[bid].reshape(3, 3).copy(), data0.xpos[bid] * 1000.0, np.asarray(origin, float))
        for key, (bid, origin) in frames.items()
    }
    out = [("rest", {})]
    for pose in robot.poses:
        compiled.place(model, data, pose)
        mats = {}
        for key, (bid, _) in frames.items():
            r0, p0, origin = rest[key]
            turn = data.xmat[bid].reshape(3, 3) @ r0.T
            shift = (data.xpos[bid] * 1000.0 - p0) + origin - turn @ origin
            mats[key] = np.column_stack((turn, shift))
        out.append((f"pose:{pose}", mats))
    return out


def _keepout_message(kc: dict) -> str:
    extra = f", vignetting {kc['vignettingPct']:g}%" if "vignettingPct" in kc else ""
    clr = (
        f", min clearance {kc['minClearanceMm']:g} mm < {kc['clearanceMinMm']:g} mm"
        if kc["minClearanceMm"] is not None and kc["clearanceMinMm"] > 0
        else ""
    )
    where = f" at {kc['worstPose']}" if kc.get("worstPose") else ""
    return f"Keepout violation ({kc['id']}{where}): overlap {kc['overlapMm3']:g} mm³{extra}{clr}"


def render(source, work, version, settings, parent, asked=(), *, prev_report=None):
    import numpy as np

    from . import trace
    from . import scene as published
    from .design import Design
    from .exports import documentation, manufacturing
    from .geometry import Interference, evaluate_keepouts, inspect_motion, lay_out, prepare, spin_model
    from .recorder import Recorder
    from .scene import is_manufactured, is_physical

    live = Live(source)
    recorder = None
    if live.active:
        trace.install()
        recorder = Recorder(live, settings.get("colors"))

    def sweep(scene=None):
        try:
            return inspect_motion(d, scene)
        except Interference as exc:
            # The command line puts the name of an error in front of its text, and this text begins with that name.
            text = str(exc) if d.driver or scene else str(exc).replace(" at 0.0% stroke", "")
            raise ValueError(text) from exc

    files = work / "files"
    files.mkdir()
    snapshot = files / "source"
    copy_source(source, snapshot)
    key = fingerprint(snapshot)
    d = Design(snapshot, settings, recorder, source_root=source)
    try:
        make = runpy.run_path(str(snapshot / "design.py")).get("build")
        if not callable(make):
            raise ValueError("design.py needs a function build(d)")
        make(d)
        known(d, asked)
        d.finish()
    finally:
        if recorder:
            recorder.finish(complete=hasattr(d, "machine"))
    write_json(snapshot / "settings.json", d.settings)
    prepare(d)
    robot = None
    if d.has_robot_graph():
        from .robot import robot_graph

        parts = [{**p.info, **vars(p), "mesh": p.mesh} for p in d.parts.values()]
        robot = robot_graph({"parts": parts, "robot": d.assembly().robot, "gravity": d.gravity}, friction=0)
        robot.check()
    check = sweep()
    keepout_poses, keepout_scope = None, "rest"
    if d.driver or d.scenes:
        keepout_poses = _motion_keepout_poses(
            {k: p.motion for k, p in d.parts.items() if p.motion},
            d.samples if d.driver else 1,
        )
        for sc in d.scenes:
            keepout_poses.extend(_motion_keepout_poses(sc.motions, sc.samples, prefix=f"{sc.driver['label']} "))
        keepout_scope = "motion"
    elif robot and robot.poses:
        try:
            keepout_poses = _robot_keepout_poses(robot)
            keepout_scope = "poses"
        except (ImportError, ValueError):
            keepout_poses, keepout_scope = None, "rest"
    keepout_checks = evaluate_keepouts(d.parts, poses=keepout_poses, scope=keepout_scope)
    keepout_warnings = []
    for kc in keepout_checks:
        if not kc["ok"]:
            msg = _keepout_message(kc)
            if kc.get("severity", "error") == "error":
                raise ValueError(msg)
            keepout_warnings.append(msg)
    scenes = []
    for scene in d.scenes:
        try:
            result = sweep(scene)
        except ValueError as exc:
            raise ValueError(f"{scene.driver['label']}: {exc}") from exc
        scenes.append({"driver": scene.driver, "motions": scene.motions, "interference": result})
    if d.spin_settings:
        d.driver["spin"] = spin_model(d)
    beds = lay_out(d)
    d.warnings += d.density_warnings() + keepout_warnings
    if prev_report:
        prev_meta = (prev_report.get("robot") or prev_report).get("partMeta", {})
        prev_ver = prev_report.get("version", "previous version")
        for p in d.parts.values():
            pm_prev = prev_meta.get(p.id, {})
            if p.locked and pm_prev.get("locked") and pm_prev.get("sourceSha256") and p.source_sha256 != pm_prev["sourceSha256"]:
                d.warnings.append(
                    f"{p.id}: locked reference changed since {prev_ver} "
                    f"({pm_prev['sourceSha256'][:12]} → {p.source_sha256[:12]}): {p.source_path}. "
                    "Pass sha256= in d.ref_part() to hard-pin it."
                )
    if robot and robot.poses:
        check["poses"], warnings = check_poses(robot, d.t)
        d.warnings += warnings
    manufacturing(files, d, beds)
    published.save(files, [p.body for p in d.parts.values()])
    studies = []
    if d.studies:
        from .stress import solve

        for i, case in enumerate(d.studies, 1):
            p = d.parts[case["id"]]
            if not p.info["cad"]:
                raise ValueError(f"{p.id}: a strength study needs a CAD solid, and this part is a mesh")
            with tempfile.TemporaryDirectory() as study_dir:  # the kit has no file of a bought or reference part
                step_path = Path(study_dir) / "part.step"
                p.shape.exportStep(str(step_path))
                outcome, data = solve(step_path, {"material": p.material, **case}, p.info["volume"],
                                      others={key: other.mesh for key, other in d.parts.items()})
            studies.append(outcome)
            np.savez_compressed(files / f"study-{i:02d}.npz", **data)
    # Post-build zero-byte tamper guard on locked external references
    for p in d.parts.values():
        if p.locked and p.source_path and p.source_sha256:
            resolved, _ = d._resolve_ref_path(p.source_path)
            if hashlib.sha256(resolved.read_bytes()).hexdigest() != p.source_sha256:
                raise ValueError(f"{p.id}: locked reference modified during build: {p.source_path}")
    boxes = np.array([p.mesh.bounds for p in d.parts.values() if is_physical(p)])
    bounds = np.stack((boxes[:, 0].min(axis=0), boxes[:, 1].max(axis=0)))
    promo_path = snapshot / "inputs" / "promoted" / "promotion.json"
    promotion = read_json(promo_path) if promo_path.is_file() else None
    report = {
        "schema": published.SCHEMA,
        "engineVersion": __version__,
        "machine": d.machine,
        "printHints": d.print_hints,
        "printWarnings": d.warnings,
        "version": version,
        "revision": uuid.uuid4().hex[:16],
        "sourceHash": key,
        "parent": parent,
        "time": datetime.now(UTC).isoformat(timespec="seconds"),
        "lang": d.language,
        "title": d.title,
        "summary": d.summary,
        "bed": d.bed,
        "beds": beds,
        "gap": d.gap,
        "settings": d.settings,
        "params": d.params,
        "steps": d.steps,
        "notes": d.notes,
        "supplies": d.supplies,
        "checks": d.checks,
        "studies": studies,
        "interference": check,
        "view": d.view,
        "bounds": bounds.tolist(),
        "size": (bounds[1] - bounds[0]).tolist(),
        "driver": d.driver,
        "scenes": scenes,
        "tolerance": d.tolerance,
        "angle": d.angle,
        "parts": [p.info for p in d.parts.values()],
        **({"keepoutChecks": keepout_checks} if keepout_checks else {}),
        **({"promotion": promotion} if promotion else {}),
        **d.declared(),
    }
    documentation(files, d, report)
    report["files"] = {
        f.relative_to(files).as_posix(): {
            "bytes": f.stat().st_size,
            "sha256": hashlib.sha256(f.read_bytes()).hexdigest(),
        }
        for f in sorted(files.rglob("*"))
        if f.is_file()
    }
    write_json(files / "report.json", report)
    with ZipFile(work / "kit.zip", "w", ZIP_DEFLATED) as archive:
        for path in sorted(files.rglob("*")):
            if path.is_file():
                archive.write(path, path.relative_to(files).as_posix())
    page(report, work, project=source)
    return report


def build(project, patch=None, *, base=None, restore=None, reset=False):
    project = project.resolve()
    if not (project / "design.py").is_file():
        raise ValueError("Create a project with init first")
    versions_dir = project / "versions"
    versions_dir.mkdir(exist_ok=True)
    with locked(versions_dir / ".building", 0, "Another build is running"):
        # Left behind by a build that was killed. Nothing in there was published.
        for stale in versions_dir.glob(".stage-*"):
            shutil.rmtree(stale, ignore_errors=True)
        old = versions(project)
        last = read_json(old[-1] / "files/report.json") if old else {}
        # A kit contains one revision next to source/, without the working history.
        if not old and base and project.name == "source" and (project.parent / "report.json").is_file():
            last = read_json(project.parent / "report.json")
        parent = last.get("revision")
        # A newly chosen directory must not silently swallow unrelated files.
        for alias in ("index.html", "kit.zip"):
            file = project / alias
            if file.is_symlink() or (file.exists() and (not old or not file.is_file())):
                raise ValueError(f"Unmanaged project output: {alias}. Use a new project directory.")
        if base is not None and (
            base != parent
            or fingerprint(project) != last.get("sourceHash")
            or saved_settings(project) != last.get("settings")
        ):
            zh = last.get("lang") == "zh"
            raise ValueError(
                "工程在打开这个页面之后又有改动。请先在画布上发布新版本，再刷新页面。"
                if zh
                else "The project changed after this page was opened. Publish a new version, then reload"
            )
        version = f"v{int(last['version'][1:]) + 1 if last else 1:03d}"
        settings = {} if reset else saved_settings(project)
        if restore is not None:
            prior = next((v for v in old if v.name == restore), None)
            if prior is None:
                raise ValueError("Unknown version")
            prior = read_json(prior / "files/report.json")
            if prior["sourceHash"] != fingerprint(project):
                raise ValueError(
                    "The source code changed since then. Use restore --to to copy that version to a new folder"
                )
            settings = prior["settings"]
        before = fingerprint(project)
        before_settings = saved_settings(project)
        with tempfile.TemporaryDirectory(prefix=".stage-", dir=versions_dir) as tmp:
            tmp = Path(tmp)
            staging = tmp / "staging"
            staging.mkdir()
            patch = patch or {}
            report = render(
                project, staging, version, merge(settings, patch), parent, patch.get("params", ()), prev_report=last or None
            )
            if (
                before != fingerprint(project)
                or before != report["sourceHash"]
                or before_settings != saved_settings(project)
            ):
                raise ValueError("Source changed during build. Run again.")
            for alias in ("index.html", "kit.zip"):
                shutil.copyfile(staging / alias, tmp / alias)
            write_json(tmp / "settings.json", report["settings"])
            patient(lambda: staging.rename(versions_dir / version))
            for name in ("settings.json", "kit.zip", "index.html"):
                swap(tmp / name, project / name)
        return report


def verify(project, version=None, process=None):
    """Checksums, package consistency, locked refs, independent keepout re-check, optional DFM profile audit."""
    import numpy as np
    import trimesh

    from .geometry import evaluate_keepouts
    from .imports import read_shapes
    from .scene import GEOMETRY, Scene, _stated, exports_stl, is_physical, is_printable, read

    old = versions(project)
    v = next((p for p in reversed(old) if version in (None, p.name)), None)
    if not v:
        raise ValueError("No such version")
    folder = v / "files"
    report = read_json(folder / "report.json")
    parts = [p for p in report["parts"] if is_physical(p)]

    def need(ok, msg):
        if not ok:
            raise ValueError("Verification failed: " + msg)

    data_html = (v / "index.html").read_bytes()
    archive = (v / "kit.zip").read_bytes()
    embedded = re.search(
        b'<script id="archive" type="application/octet-stream">([^<]+)</script>', data_html
    )
    need(embedded and base64.b64decode(embedded.group(1), validate=True) == archive, "embedded kit")
    payload = re.search(b'<script id="project" type="application/json">([^<]+)</script>', data_html)
    need(payload and json.loads(payload.group(1))["report"] == report, "embedded model revision")
    if v == old[-1]:
        need((project / "index.html").read_bytes() == data_html, "stale project viewer")
        if (project / "kit.zip").exists() or report.get("engineVersion"):
            need((project / "kit.zip").read_bytes() == archive, "stale project kit")
    need(fingerprint(folder / "source") == report["sourceHash"], "source fingerprint")
    if (folder / GEOMETRY).is_file():  # not in versions of older releases
        need(set(read(folder)) == {p["id"] for p in report["parts"]}, "scene geometry")
    with ZipFile(v / "kit.zip") as z:
        need(len(set(z.namelist())) == len(z.namelist()), "duplicate archive entries")
        need(set(z.namelist()) == set(report["files"]) | {"report.json"}, "archive entries")
        for name in z.namelist():
            path = (folder / name).resolve()
            need(path.is_relative_to(folder.resolve()), name)
            data = path.read_bytes()
            need(z.read(name) == data, name + " archive mismatch")
            if name != "report.json":
                need(hashlib.sha256(data).hexdigest() == report["files"][name]["sha256"], name)
    for p in parts:
        path = folder / "parts" / p["id"]
        if p["cad"] and p["process"] != "buy":
            (body,) = read_shapes(str(path) + ".step")
            need(
                body.isValid() and np.isclose(body.Volume(), p["volume"], rtol=2e-5, atol=0.001),
                p["id"] + " STEP",
            )
        if exports_stl(p):
            m = trimesh.load_mesh(str(path) + ".stl")
            need(
                m.is_volume
                and np.allclose(m.extents, p["stock"], atol=0.002)
                and np.isclose(m.volume, p["volume"], rtol=0.0201),
                p["id"] + " STL",
            )
        if p["process"] == "cut":
            import ezdxf

            doc = ezdxf.readfile(str(path) + ".dxf")
            from defusedxml import ElementTree as xml

            w, h, t = p["stock"]
            entities = list(doc.modelspace())
            need(doc.units == 4 and entities and all(e.closed for e in entities), p["id"] + " DXF")
            root = xml.parse(str(path) + ".svg").getroot()
            poly = root.findall("{*}polygon")
            need(
                len(poly) == len(entities)
                and all(
                    root.get(k, "").endswith("mm") and abs(float(root.get(k)[:-2]) - v) < 0.001
                    for k, v in [("width", w), ("height", h)]
                ),
                p["id"] + " SVG scale",
            )
            area = 0
            for idx, (el, ring) in enumerate(zip(entities, poly)):
                xy = np.array(el.get_points("xy"))
                svg = np.array([[float(c) for c in s.split(",")] for s in ring.get("points").split()])
                svg[:, 1] = h - svg[:, 1]
                need(np.allclose(xy, svg, atol=2e-5), p["id"] + " SVG/DXF paths")
                x, y = xy.T
                area += (1 if idx == 0 else -1) * abs(float(x @ np.roll(y, -1) - y @ np.roll(x, -1))) / 2
            need(np.isclose(area * t, p["volume"], rtol=0.0201), p["id"] + " cut area")
            pdf = path.with_suffix(".pdf").read_bytes()
            need(pdf.startswith(b"%PDF-") and pdf.rstrip().endswith(b"%%EOF"), p["id"] + " PDF")
    if all(p["cad"] for p in parts):
        bodies = read_shapes(folder / "assembly.step")
        need(len(bodies) == len(parts) and all(b.isValid() for b in bodies), "STEP solids")
        need(
            np.allclose(
                sorted(b.Volume() for b in bodies),
                sorted(p["volume"] for p in parts),
                atol=0.001,
                rtol=2e-5,
            ),
            "STEP volumes",
        )
    for i in range(1, report["beds"] + 1):
        models = read_shapes(folder / f"plate-{i:02d}.3mf")
        expected = [p for p in parts if p.get("bed") == i]
        need(len(models) == len(expected) and all(m.is_volume for m in models), "3MF bodies")
        need(
            np.allclose(
                sorted(m.volume for m in models), sorted(p["volume"] for p in expected), rtol=0.0201
            ),
            "3MF volumes",
        )
        from defusedxml import ElementTree as xml

        with ZipFile(folder / f"plate-{i:02d}.3mf") as z:
            root = xml.fromstring(z.read("3D/3dmodel.model"), forbid_dtd=True)
            if "embedSettings" in report["settings"]:
                from .plate_config import verify_hints

                verify_hints(
                    z,
                    root,
                    expected,
                    report["settings"]["nozzle"],
                    report["settings"]["embedSettings"],
                    need,
                )
        objects = root.findall(".//{*}object")
        bases = root.findall(".//{*}base")
        colors = [base.attrib["displaycolor"] for base in bases]
        need([o.attrib["name"] for o in objects] == [p["id"] for p in expected], "3MF names")
        need(
            [colors[int(o.attrib["pindex"])] for o in objects]
            == [p.get("plateColor", p["color"]).upper() + "FF" for p in expected],
            "3MF colors",
        )
        limit = report["settings"].get("colorLimit", 0)
        need(not limit or len(set(colors)) <= limit, "3MF color limit")
        need(len({p["material"] for p in expected}) == 1, "3MF mixed materials")
        gap = report.get("gap", 0)
        machine = report.get("machine", {})
        lower = np.array(machine.get("origin", [0, 0]))
        edge = machine.get("margin", gap) + machine.get("reserve", 0)
        clearance = max(gap, machine.get("margin", gap)) + machine.get("reserve", 0)
        spacing = gap + 2 * machine.get("reserve", 0)
        for j, m in enumerate(models):
            xyz = m.bounds - np.r_[lower, 0]
            for x1, y1, x2, y2 in machine.get("exclude", []):
                need(
                    xyz[1, 0] <= x1 - clearance + 0.001
                    or xyz[0, 0] >= x2 + clearance - 0.001
                    or xyz[1, 1] <= y1 - clearance + 0.001
                    or xyz[0, 1] >= y2 + clearance - 0.001,
                    "3MF exclusion area",
                )
            need(
                abs(m.bounds[0, 2]) < 0.001
                and (xyz[0, :2] >= edge - 0.001).all()
                and (xyz[1] <= np.array(report["bed"]) - [edge, edge, 0] + 0.001).all(),
                "3MF bed bounds",
            )
            if report["settings"].get("assembled") and len(models) > 1:
                need(
                    all(p["placement"] == expected[0]["placement"] for p in expected),
                    "3MF common transform",
                )
                continue
            for other in models[:j]:
                overlap = np.minimum(m.bounds[1, :2], other.bounds[1, :2]) - np.maximum(
                    m.bounds[0, :2], other.bounds[0, :2]
                )
                need(min(overlap) <= -spacing + 0.001, "3MF plate spacing")
    ids = report["settings"].get("printIds")
    need(
        {p["id"] for p in parts if p.get("bed")}
        == {p["id"] for p in parts if is_printable(p) and (ids is None or p["id"] in ids)},
        "3MF selection",
    )
    scene = trimesh.load_scene(folder / "model.glb")
    need(
        len(scene.geometry) == len(parts)
        and np.allclose(scene.extents * 1000, np.array(report["size"])[[0, 2, 1]], atol=0.005),
        "GLB units",
    )
    meta = _stated(report)
    # Strict zero-byte immutability check on locked external references
    locked_count = 0
    for p in report["parts"]:
        pm = meta.get(p["id"], {})
        if not pm.get("locked"):
            continue
        locked_count += 1
        src_str = pm.get("sourcePath")
        need(bool(src_str), f"{p['id']} locked reference missing sourcePath")
        src_path = Path(src_str)
        if not src_path.is_absolute():
            src_path = (Path(project).resolve() / src_path).resolve()
        need(src_path.is_file(), f"{p['id']} locked reference missing: {src_str}")
        raw = src_path.read_bytes()
        if pm.get("sourceBytes") is not None:
            need(len(raw) == pm["sourceBytes"], f"{p['id']} locked reference modified (size mismatch): {src_str}")
        need(
            hashlib.sha256(raw).hexdigest() == pm.get("sourceSha256"),
            f"{p['id']} locked reference modified (SHA-256 mismatch): {src_str}",
        )
    # Independent keepout re-evaluation directly from scene.npz (zero design.py exec; catches spoofed report.json)
    keepout_count = 0
    keepout_warnings = []
    if (folder / GEOMETRY).is_file() and any(meta.get(p["id"], {}).get("keepout") for p in report["parts"]):
        loaded_scene = Scene.read(folder)
        ko_poses, ko_scope = None, "rest"
        motions = {r.a.body: r.motion for r in loaded_scene.relations if r.motion}
        if motions or report.get("scenes"):
            ko_poses = _motion_keepout_poses(
                motions,
                int((report.get("interference") or {}).get("samples") or 9) if motions else 1,
            )
            for sc in report.get("scenes") or ():
                sc_samples = int((sc.get("interference") or {}).get("samples") or 17)
                ko_poses.extend(_motion_keepout_poses(sc.get("motions") or {}, sc_samples, prefix=f"{sc['driver']['label']} "))
            ko_scope = "motion"
        elif loaded_scene.robot and loaded_scene.states:
            try:
                from .robot import robot_graph
                from .scene import load as load_scene_dict

                rob = robot_graph(load_scene_dict(project, version_dir=v, physics=False), friction=0)
                if rob.poses:
                    ko_poses = _robot_keepout_poses(rob)
                    ko_scope = "poses"
            except (ImportError, ValueError):
                ko_poses, ko_scope = None, "rest"
        chord_slack = float(report.get("tolerance", 0.055))
        rechecked = evaluate_keepouts(
            loaded_scene.bodies,
            poses=ko_poses,
            scope=ko_scope,
            clearance_slack=chord_slack,
        )
        keepout_count = len(rechecked)
        for kc in rechecked:
            if not kc["ok"]:
                if kc.get("severity", "error") == "error":
                    need(False, _keepout_message(kc))
                else:
                    keepout_warnings.append(_keepout_message(kc))
    out = {
        "verified": v.name,
        "parts": len(parts),
        "files": len(report["files"]) + 1,
        "beds": report["beds"],
    }
    if locked_count:
        out["lockedRefs"] = locked_count
    if keepout_count:
        out["keepouts"] = keepout_count
    if keepout_warnings:
        out["keepoutWarnings"] = keepout_warnings
    promo = report.get("promotion")
    if promo and (folder / GEOMETRY).is_file():
        proto_path = Path(project).resolve() / promo.get("sourceStl", "")
        pid = promo.get("promotedPart")
        if proto_path.is_file() and pid:
            from .sculta_bridge import compare_promotion_fidelity

            scene_meshes = read(folder)
            if pid in scene_meshes:
                proto_mesh = trimesh.load_mesh(str(proto_path), force="mesh")
                out["promotionFidelity"] = compare_promotion_fidelity(proto_mesh, scene_meshes[pid])
    if process is not None:
        from . import dfm

        dfm_result = dfm.audit_version(folder, report, process)
        out["dfm"] = dfm_result
        out["orderManifest"] = dfm_result["orderManifest"]
        out["ok"] = dfm_result["status"] != "fail"
    return out
