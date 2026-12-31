#!/usr/bin/env python3
"""The CAD engine. cli.py runs it inside the environment described in requirements.txt.

It executes design.py, so only run projects you trust.
"""

import importlib
import importlib.util
import json
import os
import shutil
import sys
import tempfile
import traceback
from pathlib import Path
from types import ModuleType

# Compiled files of the large CAD packages save about a second per run. Keep them out of the skill.
sys.pycache_prefix = str(Path(os.environ.get("OPEN3DBUILDS_CACHE") or Path.home() / ".cache" / "open3dbuilds") / "pycache")

from commands import of, parse  # noqa: E402


def numbers(pairs):
    values = {}
    for pair in pairs:
        key, separator, value = pair.partition("=")
        if not separator:
            raise ValueError(f"Use KEY=NUMBER, not {pair!r}")
        values[key.strip()] = float(value)
    return values


class Later(ModuleType):
    """Stands in for a package until something really uses it."""

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        sys.modules.pop(self.__name__, None)
        return getattr(importlib.import_module(self.__name__), name)


def without(row, *keys):
    return {k: v for k, v in row.items() if k not in keys}


def brief_trial(answer):
    """The path of every probe stays in try_physics.json. Printed, it would bury the result."""
    trial = answer.get("contactTrial")
    if not trial:
        return answer
    trials = [{**t, "probes": [without(p, "trajectoryMm") for p in t.get("probes", [])]} for t in trial.get("trials", [])]
    return {**answer, "contactTrial": {**trial, "trials": trials}}


def brief_section(answer):
    """The points of the outlines stay in the JSON file for the same reason."""
    parts = [
        {**without(p, "contours_2d_mm", "contours_3d_mm"), "contours": len(p["contours_2d_mm"])}
        for p in answer.get("parts", [])
    ]
    return {**answer, "parts": parts}


def plain(answer):
    """Without the Japanese sentences, which only a page reads. An agent has the English ones."""
    if isinstance(answer, dict):
        return {k: plain(v) for k, v in answer.items() if k != "ja"}
    return [plain(v) for v in answer] if isinstance(answer, list) else answer


def warm(args):
    """Load everything once. Systems that check new libraries do it now and not during the first design."""
    from open3dbuilds import pipeline as pipe

    with tempfile.TemporaryDirectory() as folder:
        shutil.copyfile(pipe.ROOT / "assets/examples/starter.py", Path(folder) / "design.py")
        report = pipe.build(Path(folder))
    for name in ("gmsh", "skfem"):
        if importlib.util.find_spec(name):
            importlib.import_module(name)
    return {"volume": round(sum(p["volume"] for p in report["parts"]), 3)}


def init(args):
    from open3dbuilds.imports import init_file

    return init_file(args.project.resolve(), args.from_file, scale=args.scale, thickness=args.thickness, width=args.width)


def printers(args):
    from open3dbuilds.printers import lookup

    found = lookup(args.query, args.groups)
    if args.full:
        return found
    return {
        key: " · ".join([q["name"], "{:g} × {:g} × {:g} mm".format(*q["bed"]), *q.get("models", [])])
        for key, q in found.items()
    }


def check_printers(args):
    from open3dbuilds import pipeline as pipe
    from open3dbuilds.printers import fit_report

    project = args.project.resolve()
    pipe.verify(project)
    return fit_report(pipe.read_json(pipe.versions(project)[-1] / "files/report.json"), args.all)


def draft(args):
    """step or try."""
    from open3dbuilds.step import attempt, step

    project = args.project.resolve()
    patch = {"params": numbers(args.set)} if args.set else None
    if args.command == "try":
        return attempt(project, patch, args.limits)
    out = step(project, patch)
    return {**out, **shown(project, force_source=True)} if isinstance(out, dict) else out


def shown(project, **options):
    """The page for the chat, and what the agent does with it."""
    show = [{"tool": "preview_open", "via": f"t3build studio {project} --no-browser", "keepOpen": True}]
    try:
        from open3dbuilds.t3_preview import export_preview

        page = export_preview(project, **options)["html"]
    except Exception:
        return {"inlineHtml": None, "show": show}
    return {"inlineHtml": page, "show": [*show, {"tool": "html_render", "file": page}]}


def restore(args):
    from open3dbuilds import pipeline as pipe

    project = args.project.resolve()
    if not args.to:
        return published(project, pipe.build(project, restore=args.version))
    old = next((p for p in pipe.versions(project) if p.name == args.version), None)
    if not old:
        raise ValueError("Unknown version")
    if args.to.exists():
        raise ValueError(f"Target folder already exists: {args.to}")
    pipe.verify(project, args.version)
    shutil.copytree(old / "files/source", args.to)
    return {"restored": args.version, "project": str(args.to.resolve())}


def build(args):
    from open3dbuilds import pipeline as pipe

    project = args.project.resolve()
    req = pipe.read_json(args.changes) if args.changes else {}
    if req and not req.get("base"):
        raise ValueError("A change request needs the base revision")
    patch = req.get("changes", {})
    if args.set:
        patch["params"] = {**patch.get("params", {}), **numbers(args.set)}
    if args.bed:
        patch.update(bed=args.bed, printer="custom")
    if args.printer:
        from open3dbuilds.printers import printer_id

        patch["printer"] = printer_id(args.printer)
    for argument, key in (
        ("embed_settings", "embedSettings"), ("nozzle", "nozzle"), ("reserve", "reserve"),
        ("margin", "margin"), ("assembled", "assembled"), ("color_limit", "colorLimit"),
    ):  # fmt: skip
        value = getattr(args, argument)
        if value is not None:
            patch[key] = value
    overrides = {k: getattr(args, k) for k in ("walls", "infill", "layer") if getattr(args, k) is not None}
    if overrides or args.default_slicing:
        if args.reset or args.default_slicing:
            patch["sliceOverrides"] = overrides
        else:
            saved = pipe.saved_settings(project).get("sliceOverrides", {})
            patch["sliceOverrides"] = {**patch.get("sliceOverrides", saved), **overrides}
    if args.exclude or args.clear_exclusions:
        patch["keepouts"] = args.exclude or []
    if args.single_color or args.design_colors:
        patch["singleColor"] = args.single_color
    if args.only:
        patch["printIds"] = None if args.only == ["all"] else args.only
    if args.color:
        colors = {} if args.reset else pipe.saved_settings(project).get("colors", {})
        patch["colors"] = {**colors, **patch.get("colors", {}), **dict(s.split("=", 1) for s in args.color)}
    if req.get("comments"):
        print("Review the point comments separately. They are not automatic geometry edits.", file=sys.stderr)
    return published(
        project, pipe.build(project, patch, base=req.get("base"), restore=req.get("restore"), reset=args.reset)
    )


def published(project, result):
    return {
        "version": result["version"],
        "view": str(project / "index.html"),
        "kit": str(project / "versions" / result["version"] / "kit.zip"),
        "parts": len([p for p in result["parts"] if p["process"] != "reference"]),
        "plates": result["beds"],
        "machine": result["machine"]["name"] if result["beds"] else None,
        "pinned": {k: result["params"][k]["value"] for k in result["settings"].get("pinned", [])},
        "printWarnings": result["printWarnings"],
        "interference": result["interference"],
        "scenarios": [dict(label=q["driver"]["label"], **q["interference"]) for q in result["scenes"]],
        "studies": result["studies"],
        **shown(project),
        "showGui": (
            "REQUIRED: Execute `show` now — (1) run `t3build studio <project> --no-browser` "
            "and open its url in T3 Code's sidebar via preview_open (leave the tab open), AND (2) render "
            "`inlineHtml` (t3_preview.html) inline in chat via html_preview + html_render. "
            "Outside T3 Code, run `t3build studio <project>` to open in browser."
        ),
    }


# Everything else in the table names its function itself.
LOCAL = {
    "warm": warm, "init": init, "printers": printers, "check-printers": check_printers,
    "step": draft, "try": draft, "restore": restore, "build": build,
}  # fmt: skip
BRIEF = {"physics": brief_trial, "section": brief_section}


def main(argv):
    # CadQuery loads all of VTK, although only its own display needs that. Saves a second per run.
    sys.modules.setdefault("vtk", Later("vtk"))
    debug = argv[:1] == ["--debug"]
    args = parse(argv[debug:])
    command = of(args)
    unused = () if getattr(args, "mode", None) == "contact-trial" else ("contact-trial",)
    try:
        answer = LOCAL[command.words](args) if command.words in LOCAL else command.call(args, *unused)
        if command.words in BRIEF:
            answer = BRIEF[command.words](answer)
        return plain(answer)
    except Exception as exc:
        if debug:
            traceback.print_exc()
        raise SystemExit(f"{type(exc).__name__}: {exc}") from exc


if __name__ == "__main__":
    result = main(sys.argv[1:])
    if result is not None:
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))
        if isinstance(result, dict) and result.get("ok") is False:
            sys.exit(1)
