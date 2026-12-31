#!/usr/bin/env python3
"""The CAD engine. cli.py runs it inside the environment described in requirements.txt.

It executes design.py, so only run projects you trust.
"""

import argparse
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


def probe_size(values):
    """One number is a diameter or an edge, two are diameter and length of a capsule, three the sides of a box."""
    if len(values) > 3:
        raise ValueError("--probe-size takes one to three numbers in mm")
    return values[0] if len(values) == 1 else tuple(values)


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


def warm(pipe):
    """Load everything once. Systems that check new libraries do it now and not during the first design."""
    with tempfile.TemporaryDirectory() as folder:
        shutil.copyfile(pipe.ROOT / "assets/examples/starter.py", Path(folder) / "design.py")
        report = pipe.build(Path(folder))
    for name in ("gmsh", "skfem"):
        if importlib.util.find_spec(name):
            importlib.import_module(name)
    return {"volume": round(sum(p["volume"] for p in report["parts"]), 3)}


def parse(argv):
    parser = argparse.ArgumentParser(prog="t3build", description=__doc__)
    parser.add_argument("--debug", action="store_true")
    cmd = parser.add_subparsers(dest="cmd", required=True)
    init = cmd.add_parser("init", help="Create a project from a STEP, STL, OBJ, 3MF, SVG or DXF file")
    init.add_argument("--from-file", type=Path, required=True, metavar="FILE")
    cmd.add_parser("warm", help="Build a small part once to check the installation")
    create = cmd.add_parser("build", help="Create a new revision from a trusted project")
    create.add_argument("--set", action="append", default=[], metavar="KEY=NUMBER")
    machine = create.add_mutually_exclusive_group()
    machine.add_argument("--bed", nargs=3, type=float)
    machine.add_argument(
        "--printer",
        help="Model ID, group ID from printers --groups, common for all listed models, or custom",
    )
    create.add_argument("--nozzle", type=float, help="Nozzle diameter in mm for preflight")
    create.add_argument(
        "--embed-settings",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="Embed supported per-part print hints in 3MF (default on for new builds)",
    )
    create.add_argument("--walls", type=int, help="Wall loops for all printed parts")
    create.add_argument("--infill", type=float, help="Sparse infill percent")
    create.add_argument("--layer", type=float, help="Layer height in mm")
    create.add_argument(
        "--default-slicing",
        action="store_true",
        help="Clear global overrides and use design suggestions",
    )
    create.add_argument("--margin", type=float, help="Minimum bed-edge clearance in mm, default 9")
    create.add_argument("--reserve", type=float, help="Extra margin per side of each part, in mm")
    create.add_argument(
        "--exclude",
        nargs=4,
        action="append",
        type=float,
        metavar=("X1", "Y1", "X2", "Y2"),
        help="Additional keep-out from bottom left in mm; repeat to replace the custom list",
    )
    create.add_argument(
        "--clear-exclusions",
        action="store_true",
        help="Clear extra user keep-outs. Built-in exclusions remain.",
    )
    create.add_argument(
        "--assembled",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="Keep relative positions of flat, coplanar printed parts",
    )
    mono = create.add_mutually_exclusive_group()
    mono.add_argument(
        "--single-color", metavar="#RRGGBB", help="Ignore design colors on printed plates only"
    )
    mono.add_argument("--design-colors", action="store_true", help="Restore original colors on plates")
    create.add_argument(
        "--color-limit",
        type=int,
        help="Maximum colors per plate, 1 for a single color, 0 for unlimited",
    )
    create.add_argument("--color", action="append", default=[], metavar="PART=#RRGGBB")
    create.add_argument(
        "--only", nargs="+", help="Print these part IDs, or 'all'. Keeps full CAD and BOM."
    )
    create.add_argument("--reset", action="store_true", help="Start from design defaults")
    create.add_argument("--changes", type=Path, help="Apply a viewer changes.json")
    create.add_argument("--from-stdin", action="store_true", help=argparse.SUPPRESS)
    preview = cmd.add_parser("step", help="Run design.py and show the result on the canvas")
    trial = cmd.add_parser("try", help="Run design.py without showing or storing anything")
    trial.add_argument("--limits", action="store_true", help="Also try both ends of every parameter")
    for p in (preview, trial):
        p.add_argument("--set", action="append", default=[], metavar="KEY=NUMBER")
    cmd.add_parser("history", help="List revision metadata")
    restore = cmd.add_parser(
        "restore", help="Branch a revision to a new directory or reuse compatible parameters"
    )
    verify = cmd.add_parser("verify", help="Reopen exported files and check the archive")
    inspect = cmd.add_parser("inspect", help="Read dimensions from existing CAD or mesh data")
    inspect.add_argument("file", type=Path)
    for key in ("thickness", "width", "scale"):
        for sub in (inspect, init):
            sub.add_argument("--" + key, type=float, default=1 if key == "scale" else None)
    test = cmd.add_parser("selftest", help="Run disposable end-to-end checks")
    test.add_argument(
        "--full",
        action="store_true",
        help="Also rebuild all demos and compare elasticity against reference cases",
    )
    listing = cmd.add_parser("printers", help="List printer IDs and effective volumes")
    listing.add_argument("query", nargs="?", default="")
    listing.add_argument(
        "--groups", action="store_true", help="Show families of similar models and their exact IDs"
    )
    listing.add_argument("--full", action="store_true", help="Show nozzles, keep-out areas and sources")
    importer = cmd.add_parser(
        "import-printers", help="Add the models of a slicer on this computer to your own printer list"
    )
    importer.add_argument("profiles", type=Path, help="Its resources/profiles folder")
    importer.add_argument("--label", help="Where the data came from, for example 'OrcaSlicer 2.5.4'")
    check = cmd.add_parser(
        "check-printers", help="Test geometric layout of the latest revision across standard beds"
    )
    check.add_argument("--all", action="store_true", help="Use the extended catalogue")
    slicing = cmd.add_parser(
        "slice-check",
        help="Run a trusted local OrcaSlicer or Bambu Studio on verified plates without printing",
    )
    slicing.add_argument("--engine", choices=("orca", "bambu"), default="orca")
    slicing.add_argument("--binary", type=Path, required=True)
    slicing.add_argument(
        "--profiles", type=Path, required=True, help="Matching resources/profiles JSON directory"
    )
    slicing.add_argument("--printer", help="Required core model id when testing a common layout")
    phys = cmd.add_parser("physics", help="Run a MuJoCo simulation of free parts or of the driven mechanism")
    phys.add_argument("--mode", choices=("drop", "stability", "push", "mechanism", "contact-trial"), default="drop")
    phys.add_argument("--height", type=float, default=40.0, help="Drop height in mm (mode=drop)")
    phys.add_argument("--tilt", type=float, default=0.0, help="Surface tilt in degrees (mode=stability)")
    phys.add_argument("--force", nargs=3, type=float, default=[0.0, 0.0, 0.0], metavar=("FX", "FY", "FZ"))
    phys.add_argument("--part", help="Target part ID for external force")
    phys.add_argument("--duration", type=float, help="Seconds, default 1.5, or 3 for mode=mechanism")
    phys.add_argument("--friction", type=float, default=0.6, help="Contact friction coefficient")
    phys.add_argument("--assembled", action="store_true", help="Treat dynamic parts as one rigid assembly")
    phys.add_argument(
        "--torque", type=float, help="Constant N·m on the driver joint, N if it slides (mode=mechanism)"
    )
    phys.add_argument("--rpm", type=float, help="Hold the driver at this speed (mode=mechanism)")
    phys.add_argument("--flick", action="store_true", help="One push on the driver, the default (mode=mechanism)")
    phys.add_argument(
        "--free-base", action="store_true", help="Let the base move instead of fixing it (mode=mechanism)"
    )
    trial_opts = phys.add_argument_group("mode=contact-trial", "Rigid probes that touch the parts while the mechanism turns")
    trial_opts.add_argument("--probe-shape", choices=("sphere", "box", "capsule"), default="sphere")
    trial_opts.add_argument(
        "--probe-size", nargs="+", type=float, default=[2.0], metavar="MM", help="Sphere: diameter. Box: edge, or X Y Z. Capsule: diameter, or diameter and length. Default 2"
    )
    trial_opts.add_argument(
        "--probe-pos", nargs=3, type=float, action="append", metavar=("X", "Y", "Z"),
        help="Center of a probe at the start in mm; repeat for several. Default: one on the floor below the moving parts",
    )
    trial_opts.add_argument("--probe-mass", type=float, metavar="G", help="Mass of each probe in grams, default by its size at 1.1 g/cm³")
    trial_opts.add_argument("--probe-friction", type=float, default=0.35)
    trial_opts.add_argument(
        "--zone", nargs=6, type=float, metavar=("X1", "Y1", "Z1", "X2", "Y2", "Z2"),
        help="Box in mm that the probes should reach",
    )
    trial_opts.add_argument("--sweep-phases", type=int, default=1, help="Repeat from this many start angles of the drive, up to 48")
    trial_opts.add_argument("--travel-speed", type=float, default=0.0, metavar="MM/S", help="Speed of the whole assembly")
    trial_opts.add_argument(
        "--travel-dir", nargs=3, type=float, default=[1.0, 0.0, 0.0], metavar=("DX", "DY", "DZ")
    )
    trial_opts.add_argument(
        "--settle-speed", type=float, default=5.0, metavar="MM/S", help="A probe slower than this inside the zone counts as captured"
    )
    phys.add_argument(
        "--collision", choices=("auto", "sdf", "hull"), default=None,
        help="Collision shape of the parts: sdf keeps holes and pockets, hull fills them, auto takes sdf only for concave "
             "parts. Default: auto for mode=contact-trial, otherwise hull",
    )
    trial_opts.add_argument("--zone-part", metavar="ID", help="Evaluate --zone in this part's moving coordinate frame (mode=contact-trial)")
    trial_opts.add_argument("--probe-count", type=int, default=None, help="Number of probes to scatter in --probe-region (1..64), default 8")
    trial_opts.add_argument(
        "--probe-region", nargs=6, type=float, default=None, metavar=("X1", "Y1", "Z1", "X2", "Y2", "Z2"),
        help="Box in mm in which --probe-count probes get free places, in addition to --probe-pos",
    )
    trial_opts.add_argument("--probe-seed", type=int, default=0, help="Same seed, same scatter. Default 0")
    path = cmd.add_parser("trajectory", help="Import an external solver trajectory JSON for 3D replay in Studio")
    path.add_argument("--file", type=Path, required=True, help="Trajectory JSON with poses of parts and optional markers per frame")
    path.add_argument("--source", metavar="LABEL", help="Name of the solver, shown in Studio during the replay")
    path.add_argument("--notes", metavar="TEXT", help="Assumptions and limits of the calculation, shown in Scope")
    cut = cmd.add_parser("section", help="Export a 2D cross-section with joint axes and part transforms")
    cut.add_argument("--plane", choices=("XY", "YZ", "XZ"), default="XY")
    cut.add_argument("--offset", type=float, default=0.0, metavar="MM", help="Shift of the plane along its normal")
    cut.add_argument("--normal", nargs=3, type=float, metavar=("NX", "NY", "NZ"), help="Any plane instead of --plane")
    cut.add_argument("--origin", nargs=3, type=float, metavar=("X", "Y", "Z"), help="Point on the plane in mm, default 0 0 0")
    cut.add_argument("--part", action="append", metavar="ID", help="Cut only this part; repeat for several")
    cut.add_argument("--include-reference", action="store_true", help="Also cut reference parts")
    cut.add_argument("-o", "--output", type=Path, help="JSON file, default <project>/section.json")
    cut.add_argument("--svg", type=Path, help="Also write the outlines as SVG")
    phtml = cmd.add_parser("preview-html", help="Generate self-contained WebGL 2 HTML for T3 Code html_render")
    phtml.add_argument("-o", "--output", type=Path, help="Output HTML path (default: <project>/t3_preview.html)")
    sp = cmd.add_parser("serve-physics", help="Internal: run live interactive MuJoCo HTTP/SSE server")
    sp.add_argument("--port", type=int, default=0)
    sp.add_argument("--assembled", action="store_true")
    sp.add_argument("--mode", choices=("auto", "mechanism", "free"), default="auto")
    sp.add_argument("--free-base", action="store_true")
    ss = cmd.add_parser("serve-studio", help="Internal: run full-viewport T3 Build Studio server")
    ss.add_argument("--port", type=int, default=0)
    for name, p in cmd.choices.items():
        if name not in ("inspect", "selftest", "printers", "import-printers", "warm"):
            p.add_argument("project", type=Path)
    restore.add_argument("version")
    restore.add_argument("--to", type=Path)
    verify.add_argument("--version")
    return parser.parse_args(argv)


def main(argv):
    # Compiled files of the large CAD packages save about a second per run. Keep them out of the skill.
    home = os.environ.get("OPEN3DBUILDS_CACHE") or Path.home() / ".cache" / "open3dbuilds"
    sys.pycache_prefix = str(Path(home) / "pycache")
    # CadQuery loads all of VTK, although only its own display needs that. Saves a second per run.
    sys.modules.setdefault("vtk", Later("vtk"))
    if argv[:1] == ["easyeda"]:
        from open3dbuilds.easyeda import main as easyeda

        return easyeda(argv[1:])
    args = parse(argv)
    from open3dbuilds import pipeline as pipe

    try:
        if args.cmd == "printers":
            from open3dbuilds.printers import lookup

            found = lookup(args.query, args.groups)
            if args.full:
                return found
            return {
                key: " · ".join(
                    [q["name"], "{:g} × {:g} × {:g} mm".format(*q["bed"]), *q.get("models", [])]
                )
                for key, q in found.items()
            }
        if args.cmd == "import-printers":
            from open3dbuilds.import_profiles import import_printers

            return import_printers(args.profiles, args.label)
        if args.cmd == "warm":
            return warm(pipe)
        if args.cmd == "selftest":
            from open3dbuilds.selftest import run

            return run(args.full)
        if args.cmd == "inspect":
            from open3dbuilds.imports import inspect_file

            return inspect_file(args.file, scale=args.scale, width=args.width, thickness=args.thickness)
        project = args.project.resolve()
        if args.cmd == "slice-check":
            from open3dbuilds.slicer import check as slice_check

            return slice_check(project, args.printer, args.engine, args.binary, args.profiles)
        if args.cmd == "check-printers":
            from open3dbuilds.printers import fit_report

            pipe.verify(project)
            r = pipe.read_json(pipe.versions(project)[-1] / "files/report.json")
            return fit_report(r, args.all)
        if args.cmd == "init":
            from open3dbuilds.imports import init_file

            return init_file(
                project, args.from_file, scale=args.scale, thickness=args.thickness, width=args.width
            )
        if args.cmd == "history":
            return pipe.summary(project)
        if args.cmd == "verify":
            return pipe.verify(project, args.version)
        if args.cmd == "physics":
            from open3dbuilds.physics import simulate

            trial = {}
            if args.mode == "contact-trial":
                trial = dict(
                    probe_shape=args.probe_shape,
                    probe_size_mm=probe_size(args.probe_size),
                    probe_positions_mm=args.probe_pos,
                    probe_mass_g=args.probe_mass,
                    probe_friction=args.probe_friction,
                    target_zone_mm=args.zone,
                    sweep_phases=args.sweep_phases,
                    travel_speed_mm_s=args.travel_speed,
                    travel_dir=args.travel_dir,
                    settle_speed_mm_s=args.settle_speed,
                    target_zone_part=args.zone_part,
                    probe_count=args.probe_count,
                    probe_region_mm=args.probe_region,
                    probe_seed=args.probe_seed,
                )
            answer = simulate(
                project,
                mode=args.mode,
                height_mm=args.height,
                tilt_deg=args.tilt,
                force_n=args.force,
                target_part=args.part,
                duration_s=args.duration,
                friction=args.friction,
                assembled=args.assembled,
                torque_nm=args.torque,
                rpm=args.rpm,
                flick=args.flick,
                free_base=args.free_base,
                collision=args.collision,
                **trial,
            )
            return brief_trial(answer)
        if args.cmd == "trajectory":
            from open3dbuilds.trajectory import import_trajectory

            return import_trajectory(project, args.file, source=args.source, notes=args.notes)
        if args.cmd == "section":
            from open3dbuilds.section import export_section

            answer = export_section(
                project,
                plane=args.plane,
                origin_mm=args.origin,
                normal=args.normal,
                offset_mm=args.offset,
                part_ids=args.part,
                include_reference=args.include_reference,
                output=args.output,
                svg_output=args.svg,
            )
            return brief_section(answer)
        if args.cmd == "preview-html":
            from open3dbuilds.t3_preview import export_preview

            return export_preview(project, output=args.output)
        if args.cmd == "serve-physics":
            from open3dbuilds.live_physics import serve_live_physics

            serve_live_physics(
                project,
                port=args.port,
                assembled=args.assembled,
                mode=args.mode,
                free_base=args.free_base,
            )
            return None
        if args.cmd == "serve-studio":
            from open3dbuilds.studio_server import serve_studio

            serve_studio(project, port=args.port)
            return None
        if args.cmd in ("step", "try"):
            from open3dbuilds.step import attempt, step

            patch = {"params": numbers(args.set)} if args.set else None
            out = step(project, patch) if args.cmd == "step" else attempt(project, patch, args.limits)
            if args.cmd == "step" and isinstance(out, dict):
                try:
                    from open3dbuilds.t3_preview import export_preview

                    inline_html = export_preview(project, force_source=True)["html"]
                    out["inlineHtml"] = inline_html
                    out["show"] = [
                        {"tool": "preview_open", "via": f"t3build studio {project} --no-browser", "keepOpen": True},
                        {"tool": "html_render", "file": inline_html},
                    ]
                except Exception:
                    pass
            return out
        if args.cmd == "restore":
            if args.to:
                old = next((p for p in pipe.versions(project) if p.name == args.version), None)
                if not old:
                    raise ValueError("Unknown version")
                if args.to.exists():
                    raise ValueError(f"Target folder already exists: {args.to}")
                pipe.verify(project, args.version)
                shutil.copytree(old / "files/source", args.to)
                return {"restored": args.version, "project": str(args.to.resolve())}
            result = pipe.build(project, restore=args.version)
        if args.cmd == "build":
            req = (
                json.load(sys.stdin)
                if args.from_stdin
                else pipe.read_json(args.changes)
                if args.changes
                else {}
            )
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
            if args.embed_settings is not None:
                patch["embedSettings"] = args.embed_settings
            for argument in ("nozzle", "reserve", "margin", "assembled"):
                value = getattr(args, argument)
                if value is not None:
                    patch[argument] = value
            overrides = {
                k: getattr(args, k) for k in ("walls", "infill", "layer") if getattr(args, k) is not None
            }
            if overrides or args.default_slicing:
                current = (
                    {}
                    if args.reset or args.default_slicing
                    else patch.get(
                        "sliceOverrides", pipe.saved_settings(project).get("sliceOverrides", {})
                    )
                )
                patch["sliceOverrides"] = {**current, **overrides}
            if args.exclude or args.clear_exclusions:
                patch["keepouts"] = args.exclude or []
            if args.single_color or args.design_colors:
                patch["singleColor"] = args.single_color
            if args.color_limit is not None:
                patch["colorLimit"] = args.color_limit
            if args.only:
                patch["printIds"] = None if args.only == ["all"] else args.only
            if args.color:
                overrides = {} if args.reset else pipe.saved_settings(project).get("colors", {})
                overrides.update(patch.get("colors", {}))
                overrides.update(s.split("=", 1) for s in args.color)
                patch["colors"] = overrides
            if req.get("comments"):
                print(
                    "Review the point comments separately. They are not automatic geometry edits.",
                    file=sys.stderr,
                )
            result = pipe.build(
                project, patch, base=req.get("base"), restore=req.get("restore"), reset=args.reset
            )
        inline_html = None
        try:
            from open3dbuilds.t3_preview import export_preview

            inline_html = export_preview(project)["html"]
        except Exception:
            pass
        show = [{"tool": "preview_open", "via": f"t3build studio {project} --no-browser", "keepOpen": True}]
        if inline_html:
            show.append({"tool": "html_render", "file": inline_html})
        return {
            "version": result["version"],
            "view": str(project / "index.html"),
            "inlineHtml": inline_html,
            "kit": str(project / "versions" / result["version"] / "kit.zip"),
            "parts": len([p for p in result["parts"] if p["process"] != "reference"]),
            "plates": result["beds"],
            "machine": result["machine"]["name"] if result["beds"] else None,
            "pinned": {k: result["params"][k]["value"] for k in result["settings"].get("pinned", [])},
            "printWarnings": result["printWarnings"],
            "interference": result["interference"],
            "scenarios": [
                dict(label=q["driver"]["label"], **q["interference"]) for q in result["scenes"]
            ],
            "studies": result["studies"],
            "show": show,
            "showGui": (
                "REQUIRED: Execute `show` now — (1) run `t3build studio <project> --no-browser` "
                "and open its url in T3 Code's sidebar via preview_open (leave the tab open), AND (2) render "
                "`inlineHtml` (t3_preview.html) inline in chat via html_preview + html_render. "
                "Outside T3 Code, run `t3build studio <project>` to open in browser."
            ),
        }
    except Exception as exc:
        if args.debug:
            traceback.print_exc()
        raise SystemExit(f"{type(exc).__name__}: {exc}") from exc


if __name__ == "__main__":
    result = main(sys.argv[1:])
    if result is not None:
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))
        if isinstance(result, dict) and result.get("ok") is False:
            sys.exit(1)
