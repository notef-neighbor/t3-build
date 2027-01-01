"""Every command of T3 Build and every parameter it takes: the one table behind all entry points.

`parse` makes the command line of cli.py and engine.py from it, `Command.mcp` and `Command.argv` the MCP
tools, `Command.read` checks what the Studio sends, and `Command.call` runs the Python function. A default
lives only here; the tests hold the signatures of the functions to it. Standard library only, Python 3.9+.
"""

from __future__ import annotations

import argparse
import importlib
import importlib.util
import math
import re
from functools import partial
from pathlib import Path
from types import SimpleNamespace

SAME = object()
TYPES = {"str": "string", "path": "string", "csv": "string", "num": "number", "int": "integer", "bool": "boolean", "switch": "boolean"}
CORNERS = {2: ("X", "Y"), 3: ("X", "Y", "Z"), 4: ("X1", "Y1", "X2", "Y2"), 6: ("X1", "Y1", "Z1", "X2", "Y2", "Z2")}


class P:
    """A parameter.

    kind     str, path, num, int, bool, switch (--x and --no-x), list (repeat the option), words (several
             after one option), csv, numbers[n], numbers[low-high], rows[n] (repeated numbers[n]), or a
             tuple of choices
    doc      told to agents and to people. {default} becomes the default
    help     told to people only
    flag     the option. Without dashes it is positional
    arg      name in the Python function, and in camelCase in the Studio. None: the function does not take it
    inverts  the function has the opposite: --no-diode is flyback_diode=False
    default  the value if nothing is given, also promised in the MCP schema
    fill     the same, but not part of the schema
    note     the option takes a file or plain words. The words go here instead, see `file_or_words`
    among    the only values a list may hold
    mcp      False: not offered to agents
    """

    def __init__(self, name, kind="str", doc=None, *, help=None, flag=None, also=(), arg=SAME, inverts=None, default=None,
                 fill=SAME, need=False, among=None, either=None, group=None, mcp=True, note=None, **limits):
        self.name, self.kind, self.need, self.among, self.either, self.group, self.mcp = name, kind, need, among, either, group, mcp
        self.note = note
        self.flag, self.also, self.inverts, self.limits = flag or "--" + name.replace("_", "-"), also, inverts, limits
        self.dest, self.positional = self.flag.lstrip("-").replace("-", "_"), not self.flag.startswith("-")
        self.arg = name if arg is SAME else arg
        self.promised, self.default = default, default if fill is SAME else fill
        self.many, self.few = None, None
        if isinstance(kind, str) and kind.endswith("]"):
            self.kind, _, counts = kind[:-1].partition("[")
            low, _, high = counts.partition("-")
            self.few, self.many = int(low), int(high or low)
        shown = f"{self.default:g}" if isinstance(self.default, float) else str(self.default)
        self.doc = doc and doc.replace("{default}", shown)
        self.help = help or self.doc or ""
        if self.default not in (None, False, True) and "default" not in self.help.lower() and not isinstance(self.default, list):
            self.help = f"{self.help} (default {shown})".strip()

    # For agents ----------------------------------------------------------------------------------

    def schema(self):
        numbers = {"type": "array", "items": {"type": "number"}, "minItems": self.few, "maxItems": self.many}
        if self.among:
            one = {"type": "string", "enum": list(self.among)}
            out = {"oneOf": [one, {"type": "array", "items": one}]}
        elif isinstance(self.kind, tuple):
            out = {"type": "string", "enum": list(self.kind)}
        elif self.kind in ("numbers", "rows"):
            out = numbers if self.kind == "numbers" else {"type": "array", "items": numbers}
        else:
            out = {"type": "array", "items": {"type": "string"}} if self.kind == "list" else {"type": TYPES[self.kind]}
        told = {"default": self.promised, "description": self.doc}
        return {**out, **self.limits, **{k: v for k, v in told.items() if v is not None}}

    def argv(self, value):
        """--key=value keeps a value that begins with a minus sign intact."""
        if self.kind in ("bool", "switch"):
            if not isinstance(value, bool):  # The text "false" would count as true.
                raise ValueError(f"Invalid {self.name}: expected true or false")
            if self.kind == "switch" and not value:
                return ["--no-" + self.flag.lstrip("-")]
            return [self.flag] * value
        if self.kind == "list":
            value = [value] if self.among and isinstance(value, str) else value
            if not isinstance(value, list) or not all(isinstance(v, str) for v in value):
                raise ValueError(f"Invalid {self.name}: expected a list of strings")
            return [f"{self.flag}={v}" for v in value]
        if self.kind == "rows":
            if not isinstance(value, list):
                raise ValueError(f"Invalid {self.name}: expected a list of lists")
            return [word for row in value for word in self._numbers(row)]
        if self.kind == "numbers":
            return self._numbers(value if isinstance(value, list) or self.few != 1 else [value])
        return [str(value)] if self.positional else [f"{self.flag}={value}"]

    def _numbers(self, value):
        try:
            if not isinstance(value, list) or not self.few <= len(value) <= self.many:
                raise ValueError(value)
            # argparse takes -1e-05 for an option, so there is no exponent.
            return [self.flag, *(f"{float(x):.9f}" for x in value)]
        except (TypeError, ValueError):
            counts = " or ".join(map(str, range(self.few, self.many + 1)))
            raise ValueError(f"Invalid {self.name}: expected {counts} numbers") from None

    # For the command line ------------------------------------------------------------------------

    def add(self, parser):
        given = {"help": self.help.replace("%", "%%")}
        if self.positional:
            given["metavar"] = self.dest.upper() if self.dest != "project" else None
            if self.kind == "words" or not self.need:
                given["nargs"] = "*" if self.kind == "words" else "?"
        else:
            given.update(dest=self.dest, required=self.need)
        if self.kind != "bool":
            given["default"] = self.default
        if self.kind == "bool" and not self.default:
            given["action"] = "store_true"
        elif self.kind in ("bool", "switch"):
            given.update(action=argparse.BooleanOptionalAction, default=self.default)
        elif isinstance(self.kind, tuple):
            given.update(choices=self.kind, type=lambda text: next((c for c in self.kind if c.lower() == text.lower()), text))
        elif self.kind in ("list", "csv", "rows"):
            given["action"] = "append"
        elif self.kind == "words" and not self.positional:
            given["nargs"] = "+"
        if self.kind in ("numbers", "rows"):
            given.update(type=float, nargs=self.few if self.few == self.many else "+", metavar=CORNERS.get(self.few, "MM"))
        elif self.kind in ("num", "int", "path"):
            given["type"] = {"num": float, "int": int, "path": Path}[self.kind]
        parser.add_argument(self.flag, *self.also, **{k: v for k, v in given.items() if v is not None})

    def problem(self, value):
        if self.among and set(value or ()) - set(self.among):
            return f"choose from {', '.join(self.among)}"
        if self.kind == "numbers" and value and not self.few <= len(value) <= self.many:
            return f"expected {self.few} to {self.many} numbers"

    def file_or_words(self, given):
        """(file, None) or (None, words). A file name with a typing error is not taken for words."""
        if given is None:
            return None, None
        text = given.strip()
        if len(text) < 1000 and "\n" not in text and Path(text).is_file():
            return Path(text), None
        if text[:1] in ("{", "["):
            raise ValueError("this looks like JSON. Save it as a file and give its path")
        if not text or not re.search(r"\s", text) and re.search(r"[/\\]|\.\w{1,5}$", text):
            raise ValueError(f"no such file: {text!r}. Give a file, or a sentence in quotes")
        return None, text

    def value(self, given):
        """What the function gets for the words of the command line."""
        if self.kind == "csv":
            return [part for item in given or () for part in item.split(",")]
        if self.kind == "numbers" and self.few != self.many:
            return given[0] if len(given) == 1 else tuple(given)
        return given.resolve() if self.dest == "project" and given else given

    # For the Studio ------------------------------------------------------------------------------

    def read(self, data):
        first, *rest = (self.inverts or self.arg).split("_")
        key = first + "".join(word.title() for word in rest)
        value = data.get(key)
        if value is None or value == "":
            return not self.default if self.inverts else self.default
        if self.kind in ("bool", "switch"):
            wrong = "true or false" if not isinstance(value, bool) else None
        elif self.kind in ("num", "int"):
            fine = isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
            wrong = None if fine else "a number"
        elif self.kind in ("list", "csv", "words"):
            wrong = None if isinstance(value, list) and all(isinstance(v, str) for v in value) else "a list of strings"
        else:
            wrong = None if isinstance(value, str) and len(value) <= 200 else "text of at most 200 characters"
        if wrong:
            raise ValueError(f"{key} must be {wrong}")
        return int(value) if self.kind == "int" else value


class Command:
    """`doc` is the text of the MCP tool, None if there is none. `run` is "module:function" in open3dbuilds.

    `cad` marks a function that needs the packages of the CAD engine, for a command that cli.py starts by itself.
    """

    def __init__(self, words, help, doc, *params, run=None, cad=False, **agent):
        self.words, self.help, self.doc, self.params, self.run, self.cad = words, help, doc, params, run, cad
        self.agent = agent  # what an agent gets if it says nothing
        self.tool = "t3build_" + words.replace(" ", "_").replace("-", "_")
        self.offered = {p.name: p for p in params if p.mcp}

    def mcp(self):
        need = [p.name for p in self.offered.values() if p.need]
        shape = {"type": "object", "properties": {name: p.schema() for name, p in self.offered.items()}}
        return {"name": self.tool, "description": self.doc, "inputSchema": {**shape, **({"required": need} if need else {})}}

    def argv(self, given):
        """The command line for the arguments of an MCP call."""
        unknown = [str(key) for key in given if key not in self.offered]
        if unknown:
            raise ValueError(f"Unknown argument for {self.tool}: {', '.join(unknown)}. Accepted: {', '.join(self.offered)}")
        missing = [name for name, p in self.offered.items() if p.need and not given.get(name)]
        if missing:
            raise ValueError(f"Missing argument: {', '.join(missing)}")
        given = {**self.agent, **{k: v for k, v in given.items() if v is not None}}
        words = {True: [], False: []}
        for name, p in self.offered.items():
            if name in given:
                words[p.positional] += p.argv(given[name])
        if any(word.startswith("-") for word in words[True]):
            return [*self.words.split(), *words[False], "--", *words[True]]
        return [*self.words.split(), *words[True], *words[False]]

    def values(self, args, *without):
        """Keyword arguments of the function, but for the project and the groups in `without`."""
        found = {}
        for p in self.params:
            if p.arg and p.dest != "project" and p.group not in without:
                value = p.value(getattr(args, p.dest))
                found[p.inverts or p.arg] = not value if p.inverts else value
        return found

    def read(self, data, *without):
        """The same from the JSON body of a Studio request. A page may not name files on this computer."""
        return {
            p.inverts or p.arg: p.read(data)
            for p in self.params
            if p.arg and p.kind != "path" and (p.inverts or p.arg) not in without
        }

    def function(self):
        module, _, name = self.run.partition(":")
        return getattr(importlib.import_module("open3dbuilds." + module), name)

    def call(self, args, *without):
        projects = [p.value(args.project) for p in self.params if p.dest == "project" and p.arg]
        if self.cad and not importlib.util.find_spec("cadquery"):
            import cli

            asked = {name: getattr(args, p.dest) for name, p in self.offered.items()}
            result, problem = cli.ask(SimpleNamespace(project=projects[0]), self.argv(asked))
            if problem:
                raise ValueError(problem["message"])
            return result
        return self.function()(*projects, **self.values(args, *without))


C, O = Command, partial(P, mcp=False)
PROJECT = P("project", "path", flag="project", need=True)
ANY_PROJECT = P("project", "path", flag="project")
STOP, PORT, FREE_BASE = "Stop the running Studio server", partial(P, "port", "int"), partial(P, "free_base", "bool")
TABS = ("editor", "try", "build", "pcb", "circuit", "firmware", "sculta")
FREE = "Let the base of the mechanism move too."
STUDIO_MODE = partial(P, "mode", ("auto", "mechanism", "free"), "auto = mechanism if the design has one, otherwise free parts.", default="auto")
BONDED = "Keep free parts rigidly bonded."
SET = partial(P, "set", "list", help="KEY=NUMBER. Change a parameter")
CALIBRATE = (O("width", "num", help="Calibrate the size, in mm"), O("thickness", "num", help="Depth of a drawing, in mm"),
             O("scale", "num", help="Factor on the size", fill=1.0))  # fmt: skip
EXAMPLES = tuple(sorted(p.stem for p in (Path(__file__).resolve().parent.parent / "assets/examples").glob("*.py")))
T = partial(P, group="contact-trial")
GROUPS = {
    "easyeda": "Read a circuit board, scaffold its enclosure, send the outline back (EasyEDA Pro, KiCad)",
    "sculta": "Model with a Sculta script; render, draw and convert the latest version",
    "circuit": "Run real ngspice SPICE circuit & motor-driver co-simulation (PWM, PCB power tree, netlist)",
    "pcb": "Generate autorouted JLCPCB Gerber/BOM/CPL + KiCad PCB + auto-enclosure from code/spec",
    "firmware": "Compile & run real C/Arduino or Rust HIL firmware with touchscreen, buttons, LEDs & ngspice electrical check",
    "robot": "Export the joints of a design as MJCF and URDF for robot simulators",
    "contact-trial": "Rigid probes that touch the parts while the mechanism turns (--mode contact-trial)",
}

COMMANDS = [
    C("open", "Create or continue a project. Shows the Studio as soon as there is a design.py",
      "Initialize a live T3 Build project session (.live/ log for Following Agent status & Pin-to-Edit notes). "
      "If the project already has a design.py, this also starts the Studio and returns the same answer as t3build_studio. "
      "Otherwise write a first-draft design.py, run t3build_step and t3build_studio, then open the Studio `url` in "
      "preview_open (leave open) plus `inlineHtml` via html_preview + html_render.",
      P("project", "path", "Absolute or workspace-relative project folder.", flag="project", need=True),
      P("title", "str", "Design title in the user's language."),
      P("lang", ("ja", "en", "zh"), help="Override automatic language detection"),
      PORT("Optional fixed port (default: auto).", fill=0),
      P("no_browser", "bool", "Do not launch external browser (default true for T3 Code).", help="Do not open a browser"),
      P("fresh", "bool", help="Clear the session. Keeps design.py and versions"),
      O("tab", TABS), STUDIO_MODE(mcp=False), O("assembled", "bool", BONDED, fill=True), FREE_BASE(FREE, mcp=False),
      no_browser=True),
    C("plan", "Show what is going to be built before there is any geometry",
      "Record the design plan, bounding envelope (mm), and planned parts in the project session.",
      PROJECT, P("title"), P("summary"), P("size", "numbers[3]", "Rough [X, Y, Z] size in mm."),
      P("parts", "list", "List of 'id=Label' entries.", flag="--part")),
    C("step", "Run design.py and show what changed. Returns sizes, checks and new notes",
      "Evaluate live design.py, check overlaps/notes, and immediately refresh t3_preview.html from the live design. "
      "Returns `inlineHtml` and `show` — render `inlineHtml` inline in chat via html_preview + html_render, "
      "and start t3build_studio to open T3 Build Studio in preview_open from Step 1.",
      PROJECT, P("say", "str", "Short explanation of this step."), P("next", "str", "What you will work on next."),
      SET("Optional KEY=NUMBER overrides.")),
    C("try", "Run design.py like step, but show and store nothing",
      "Dry-run design.py (optionally testing slider --limits) without storing anything.",
      PROJECT, P("limits", "bool", help="Also build the model at both ends of every parameter"), SET()),
    C("say", "Write one line to the person watching", None, PROJECT, P("text", flag="text", need=True)),
    C("doing", "Name what you are doing now. The Studio shows it until the next step", None,
      PROJECT, P("text", flag="text", need=True)),
    C("init", "Start from an example, or from a STEP, STL, OBJ, 3MF, SVG or DXF file", None,
      PROJECT, P("example", EXAMPLES, fill="starter"), P("from_file", "path"), *CALIBRATE),
    C("setup", "Install the CAD engine now. Every other command does it if needed", None,
      P("studies", "bool", "Include the packages for strength studies")),
    C("doctor", "Check T3 Build, CadQuery, FEA, MuJoCo, ngspice, Sculta, EasyEDA, t3-pcb and firmware compilers", None),
    C("update", "Update T3 Build skill or companion engines (skill, mujoco, ngspice, easyeda, pcb)", None,
      P("components", "words", "Update only these engines: skill, mujoco, ngspice, easyeda, pcb (default: all but the skill)",
        flag="components", among=("skill", "mujoco", "ngspice", "easyeda", "pcb"))),
    C("build", "Run every check and publish a version with STEP, STL, 3MF and drawings",
      "Publish a complete version (versions/vNNN/): runs motion & FEA stress checks (d.stress), "
      "arranges print plates, and exports 3MF, STL, STEP, BOM, make.md, and offline Studio index.html. "
      "REQUIRED after build: always show the 3D GUI automatically — start t3build_studio and open its "
      "url in T3 Code's sidebar via preview_open (keep tab open for the user), AND run t3build_preview_html "
      "+ html_preview + html_render to show the interactive 3D card inline in chat.",
      PROJECT,
      P("printer", "str", "Optional printer ID (e.g. 'p1s', 'a1_mini', 'mk4s').", either="machine",
        help="Model ID, group ID from printers --groups, common for all listed models, or custom"),
      SET(),
      O("bed", "numbers[3]", "Usable volume of any other printer, in mm", either="machine"),
      O("nozzle", "num", "Nozzle diameter in mm for preflight"),
      O("embed_settings", "switch", "Embed supported per-part print hints in 3MF (default on for new builds)"),
      O("walls", "int", "Wall loops for all printed parts"),
      O("infill", "num", "Sparse infill percent"),
      O("layer", "num", "Layer height in mm"),
      O("default_slicing", "bool", "Clear global overrides and use design suggestions"),
      O("margin", "num", "Minimum bed-edge clearance in mm, default 9"),
      O("reserve", "num", "Extra margin per side of each part, in mm"),
      O("exclude", "rows[4]", "Additional keep-out from bottom left in mm; repeat to replace the custom list"),
      O("clear_exclusions", "bool", "Clear extra user keep-outs. Built-in exclusions remain."),
      O("assembled", "switch", "Keep relative positions of flat, coplanar printed parts"),
      O("single_color", "str", "#RRGGBB. Ignore design colors on printed plates only", either="colors"),
      O("design_colors", "bool", "Restore original colors on plates", either="colors"),
      O("color_limit", "int", "Maximum colors per plate, 1 for a single color, 0 for unlimited"),
      O("color", "list", "PART=#RRGGBB"),
      O("only", "words", "Print these part IDs, or 'all'. Keeps full CAD and BOM."),
      O("reset", "bool", "Start from design defaults"),
      O("changes", "str", "A changes.json from the viewer to apply, or one line on what changed, kept for `history`", note="note")),
    C("verify", "Reopen the published files and compare them with the design",
      "Reopen exported STEP/STL/3MF files, verify locked reference SHA-256 and keepout invariants, and optionally run a declarative DFM process audit.",
      PROJECT, P("version", "str", "Optional version ID (e.g. 'v001')."),
      P("process", "str", "Optional DFM process profile (e.g. jlc3dp_8001_clear, jlc3dp_tpu95a, jlc3dp_pa12_sls, cnc_al6061, or path to profile JSON)."),
      run="pipeline:verify"),
    C("render", "Render a studio PNG of the latest build (Bob / Blender Cycles GPU with automatic Sculta fallback)",
      "Render a photorealistic studio PNG of the newest built version using Bob (~1.5 MB path tracer, Metal/CPU) or "
      "local Blender Cycles (Metal/OptiX/CUDA/HIP/CPU auto-detect) with physical optical materials from materials.py "
      "(clear 8001 SLA refraction & volume absorption, matte fine-grain TPU 95A, frosted TPU, SLS PA12, anodized Al 6061). "
      "Automatically falls back to Sculta (with honest limitations + install recommendation) when neither ray tracer is installed or --fast is set.",
      PROJECT,
      P("shot", ("iso", "front", "rear", "closeup", "exploded", "lineup"),
        "Studio shot preset (default {default}). lineup renders colorway variants side-by-side if --material has commas, else a 3-angle sheet.",
        default="iso"),
      P("backend", ("auto", "bob", "blender", "sculta"),
        "Render engine: auto prefers Bob, then Blender Cycles, else Sculta fallback (default {default}).", default="auto"),
      P("fast", "bool", "Use fast Sculta raster preview even if Bob or Blender is installed."),
      P("out", "path", "Optional output PNG path (default <project>/render_<shot>.png).", also=("-o",)),
      P("width", "int", "Image width in pixels (default {default}).", fill=1280, minimum=64, maximum=4096),
      P("height", "int", "Image height in pixels (default {default}).", fill=960, minimum=64, maximum=4096),
      P("samples", "int", "Path-tracing samples (default {default}).", fill=48, minimum=8, maximum=512),
      P("material", "list", "Override part material: PART=MAT[:#RRGGBB] or PART=M1,M2,M3 for --shot lineup.", arg="materials"),
      P("focus", "str", "Optional part ID to frame tightly (especially with --shot closeup)."),
      P("background", ("studio", "dark", "white"), "Studio cyclorama backdrop (default {default}).", default="studio"),
      P("transparent", "bool", "Transparent RGBA background (omits studio cyclorama)."),
      run="render:render"),
    C("promote", "Promote a Sculta/SDF mesh prototype to a parameterized CadQuery design.py in the same project",
      "Archive the approved Sculta or mesh prototype STL into inputs/promoted/ with SHA-256 and scaffold a parameterized "
      "CadQuery B-Rep design.py with a locked prototype ghost overlay in the same project and version timeline.",
      PROJECT,
      P("source", "str", "Prototype source: 'sculta', a version ID (e.g. 'v001'), or a .stl file path.", flag="--from"),
      P("part", "str", "Optional part ID to promote."),
      P("force", "bool", "Overwrite a hand-edited design.py (keeps a timestamped backup)."),
      run="sculta_bridge:promote_to_cadquery"),
    C("history", "List published versions", None, PROJECT, run="pipeline:summary"),
    C("restore", "Go back to a published version, or copy it to a new folder", None,
      PROJECT, P("version", flag="version", need=True), P("to", "path", "Copy it to this new folder")),
    C("inspect", "Measure a STEP, STL, OBJ, 3MF, SVG or DXF file", None,
      P("path", "path", flag="path", need=True), *CALIBRATE, run="imports:inspect_file"),
    C("printers", "List printers and their usable volume", None,
      P("query", flag="query", fill=""), P("groups", "bool", "Show families of similar models and their exact IDs"),
      P("full", "bool", "Show nozzles, keep-out areas and sources")),
    C("check-printers", "Test whether the last version fits other printers", None,
      PROJECT, P("all", "bool", "Use the extended catalogue")),
    C("import-printers", "Add the printers of a slicer on this computer", None,
      P("root", "path", "Its resources/profiles folder", flag="profiles", need=True),
      P("label", "str", "Where the data came from, for example 'OrcaSlicer 2.5.4'"), run="import_profiles:import_printers"),
    C("slice-check", "Slice the plates with a slicer on this computer, on request only", None,
      PROJECT, P("engine", ("orca", "bambu"), fill="orca"), P("binary", "path", need=True),
      P("profiles", "path", "Matching resources/profiles JSON directory", need=True, arg="root"),
      P("printer", "str", "Required core model id when testing a common layout", arg="key"), run="slicer:check"),
    C("selftest", "Test the installation in a temporary folder", None,
      P("full", "bool", "Also rebuild all demos and compare elasticity against reference cases"), run="selftest:run"),
    C("physics", "Run a MuJoCo physics test (drop, stability, push, mechanism, contact-trial)",
      "Run a real MuJoCo simulation ('Try it'): drop test, tilt/load stability test, push/tug test, or "
      "mode='mechanism', which drives the joints made from d.motion/d.driver (gears, slides, racks) by one of "
      "flick, torque or rpm. mode='contact-trial' sets rigid probes against the parts while the drive turns, optionally "
      "from several start angles, and reports contacts and which probes reach a target zone. A robot made with d.base and "
      "d.joint stands in its pose on its own motors (stability, push, drop), and `robot` tells whether it fell, how fast it "
      "recovered and how hard its motors work. Returns the verdict and metrics, writes try_physics.json and refreshes t3_preview.html. Read `scope` first: a metric listed in "
      "`scope.notEvaluated` was not computed, so its 0 is no result.",
      PROJECT,
      P("mode", ("drop", "stability", "push", "mechanism", "contact-trial"), default="drop"),
      P("height", "num", "Drop height in mm (for mode='drop', default {default}).", fill=40.0, arg="height_mm"),
      P("tilt", "num", "Surface tilt angle in degrees (for mode='stability').", fill=0.0, arg="tilt_deg"),
      P("force", "numbers[3]", "External force [Fx, Fy, Fz] in Newtons.", fill=[0.0, 0.0, 0.0], arg="force_n"),
      P("part", "str", "Optional target part ID for external force.", arg="target_part"),
      P("duration", "num", "Seconds (default 1.5, 3 for mechanism, 5 for a robot).", arg="duration_s"),
      P("friction", "num", "Sliding friction coefficient (default {default}).", fill=0.6),
      P("assembled", "bool", "Treat dynamic parts as one rigidly joined assembly."),
      P("torque", "num", "mechanism: constant torque on the driver in N·m (N if the driver slides).", arg="torque_nm"),
      P("rpm", "num", "mechanism: hold a rotating driver at this speed."),
      P("flick", "bool", "mechanism: one push on the driver. Default if neither torque nor rpm is given."),
      FREE_BASE("mechanism: let the base move instead of fixing it."),
      T("probe_shape", ("sphere", "box", "capsule"), "contact-trial: shape of the rigid probes (default {default}).", fill="sphere"),
      T("probe_size_mm", "numbers[1-3]", "contact-trial, in mm: sphere [diameter], box [edge] or [x, y, z], capsule [diameter] or "
        "[diameter, length]. Sphere/capsule values are diameters (not radii). Default [2].", flag="--probe-size", fill=[2.0]),
      T("probe_positions_mm", "rows[3]", "contact-trial: center [x, y, z] of each probe at the start in mm. Recommended: pass explicit "
        "positions outside CAD solids (omitting places one on the floor below the moving parts, which may intersect a base).",
        flag="--probe-pos"),
      T("probe_mass_g", "num", "contact-trial: mass of each probe in grams (default by its size at 1.1 g/cm³).", flag="--probe-mass"),
      T("probe_friction", "num", "contact-trial: friction of the probes (default {default}).", fill=0.35),
      T("target_zone_mm", "numbers[6]", "contact-trial: box [x1, y1, z1, x2, y2, z2] in mm that the probes should reach.", flag="--zone"),
      T("sweep_phases", "int", "contact-trial: repeat from this many start angles of the drive (default {default}, at most 48).", fill=1),
      T("travel_speed_mm_s", "num", "contact-trial: speed of the whole assembly (default {default}).", flag="--travel-speed", fill=0.0),
      T("travel_dir", "numbers[3]", "contact-trial: travel direction (default [1, 0, 0]).", fill=[1.0, 0.0, 0.0]),
      T("settle_speed_mm_s", "num", "contact-trial: a probe slower than this inside the zone counts as captured (default {default}).",
        flag="--settle-speed", fill=5.0),
      P("collision", ("auto", "sdf", "hull"), "Collision shape of the parts: sdf keeps holes and pockets, hull fills them, auto takes sdf "
        "only for concave parts. Default: auto for contact-trial, the collide= of each part for a robot, hull otherwise."),
      T("target_zone_part", "str", "contact-trial: part ID whose moving coordinate frame target_zone_mm belongs to (default: fixed in "
        "space).", flag="--zone-part"),
      T("probe_count", "int", "contact-trial: number of probes to scatter in probe_region_mm (1 to 64, default 8), in addition to "
        "probe_positions_mm."),
      T("probe_region_mm", "numbers[6]", "contact-trial: box [x1, y1, z1, x2, y2, z2] in mm in which the scattered probes get free places.",
        flag="--probe-region"),
      T("probe_seed", "int", "contact-trial: same seed, same scatter (default {default}).", fill=0),
      run="physics:simulate"),
    C("robot export", "Write robot.xml (MJCF), robot.urdf, meshes and contract.json for robot simulators",
      "Export the newest version as a robot for MuJoCo, MuJoCo Warp, MJX or ROS: robot.xml (MJCF, the model that T3 Build runs), "
      "robot.urdf, meshes/*.stl and contract.json with the motor and sensor ports, poses and hashes. Both files are compared in "
      "MuJoCo first, see `parity`. `losses` names everything that a format or target cannot express. Declare the robot in "
      "design.py with d.base, d.joint, d.fix, d.couple, d.pose and d.sensor. d.move works too, d.track does not.",
      PROJECT,
      P("out", "path", "Optional folder for the files (default <project>/robot).", arg="out_dir"),
      P("target", ("warp", "mjx-jax"), "Simulator (default {default}). mjx-jax replaces SDF shapes by hulls and motor models by "
        "position actuators.", default="warp"),
      run="robot:export_robot", cad=True),
    C("video", "Film the design in motion as an MP4: trajectory replay, physics, robot or mechanism",
      "Render an H.264 .mp4 of the design in motion, with its part colors, light and a floor, and without a browser. "
      "source='auto' replays external_trajectory.json if there is one, else the last t3build_physics run of this version "
      "(contact-trial probes included), else it simulates: a robot stands, takes a push and goes through its d.pose(...), a mechanism "
      "is driven, loose parts drop. 'robot' always simulates the robot. The answer says what was filmed. Needs ffmpeg. "
      "Show the file in the reply with the markdown in `show`.",
      PROJECT,
      P("source", ("auto", "physics", "trajectory", "robot"), "What to film (default {default}).", default="auto"),
      P("out", "path", "Optional .mp4 file (default <project>/simulation.mp4)."),
      P("seconds", "num", "Length. Default: all of a recording (at most 120), 6 for a simulation."),
      P("fps", "int", "Pictures per second, 1 to 120 (default {default}).", fill=30),
      P("width", "int", "Pixels, 64 to 3840 (default {default}).", fill=960),
      P("height", "int", "Pixels, 64 to 2160 (default {default}).", fill=640),
      P("view", ("iso", "front", "side", "top", "orbit"), "Camera, framed around the whole motion. orbit turns once around the model "
        "(default {default}).", default="iso"),
      run="video:export_video", cad=True),
    C("section", "Export a 2D cross-section with joint axes and part transforms as JSON or SVG",
      "Cut the assembly with a plane and export closed 2D outlines, joint axes, pivots and part transforms in mm as "
      "JSON, optionally also as SVG, for drawings and external solvers. The answer sums up each part; the points of "
      "the outlines are in the file `output`.",
      PROJECT,
      P("plane", ("XY", "YZ", "XZ"), default="XY"),
      P("offset_mm", "num", "Shift of the plane along its normal (default {default}).", flag="--offset", fill=0.0),
      P("normal", "numbers[3]", "Normal of any other plane, instead of plane."),
      P("origin_mm", "numbers[3]", "Point on the plane (default [0, 0, 0]).", flag="--origin"),
      P("parts", "list", "Cut only these part IDs.", flag="--part", arg="part_ids"),
      P("include_reference", "bool", "Also cut reference parts."),
      P("include_keepouts", "switch", "Include 3D keepout volumes in the section (default true).", default=True),
      P("output", "path", "Optional JSON file path (default <project>/section.json).", also=("-o",)),
      P("svg_output", "path", "Optional SVG file path.", flag="--svg"),
      run="section:export_section"),
    C("trajectory", "Import an external solver trajectory JSON for 3D replay in Studio",
      "Import the motion that an external solver computed (C++, Python, DEM, multibody or any other) for 3D replay in "
      "Studio. The JSON file has poses of parts by ID and optional markers for each frame. `Try it` then offers "
      "`External replay` under the badge `External calculation`, so that nobody takes it for a MuJoCo result.",
      PROJECT, P("file", "path", "Trajectory JSON file.", need=True), P("source", "str", "Name of the solver, shown during the replay."),
      P("notes", "str", "Assumptions and limits of the calculation, shown in Scope."), run="trajectory:import_trajectory"),
    C("live-physics", "Same as studio --tab try, with loose parts unless --assembled: turn, grab, drop, tilt in MuJoCo 4.2",
      "Same as t3build_studio with tab='try': real-time interactive MuJoCo 4.2.0 physics in the Studio. "
      "Users turn the mechanism or grab, lift, tug, drop and tilt CAD parts with the mouse in real time "
      "(open the returned `url` in T3 Code's preview_open).",
      PROJECT, PORT(fill=0), P("assembled", "bool", BONDED), STUDIO_MODE(), FREE_BASE(FREE),
      P("no_browser", "bool", "Default true for T3 Code.", help="Do not open a browser"),
      P("stop", "bool", "Set true to stop the Studio server.", help=STOP), O("tab", TABS, fill="try"), no_browser=True),
    C("studio", "Open the full-viewport T3 Build Studio (Editor/Try it/FEA/Build it/PCB/Circuit/Firmware/Sculta)",
      "Start or stop the full-viewport T3 Build 3D Studio server (Editor / Try it / "
      "Stress FEA / Build it / PCB / Circuit / Firmware / Sculta tabs, Following Agent banner, parameter sliders, Pin-to-Edit notes, "
      "and 1-click downloads). Works live from Step 1 (even before `build`) and refreshes t3_preview.html. "
      "Execute every item in the returned `show` list: open `url` in T3 Code's preview_open (leave tab open) AND render `inlineHtml` "
      "via html_preview + html_render.",
      PROJECT, P("tab", TABS), PORT(fill=0),
      P("no_browser", "bool", "Default true for T3 Code.", help="Do not open a browser"), P("stop", "bool", help=STOP),
      STUDIO_MODE(mcp=False), O("assembled", "bool", BONDED, fill=True), FREE_BASE(FREE, mcp=False), no_browser=True),
    C("preview-html", "Export a compact interactive 3D HTML viewer for T3 Code html_render",
      "Generate a compact, self-contained interactive 3D WebGL 2 HTML file (Design + Stress FEA + MuJoCo Physics) "
      "ready to display inline in T3 Code via html_preview and html_render. ALWAYS call this and render it inline in chat after building.",
      PROJECT, P("output", "path", "Optional output HTML file path.", also=("-o",)), run="t3_preview:export_preview"),
    C("look", "Save a picture of the last step to check the shape (--view, --part, --plates, --all)",
      "Save a PNG of what the last step or build made, to check the shape yourself. Needs no browser and no running Studio.",
      PROJECT, P("view", ("iso", "front", "back", "left", "right", "top", "bottom"), fill="iso"),
      P("part", "str", "Show only this part ID."), P("plates", "bool", "Show the print plates of the newest version."),
      P("all", "bool", "Include reference parts completely in the camera frame.", arg="everything"), run="look:look"),
    C("notes", "Read new notes and slider changes from the Studio",
      "Read unread Pin-to-Edit notes and slider changes left by the user in the Studio.",
      PROJECT, P("all", "bool", help="Include notes that were read before"),
      P("wait", "num", "Optional seconds to wait for a new note.", fill=0.0)),
    C("reply", "Mark a note as done and answer it", "Mark a Pin-to-Edit note as done and post a reply.",
      PROJECT, P("note", flag="note", need=True), P("text", flag="text", need=True)),
    C("status", "Studio address, last run and unread notes",
      "Check Studio URL, engine status, last run result, and unread notes.", PROJECT),
    C("close", "Close the Studio server. The project stays", "Stop the Studio server of a project.", PROJECT),
    C("easyeda status", "Is EasyEDA Pro connected? Starts nothing",
      "Is EasyEDA Pro connected, and which windows are open? Never starts anything.",
      P("project", "path", flag="project", arg=None), run="easyeda:status"),
    C("easyeda pull", "Read the board that is open in EasyEDA Pro",
      "Read the board open in EasyEDA Pro into pcb_spec.json: outline, mounting holes, component heights and "
      "connectors. Without a connection it answers ok:false with the file import to use instead.",
      PROJECT, P("window", "str", "Window ID, needed when several are open."),
      P("start_bridge", "bool", "Start the local bridge if it is not running.", arg="start"),
      P("enclosure", "bool", "Also write design.py with a two-part enclosure.", arg="scaffold"), run="easyeda:pull"),
    C("easyeda import", "Read a saved board: .epro, .epro2, EasyEDA Std JSON, .kicad_pcb, STEP",
      "Read a saved board into pcb_spec.json: EasyEDA Pro .epro/.epro2, EasyEDA Std JSON, KiCad .kicad_pcb or STEP. "
      "Read the warnings, since unknown component heights are assumed.",
      PROJECT, P("file", "path", "Board file. It is only read.", need=True), P("board", "str", "Board name if the file holds several."),
      P("thickness", "num", "Board thickness in mm if the file has none."),
      P("enclosure", "bool", "Also write design.py with a two-part enclosure."), run="easyeda:import_board"),
    C("easyeda enclosure", "Write design.py with a two-part case",
      "Write design.py from pcb_spec.json: shell_bottom, shell_top, bosses and connector openings.",
      PROJECT, P("lid", ("auto", "screw", "snap"), default="auto"),
      P("force", "bool", "Replace an existing design.py and keep a backup."), run="easyeda:scaffold_enclosure"),
    C("easyeda export-outline", "Write the board outline as DXF, JSON and script for EasyEDA",
      "Write the board outline and holes as DXF, JSON and an EasyEDA script. Set push or replace only when the "
      "person asked in the chat to change the open board. Never saves the EasyEDA document.",
      PROJECT, P("part", "str", "Part that has the board shape (default pcb)."),
      P("out", "path", "Output folder (default <project>/easyeda).", arg="out_dir"),
      P("push", "bool", "Draw the outline into the open board."),
      P("replace", "bool", "With push: remove the outline that is there."), P("window"), run="easyeda:export_outline"),
    C("sculta status", "Where Sculta is and which version", "Is the Sculta modelling engine installed, and which version?",
      run="sculta_bridge:status"),
    C("sculta eval", "Evaluate a Sculta script into a project",
      "Evaluate a Sculta script (give script or code) into the project: watertight meshes in inputs/, a 4-view "
      "sculta_preview.png and a design.py that loads them, ready for t3build_build. Start scripts with units(\"mm\").",
      PROJECT, P("script", "path", "Path of a .sculta file.", either="source"), P("code", "str", "Sculta source text.", either="source"),
      P("title"), P("scale", "num", "Uniform scale (default {default}).", fill=1.0),
      P("force", "bool", "Replace a design.py made by hand and keep a backup."), run="sculta_bridge:eval_to_project"),
    C("sculta render", "PNG preview of the latest build",
      "Render the latest built version to a PNG with Sculta, by default from four sides.",
      PROJECT, P("out", "path", "PNG path (default <project>/sculta_quad.png)."), P("size", "int", default=1024, minimum=64, maximum=4096),
      P("view", ("quad", "front", "back", "right", "left", "top", "iso"), default="quad"), run="sculta_bridge:render_quad"),
    C("sculta draw", "SVG blueprint of the latest build, in mm",
      "Draw a dimensioned 2D SVG blueprint of the latest built version, in mm.",
      PROJECT, P("out", "path", "SVG path (default <project>/sculta_blueprint.svg)."), P("part", "str", "Draw only this part."),
      run="sculta_bridge:draw_blueprint"),
    C("sculta convert", "Export the latest build to other formats",
      "Export the latest built version to glb gltf obj stl 3mf ply off usda usdz dae amf x3d wrl vox dxf step stp "
      "svg png blend fbx. STEP is the exact CAD file of the build.",
      PROJECT, P("to", "csv", "Format, or several separated by commas.", also=("--format",), arg="formats", need=True),
      P("part", "str", "Export only this part."), P("out", "path", "Output folder (default <project>/exports).", arg="out_dir"),
      run="sculta_bridge:convert_model"),
    C("circuit status", "Check ngspice availability and last simulation",
      "Check ngspice SPICE simulator availability, motor presets, and last circuit simulation result.",
      ANY_PROJECT, run="circuit:status"),
    C("circuit simulate", "Run real SPICE PWM motor driver transient simulation",
      "Run a real ngspice SPICE transient simulation of a PWM MOSFET DC motor driver circuit (supply voltage, PWM duty, "
      "real motor preset, mechanical load torque, flyback diode). Returns voltage/current waveforms, safety checks, "
      "and coupled steady-state RPM & torque for MuJoCo 4.2.",
      PROJECT, P("preset", ("n20_6v", "dc130_5v", "ga370_12v"), default="n20_6v"),
      P("supply_v", "num", help="Default: the rated voltage of the motor"),
      P("pwm_duty", "num", "PWM duty cycle 0-100%.", fill=75.0),
      P("pwm_freq", "num", "PWM frequency in Hz.", fill=2000.0, arg="pwm_freq_hz"),
      P("load_torque", "num", "Mechanical load torque in mN·m.", fill=18.0, arg="load_torque_mnm"),
      P("current_limit", "num", "Supply current limit in mA.", fill=1500.0, arg="current_limit_ma"),
      P("duration_ms", "num", "Simulation duration in milliseconds.", fill=12.0),
      P("no_diode", "bool", "Omit flyback Schottky diode to test inductive kickback.", inverts="flyback_diode"),
      run="circuit:simulate_motor_driver"),
    C("circuit from-pcb", "Simulate the SPICE power tree of the project's board",
      "Auto-synthesize and simulate a real ngspice SPICE power-tree netlist from the project's imported EasyEDA/KiCad "
      "board (pcb_spec.json): verifies the supply and 3.3V rails, inrush, and thermal loss. `order` says whether the "
      "board may be ordered; only a run with neither option decides about it.",
      PROJECT, P("supply_v", "num", "Leave out to use the voltage that the board's own rails are named after."),
      P("load_duty", "num", default=65.0), run="circuit:check_board"),
    C("circuit netlist", "Run a custom .cir SPICE netlist file", None,
      PROJECT, P("file", "path", need=True), P("probes", "list", flag="--probe"), run="circuit:simulate_netlist_file"),
    C("circuit gadget", "Simulate the 3.3 V rail of the virtual gadget under its loads", None,
      PROJECT, P("supply_v", "num", fill=5.0), P("backlight_pct", "num", fill=60.0), P("led_on", "bool", fill=True),
      P("led_r_ohm", "num", fill=330.0), P("wifi_tx", "bool"), P("speaker_pct", "num", fill=0.0),
      P("motor_duty_pct", "num", fill=0.0), P("btn_pressed", "bool"), run="circuit:simulate_gadget_electrical"),
    C("pcb status", "Check t3-pcb engine and list PCB templates",
      "Check Pure-Rust Code-to-PCB generator (t3-pcb) availability, board templates, and generated JLCPCB/KiCad files.",
      ANY_PROJECT, run="pcb_gen:report"),
    C("pcb generate", "Generate autorouted PCB (Gerbers, JLCPCB BOM/CPL, KiCad, SVG, SPICE, enclosure)",
      "1-prompt Pure-Rust Code-to-PCB manufacturing pipeline (t3-pcb, zero Node.js): compiles a template or JSON board spec "
      "into autorouted JLCPCB Gerbers (gerbers.zip), BOM CSV (with LCSC parts), Pick-and-Place CPL CSV, "
      "jlcpcb_order_pack.zip, real KiCad .kicad_pcb/.kicad_sch/.kicad_pro, PCB & schematic SVGs, ngspice power simulation, "
      "and auto-fitted CadQuery enclosure design.py.",
      PROJECT,
      # No fill: a board that was imported is not replaced by the promised template unless somebody names one.
      P("template", ("pwm_motor_controller", "sensor_breakout", "smart_pocket_gadget", "imu_servo_controller"),
        default="pwm_motor_controller", fill=None, help="Board template (default: pwm_motor_controller)"),
      P("spec_file", "path", "Optional path to a custom board_spec.json.", also=("--board-file",), arg="board_file"),
      P("no_enclosure", "bool", help="Do not scaffold CadQuery enclosure", inverts="enclosure"),
      P("no_simulate", "bool", help="Skip ngspice power-tree simulation", inverts="simulate"),
      P("force", "bool", "Overwrite existing design.py with auto-generated enclosure.", arg="force_enclosure",
        help="Allow replacing an imported board and existing enclosure design.py"), run="pcb_gen:generate_pcb"),
    C("firmware status", "Compiler, saved code and whether it is flashed",
      "Check C/Arduino (clang/gcc) and Rust (rustc) firmware HIL compiler availability and current flashed firmware status.",
      ANY_PROJECT, run="firmware:status"),
    C("firmware flash", "Compile inputs/firmware.c or firmware.rs (or --file) and start it",
      "Compile real C/Arduino (clang) or zero-dependency Rust (rustc) firmware and flash it onto the virtual 3D gadget MCU "
      "(touchscreen + buttons + LEDs + PWM).",
      PROJECT, P("file", "path", "Optional path to a .c, .ino, or .rs firmware file."),
      P("lang", ("auto", "c", "rust"), "Firmware language (auto, c, or rust).", default="auto", arg="language"),
      run="firmware:flash_once"),
    C("firmware step", "Boot the flashed firmware, then run ticks with the given input",
      "Step the flashed 3D gadget firmware with optional button press, touchscreen (x,y) tap, encoder delta, reset, or "
      "brownout voltage and return live screen + GPIO state.",
      PROJECT,
      P("btn", "list", "Optional button ID or list of button IDs to press (btn_a, btn_b, btn_action).",
        among=("btn_a", "btn_b", "btn_action"), arg="buttons"),
      P("touch", "numbers[2]", "[x, y] pixel coordinates on 240x160 touchscreen."),
      P("encoder", "int", "Optional rotary encoder delta ticks.", fill=0, arg="encoder_delta"),
      P("ticks", "int", "Number of loop ticks to advance.", fill=1),
      P("dt_ms", "num", "Elapsed milliseconds per step.", fill=60.0), P("reset", "bool", "Trigger MCU reset."),
      P("v3v3", "num", "Simulated 3.3V rail voltage.", fill=3.28), P("total_ma", "num", "Simulated total current in mA.", fill=95.0),
      P("brownout", "bool", "Trigger 3.3V brownout reboot."), O("png", "path", "Save the screen here instead of printing it"),
      run="firmware:run_ticks"),
    C("report", "Draft a sanitized GitHub issue about T3 Build. Sends nothing without --submit",
      "Prepare a sanitized GitHub issue draft (default submit=false) for bugs, missing features, or physics/PCB "
      "limitations in T3 Build. ALWAYS call with submit=false first, show the draft to the user, and ONLY pass "
      "submit=true after explicit user confirmation.",
      P("project", "path", "Optional project folder. Adds its last error, physics scope and board state.", flag="project"),
      P("title", "str", "Issue title, up to 200 characters.", need=True),
      P("summary", "str", "What happened or is missing, and what was expected.", need=True),
      P("kind", ("bug", "feature", "feedback"), default="bug"),
      P("repro", "str", "Steps that lead to the problem."),
      P("include_design", "bool", "Add design.py (up to 8 KB). Ask the user first."),
      P("include_board", "bool", "Add the board spec (up to 8 KB). Ask the user first."),
      P("labels", "list", "GitHub labels.", flag="--label"),
      P("repo", "str", "OWNER/REPO (default: the T3 Build repository)."),
      P("submit", "bool", "Create the issue with gh. Only after the user approved the draft.", default=False),
      P("output", "path", "Draft file (default: issue_draft.md in the project).", also=("-o",)), run="report:draft_report"),
    # Without a help text these stay out of the list. The skill calls them itself.
    C("warm", None, None),
    C("serve-studio", None, None, PROJECT, PORT(fill=0), STUDIO_MODE(), P("assembled", "bool"), FREE_BASE(FREE),
      run="studio_server:serve_studio"),
]  # fmt: skip
BY_WORDS = {c.words: c for c in COMMANDS}
BY_TOOL = {c.tool: c for c in COMMANDS if c.doc}


def default(words, name):
    return next(p.default for p in BY_WORDS[words].params if p.name == name)


def of(args):
    return BY_WORDS[" ".join(word for word in (args.command, getattr(args, "sub", None)) if word)]


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise SystemExit(f"{self.format_usage()}{self.prog}: error: {message}")


def _version_text() -> str:
    init = Path(__file__).resolve().parent / "open3dbuilds" / "__init__.py"
    match = re.search(r'__version__\s*=\s*["\']([^"\']+)["\']', init.read_text(encoding="utf-8")) if init.is_file() else None
    return f"t3build {match.group(1) if match else 'unknown'}"


def parse(argv, about=None):
    parser = Parser(prog="t3build", description=about, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("-V", "--version", action="version", version=_version_text())
    top, parsers = parser.add_subparsers(dest="command", required=True, metavar="COMMAND"), {}
    for command in COMMANDS:
        first, _, second = command.words.partition(" ")
        if second and first not in parsers:
            made = top.add_parser(first, help=GROUPS[first], description=GROUPS[first])
            parsers[first] = made.add_subparsers(dest="sub", required=True, metavar="COMMAND")
        home, told = parsers[first] if second else top, {"help": command.help, "description": command.help} if command.help else {}
        parsers[command.words] = made = home.add_parser(second or first, **told)
        places = {}
        for p in command.params:
            if p.either and p.either not in places:
                places[p.either] = made.add_mutually_exclusive_group()
            if p.group and p.group not in places:
                places[p.group] = made.add_argument_group(p.group, GROUPS[p.group])
            p.add(places.get(p.either or p.group, made))
    args = parser.parse_args(argv)
    command = of(args)
    for p in command.params:
        given = getattr(args, p.dest)
        problem = p.problem(given)
        if p.note:
            try:
                file, words = p.file_or_words(given)
            except ValueError as exc:
                problem = str(exc)
            else:
                setattr(args, p.dest, file)
                setattr(args, p.note, words)
        if problem:
            parsers[command.words].error(f"argument {p.flag}: {problem}")
    return args


def run(argv):
    args = parse(argv)
    return of(args).call(args)
