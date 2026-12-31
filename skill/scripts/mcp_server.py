#!/usr/bin/env python3
"""Zero-dependency stdio MCP server exposing T3 Build (Design it · Try it · Build it) to T3 Code."""

import json
import subprocess
import sys
from pathlib import Path

from open3dbuilds import __version__ as _VERSION

CLI = Path(__file__).resolve().parent / "cli.py"
SERVER_INFO = {"name": "t3-build", "version": _VERSION}
PROTOCOL_VERSION = "2024-11-05"

TOOLS = [
    {
        "name": "t3build_open",
        "description": (
            "Initialize a live T3 Build project session (.live/ log for Following Agent status & Pin-to-Edit notes). "
            "Do NOT pass the legacy white `canvas` URL to T3 Code's preview_open — instead, as soon as your first-draft "
            "design.py is written, run t3build_step and t3build_studio and open the dark T3 Build Studio `url` in "
            "preview_open (leave open) plus `inlineHtml` via html_preview + html_render."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string", "description": "Absolute or workspace-relative project folder."},
                "title": {"type": "string", "description": "Design title in the user's language."},
                "lang": {"type": "string", "enum": ["ja", "en", "zh"]},
                "port": {"type": "integer", "description": "Optional fixed port (default: auto)."},
                "no_browser": {"type": "boolean", "description": "Do not launch external browser (default true for T3 Code)."},
                "fresh": {"type": "boolean"},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_plan",
        "description": "Display the design plan, bounding envelope (mm), and planned parts on the live canvas.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "title": {"type": "string"},
                "summary": {"type": "string"},
                "size": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 3,
                    "maxItems": 3,
                    "description": "Rough [X, Y, Z] size in mm.",
                },
                "parts": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "List of 'id=Label' entries.",
                },
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_step",
        "description": (
            "Evaluate live design.py, check overlaps/notes, and immediately refresh t3_preview.html from the live design. "
            "Returns `inlineHtml` and `show` — render `inlineHtml` inline in chat via html_preview + html_render, "
            "and start t3build_studio to open the dark T3 Build Studio in preview_open from Step 1."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "say": {"type": "string", "description": "Short explanation of this step."},
                "next": {"type": "string", "description": "What you will work on next."},
                "set": {"type": "array", "items": {"type": "string"}, "description": "Optional KEY=NUMBER overrides."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_try",
        "description": "Dry-run design.py (optionally testing slider --limits) without modifying the canvas.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "limits": {"type": "boolean"},
                "set": {"type": "array", "items": {"type": "string"}},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_build",
        "description": (
            "Publish a complete version (versions/vNNN/): runs motion & FEA stress checks (d.stress), "
            "arranges print plates, and exports 3MF, STL, STEP, BOM, make.md, and offline Studio index.html. "
            "REQUIRED after build: always show the 3D GUI automatically — start t3build_studio and open its "
            "url in T3 Code's sidebar via preview_open (keep tab open for the user), AND run t3build_preview_html "
            "+ html_preview + html_render to show the interactive 3D card inline in chat."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "printer": {"type": "string", "description": "Optional printer ID (e.g. 'p1s', 'a1_mini', 'mk4s')."},
                "set": {"type": "array", "items": {"type": "string"}},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_verify",
        "description": "Reopen exported STEP/STL/3MF files and verify integrity against the design.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "version": {"type": "string", "description": "Optional version ID (e.g. 'v001')."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_physics",
        "description": (
            "Run a real MuJoCo simulation ('Try it'): drop test, tilt/load stability test, push/tug test, or "
            "mode='mechanism', which drives the joints made from d.motion/d.driver (gears, slides, racks) by one of "
            "flick, torque or rpm. mode='contact-trial' sets rigid probes against the parts while the drive turns, optionally "
            "from several start angles, and reports contacts and which probes reach a target zone. Returns the verdict and "
            "metrics, writes try_physics.json and refreshes t3_preview.html. Read `scope` first: a metric listed in "
            "`scope.notEvaluated` was not computed, so its 0 is no result."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "mode": {"type": "string", "enum": ["drop", "stability", "push", "mechanism", "contact-trial"], "default": "drop"},
                "height": {"type": "number", "description": "Drop height in mm (for mode='drop', default 40)."},
                "tilt": {"type": "number", "description": "Surface tilt angle in degrees (for mode='stability')."},
                "force": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 3,
                    "maxItems": 3,
                    "description": "External force [Fx, Fy, Fz] in Newtons.",
                },
                "part": {"type": "string", "description": "Optional target part ID for external force."},
                "duration": {"type": "number", "description": "Seconds (default 1.5, or 3 for mechanism)."},
                "friction": {"type": "number", "description": "Sliding friction coefficient (default 0.6)."},
                "assembled": {"type": "boolean", "description": "Treat dynamic parts as one rigidly joined assembly."},
                "torque": {
                    "type": "number",
                    "description": "mechanism: constant torque on the driver in N·m (N if the driver slides).",
                },
                "rpm": {"type": "number", "description": "mechanism: hold a rotating driver at this speed."},
                "flick": {
                    "type": "boolean",
                    "description": "mechanism: one push on the driver. Default if neither torque nor rpm is given.",
                },
                "free_base": {"type": "boolean", "description": "mechanism: let the base move instead of fixing it."},
                "probe_shape": {
                    "type": "string",
                    "enum": ["sphere", "box", "capsule"],
                    "description": "contact-trial: shape of the rigid probes (default sphere).",
                },
                "probe_size_mm": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 1,
                    "maxItems": 3,
                    "description": "contact-trial, in mm: sphere [diameter], box [edge] or [x, y, z], capsule [diameter] or [diameter, length]. Default [2].",
                },
                "probe_positions_mm": {
                    "type": "array",
                    "items": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                    "description": "contact-trial: center [x, y, z] of each probe at the start in mm. Recommended: pass explicit positions outside CAD solids (omitting places one on the floor below the moving parts, which may intersect a base).",
                },
                "probe_mass_g": {"type": "number", "description": "contact-trial: mass of each probe in grams (default by its size at 1.1 g/cm³)."},
                "probe_friction": {"type": "number", "description": "contact-trial: friction of the probes (default 0.35)."},
                "target_zone_mm": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 6,
                    "maxItems": 6,
                    "description": "contact-trial: box [x1, y1, z1, x2, y2, z2] in mm that the probes should reach.",
                },
                "sweep_phases": {
                    "type": "integer",
                    "description": "contact-trial: repeat from this many start angles of the drive (default 1, at most 48).",
                },
                "travel_speed_mm_s": {"type": "number", "description": "contact-trial: speed of the whole assembly (default 0)."},
                "travel_dir": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 3,
                    "maxItems": 3,
                    "description": "contact-trial: travel direction (default [1, 0, 0]).",
                },
                "settle_speed_mm_s": {
                    "type": "number",
                    "description": "contact-trial: a probe slower than this inside the zone counts as captured (default 5).",
                },
                "collision": {
                    "type": "string",
                    "enum": ["auto", "sdf", "hull"],
                    "description": (
                        "Collision shape of the parts: sdf keeps holes and pockets, hull fills them, auto takes sdf only for "
                        "concave parts. Default: auto for contact-trial, hull for the other modes."
                    ),
                },
                "target_zone_part": {
                    "type": "string",
                    "description": "contact-trial: part ID whose moving coordinate frame target_zone_mm belongs to (default: fixed in space).",
                },
                "probe_count": {
                    "type": "integer",
                    "description": "contact-trial: number of probes to scatter in probe_region_mm (1 to 64, default 8), in addition to probe_positions_mm.",
                },
                "probe_region_mm": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 6,
                    "maxItems": 6,
                    "description": "contact-trial: box [x1, y1, z1, x2, y2, z2] in mm in which the scattered probes get free places.",
                },
                "probe_seed": {"type": "integer", "description": "contact-trial: same seed, same scatter (default 0)."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_section",
        "description": (
            "Cut the assembly with a plane and export closed 2D outlines, joint axes, pivots and part transforms in mm "
            "as JSON, optionally also as SVG, for drawings and external solvers. The answer sums up each part; the points of "
            "the outlines are in the file `output`."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "plane": {"type": "string", "enum": ["XY", "YZ", "XZ"], "default": "XY"},
                "offset_mm": {"type": "number", "description": "Shift of the plane along its normal (default 0)."},
                "normal": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 3,
                    "maxItems": 3,
                    "description": "Normal of any other plane, instead of plane.",
                },
                "origin_mm": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 3,
                    "maxItems": 3,
                    "description": "Point on the plane (default [0, 0, 0]).",
                },
                "parts": {"type": "array", "items": {"type": "string"}, "description": "Cut only these part IDs."},
                "include_reference": {"type": "boolean", "description": "Also cut reference parts."},
                "output": {"type": "string", "description": "Optional JSON file path (default <project>/section.json)."},
                "svg_output": {"type": "string", "description": "Optional SVG file path."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_trajectory",
        "description": (
            "Import the motion that an external solver computed (C++, Python, DEM, multibody or any other) for 3D replay in "
            "Studio. The JSON file has poses of parts by ID and optional markers for each frame. `Try it` then offers "
            "`External replay` under the badge `External calculation`, so that nobody takes it for a MuJoCo result."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "file": {"type": "string", "description": "Trajectory JSON file."},
                "source": {"type": "string", "description": "Name of the solver, shown during the replay."},
                "notes": {"type": "string", "description": "Assumptions and limits of the calculation, shown in Scope."},
            },
            "required": ["project", "file"],
        },
    },
    {
        "name": "t3build_live_physics",
        "description": (
            "Start or stop a real-time interactive MuJoCo 4.2.0 physics server on a local HTTP port. "
            "Users turn the mechanism or grab, lift, tug, drop and tilt CAD parts with the mouse in real time "
            "(pass the returned port to T3 Code's preview_open)."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "port": {"type": "integer"},
                "assembled": {"type": "boolean"},
                "mode": {
                    "type": "string",
                    "enum": ["auto", "mechanism", "free"],
                    "default": "auto",
                    "description": "auto = mechanism if the design has one, otherwise free parts.",
                },
                "free_base": {"type": "boolean", "description": "Let the base of the mechanism move too."},
                "no_browser": {"type": "boolean", "description": "Default true for T3 Code."},
                "stop": {"type": "boolean", "description": "Set true to stop the running live physics server."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_studio",
        "description": (
            "Start or stop the full-viewport dark T3 Build 3D Studio server (Editor / Try it / "
            "Stress FEA / Build it / PCB / Circuit / Firmware / Sculta tabs, Following Agent banner, Pin-to-Edit notes, and 1-click downloads). "
            "Works live from Step 1 (even before `build`) and refreshes t3_preview.html. "
            "Execute every item in the returned `show` list: open `url` in T3 Code's preview_open (leave tab open) AND render `inlineHtml` via html_preview + html_render."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "port": {"type": "integer"},
                "no_browser": {"type": "boolean", "description": "Default true for T3 Code."},
                "stop": {"type": "boolean"},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_preview_html",
        "description": (
            "Generate a compact, self-contained interactive 3D WebGL 2 HTML file (Design + Stress FEA + MuJoCo Physics) "
            "ready to display inline in T3 Code via html_preview and html_render. ALWAYS call this and render it inline in chat after building."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "output": {"type": "string", "description": "Optional output HTML file path."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_look",
        "description": "Capture a screenshot from the open live canvas for visual inspection.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "view": {"type": "string", "enum": ["iso", "front", "back", "left", "right", "top", "bottom"]},
                "part": {"type": "string"},
                "plates": {"type": "boolean"},
                "all": {"type": "boolean", "description": "Include reference parts completely in the camera frame."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_notes",
        "description": "Read unread Pin-to-Edit notes and slider changes left by the user on the 3D canvas.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "all": {"type": "boolean"},
                "wait": {"type": "number", "description": "Optional seconds to wait for a new note."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_reply",
        "description": "Mark a canvas Pin-to-Edit note as done and post a reply.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "note": {"type": "string"},
                "text": {"type": "string"},
            },
            "required": ["project", "note", "text"],
        },
    },
    {
        "name": "t3build_status",
        "description": "Check live canvas URL, engine status, last run result, and unread notes.",
        "inputSchema": {
            "type": "object",
            "properties": {"project": {"type": "string"}},
            "required": ["project"],
        },
    },
    {
        "name": "t3build_close",
        "description": "Stop the live canvas server for a project.",
        "inputSchema": {
            "type": "object",
            "properties": {"project": {"type": "string"}},
            "required": ["project"],
        },
    },
    {
        "name": "t3build_easyeda_status",
        "description": "Is EasyEDA Pro connected, and which windows are open? Never starts anything.",
        "inputSchema": {"type": "object", "properties": {"project": {"type": "string"}}},
    },
    {
        "name": "t3build_easyeda_pull",
        "description": (
            "Read the board open in EasyEDA Pro into pcb_spec.json: outline, mounting holes, component heights and "
            "connectors. Without a connection it answers ok:false with the file import to use instead."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "window": {"type": "string", "description": "Window ID, needed when several are open."},
                "start_bridge": {"type": "boolean", "description": "Start the local bridge if it is not running."},
                "enclosure": {"type": "boolean", "description": "Also write design.py with a two-part enclosure."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_easyeda_import",
        "description": (
            "Read a saved board into pcb_spec.json: EasyEDA Pro .epro/.epro2, EasyEDA Std JSON, KiCad .kicad_pcb "
            "or STEP. Read the warnings, since unknown component heights are assumed."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "file": {"type": "string", "description": "Board file. It is only read."},
                "board": {"type": "string", "description": "Board name if the file holds several."},
                "thickness": {"type": "number", "description": "Board thickness in mm if the file has none."},
                "enclosure": {"type": "boolean", "description": "Also write design.py with a two-part enclosure."},
            },
            "required": ["project", "file"],
        },
    },
    {
        "name": "t3build_easyeda_enclosure",
        "description": "Write design.py from pcb_spec.json: shell_bottom, shell_top, bosses and connector openings.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "lid": {"type": "string", "enum": ["auto", "screw", "snap"], "default": "auto"},
                "force": {"type": "boolean", "description": "Replace an existing design.py and keep a backup."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_easyeda_export_outline",
        "description": (
            "Write the board outline and holes as DXF, JSON and an EasyEDA script. Set push or replace only when the "
            "person asked in the chat to change the open board. Never saves the EasyEDA document."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "part": {"type": "string", "description": "Part that has the board shape (default pcb)."},
                "out": {"type": "string", "description": "Output folder (default <project>/easyeda)."},
                "push": {"type": "boolean", "description": "Draw the outline into the open board."},
                "replace": {"type": "boolean", "description": "With push: remove the outline that is there."},
                "window": {"type": "string"},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_sculta_status",
        "description": "Is the Sculta modelling engine installed, and which version?",
        "inputSchema": {"type": "object", "properties": {}},
    },
    {
        "name": "t3build_sculta_eval",
        "description": (
            "Evaluate a Sculta script (give script or code) into the project: watertight meshes in inputs/, a "
            "4-view sculta_preview.png and a design.py that loads them, ready for t3build_build. "
            'Start scripts with units("mm").'
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "script": {"type": "string", "description": "Path of a .sculta file."},
                "code": {"type": "string", "description": "Sculta source text."},
                "title": {"type": "string"},
                "scale": {"type": "number", "description": "Uniform scale (default 1)."},
                "force": {"type": "boolean", "description": "Replace a design.py made by hand and keep a backup."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_sculta_render",
        "description": "Render the latest built version to a PNG without a browser or an open canvas.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "out": {"type": "string", "description": "PNG path (default <project>/sculta_quad.png)."},
                "size": {"type": "integer", "minimum": 64, "maximum": 4096, "default": 1024},
                "view": {
                    "type": "string",
                    "enum": ["quad", "front", "back", "right", "left", "top", "iso"],
                    "default": "quad",
                },
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_sculta_draw",
        "description": "Draw a dimensioned 2D SVG blueprint of the latest built version, in mm.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "out": {"type": "string", "description": "SVG path (default <project>/sculta_blueprint.svg)."},
                "part": {"type": "string", "description": "Draw only this part."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_sculta_convert",
        "description": (
            "Export the latest built version to glb gltf obj stl 3mf ply off usda usdz dae amf x3d wrl vox dxf step "
            "stp svg png blend fbx. STEP is the exact CAD file of the build."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "to": {"type": "string", "description": "Format, or several separated by commas."},
                "part": {"type": "string", "description": "Export only this part."},
                "out": {"type": "string", "description": "Output folder (default <project>/exports)."},
            },
            "required": ["project", "to"],
        },
    },
    {
        "name": "t3build_circuit_status",
        "description": "Check ngspice SPICE simulator availability, motor presets, and last circuit simulation result.",
        "inputSchema": {
            "type": "object",
            "properties": {"project": {"type": "string"}},
        },
    },
    {
        "name": "t3build_circuit_simulate",
        "description": (
            "Run a real ngspice SPICE transient simulation of a PWM MOSFET DC motor driver circuit "
            "(supply voltage, PWM duty, real motor preset, mechanical load torque, flyback diode). "
            "Returns voltage/current waveforms, safety checks, and coupled steady-state RPM & torque for MuJoCo 4.2."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "preset": {"type": "string", "enum": ["n20_6v", "dc130_5v", "ga370_12v"], "default": "n20_6v"},
                "supply_v": {"type": "number"},
                "pwm_duty": {"type": "number", "description": "PWM duty cycle 0-100%."},
                "pwm_freq": {"type": "number", "description": "PWM frequency in Hz."},
                "load_torque": {"type": "number", "description": "Mechanical load torque in mN·m."},
                "current_limit": {"type": "number", "description": "Supply current limit in mA."},
                "duration_ms": {"type": "number", "description": "Simulation duration in milliseconds."},
                "no_diode": {"type": "boolean", "description": "Omit flyback Schottky diode to test inductive kickback."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_circuit_from_pcb",
        "description": (
            "Auto-synthesize and simulate a real ngspice SPICE power-tree netlist from the project's "
            "imported EasyEDA/KiCad board (pcb_spec.json): verifies the supply and 3.3V rails, inrush, and thermal loss. "
            "`order` says whether the board may be ordered; only a run with neither option decides about it."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "supply_v": {
                    "type": "number",
                    "description": "Leave out to use the voltage that the board's own rails are named after.",
                },
                "load_duty": {"type": "number", "default": 65.0},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_pcb_status",
        "description": "Check Pure-Rust Code-to-PCB generator (t3-pcb) availability, board templates, and generated JLCPCB/KiCad files.",
        "inputSchema": {
            "type": "object",
            "properties": {"project": {"type": "string"}},
        },
    },
    {
        "name": "t3build_pcb_generate",
        "description": (
            "1-prompt Pure-Rust Code-to-PCB manufacturing pipeline (t3-pcb, zero Node.js): compiles a template or JSON "
            "board spec into autorouted JLCPCB Gerbers (gerbers.zip), BOM CSV (with LCSC parts), Pick-and-Place CPL CSV, "
            "jlcpcb_order_pack.zip, real KiCad .kicad_pcb/.kicad_sch/.kicad_pro, PCB & schematic SVGs, ngspice power "
            "simulation, and auto-fitted CadQuery enclosure design.py."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "template": {"type": "string", "enum": ["pwm_motor_controller", "sensor_breakout", "smart_pocket_gadget", "imu_servo_controller"], "default": "pwm_motor_controller"},
                "spec_file": {"type": "string", "description": "Optional path to a custom board_spec.json."},
                "no_enclosure": {"type": "boolean"},
                "no_simulate": {"type": "boolean"},
                "force": {"type": "boolean", "description": "Overwrite existing design.py with auto-generated enclosure."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_firmware_status",
        "description": "Check C/Arduino (clang/gcc) and Rust (rustc) firmware HIL compiler availability and current flashed firmware status.",
        "inputSchema": {"type": "object", "properties": {"project": {"type": "string"}}},
    },
    {
        "name": "t3build_firmware_flash",
        "description": "Compile real C/Arduino (clang) or zero-dependency Rust (rustc) firmware and flash it onto the virtual 3D gadget MCU (touchscreen + buttons + LEDs + PWM).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "file": {"type": "string", "description": "Optional path to a .c, .ino, or .rs firmware file."},
                "lang": {"type": "string", "enum": ["auto", "c", "rust"], "default": "auto", "description": "Firmware language (auto, c, or rust)."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_firmware_step",
        "description": "Step the flashed 3D gadget firmware with optional button press, touchscreen (x,y) tap, encoder delta, reset, or brownout voltage and return live screen + GPIO state.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string"},
                "btn": {
                    "oneOf": [
                        {"type": "string", "enum": ["btn_a", "btn_b", "btn_action"]},
                        {"type": "array", "items": {"type": "string", "enum": ["btn_a", "btn_b", "btn_action"]}},
                    ],
                    "description": "Optional button ID or list of button IDs to press (btn_a, btn_b, btn_action).",
                },
                "touch": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2, "description": "[x, y] pixel coordinates on 240x160 touchscreen."},
                "encoder": {"type": "integer", "description": "Optional rotary encoder delta ticks."},
                "ticks": {"type": "integer", "description": "Number of loop ticks to advance."},
                "dt_ms": {"type": "number", "description": "Elapsed milliseconds per step."},
                "reset": {"type": "boolean", "description": "Trigger MCU reset."},
                "v3v3": {"type": "number", "description": "Simulated 3.3V rail voltage."},
                "total_ma": {"type": "number", "description": "Simulated total current in mA."},
                "brownout": {"type": "boolean", "description": "Trigger 3.3V brownout reboot."},
            },
            "required": ["project"],
        },
    },
    {
        "name": "t3build_report",
        "description": (
            "Prepare a sanitized GitHub issue draft (default submit=false) for bugs, missing features, or physics/PCB "
            "limitations in T3 Build. ALWAYS call with submit=false first, show the draft to the user, and ONLY pass "
            "submit=true after explicit user confirmation."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "project": {"type": "string", "description": "Optional project folder. Adds its last error, physics scope and board state."},
                "title": {"type": "string", "description": "Issue title, up to 200 characters."},
                "summary": {"type": "string", "description": "What happened or is missing, and what was expected."},
                "kind": {"type": "string", "enum": ["bug", "feature", "feedback"], "default": "bug"},
                "repro": {"type": "string", "description": "Steps that lead to the problem."},
                "include_design": {"type": "boolean", "description": "Add design.py (up to 8 KB). Ask the user first."},
                "include_board": {"type": "boolean", "description": "Add the board spec (up to 8 KB). Ask the user first."},
                "labels": {"type": "array", "items": {"type": "string"}, "description": "GitHub labels."},
                "repo": {"type": "string", "description": "OWNER/REPO (default: the T3 Build repository)."},
                "submit": {"type": "boolean", "default": False, "description": "Create the issue with gh. Only after the user approved the draft."},
                "output": {"type": "string", "description": "Draft file (default: issue_draft.md in the project)."},
            },
            "required": ["title", "summary"],
        },
    },
]
REQUIRED = {t["name"]: t["inputSchema"].get("required", []) for t in TOOLS}
PROPERTIES = {t["name"]: t["inputSchema"]["properties"] for t in TOOLS}


def _run_cli(argv):
    proc = subprocess.run(
        [sys.executable, str(CLI), *argv],
        stdin=subprocess.DEVNULL,  # stdin of this process carries the MCP messages
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )
    out = proc.stdout.strip()
    err = proc.stderr.strip()
    if proc.returncode != 0 and not out:
        return {"isError": True, "content": [{"type": "text", "text": err or f"Exit code {proc.returncode}"}]}
    text = out if out else err or "{}"
    return {"isError": proc.returncode != 0, "content": [{"type": "text", "text": text}]}


def _options(args, values=(), flags=()):
    """--key=value for each argument that is given. The = keeps values that begin with a minus sign intact."""
    given = [f"--{key.replace('_', '-')}={args[key]}" for key in values if args.get(key) is not None]
    return given + [f"--{key.replace('_', '-')}" for key in flags if args.get(key)]


def _refuse(text):
    return {"isError": True, "content": [{"type": "text", "text": text}]}


def _numbers(flag, key, value, sizes):
    """--flag followed by the numbers of a list. Written without an exponent, because argparse takes -1e-05 for an option."""
    expected = f"Invalid {key}: expected {' or '.join(map(str, sizes))} numbers"
    if not isinstance(value, list) or len(value) not in sizes:
        raise ValueError(expected)
    try:
        return [flag, *(f"{float(x):.9f}" for x in value)]
    except (TypeError, ValueError):
        raise ValueError(expected) from None


def _dispatch(name, args):
    if isinstance(name, str) and name.startswith("open3dbuilds_"):
        name = "t3build_" + name[len("open3dbuilds_"):]
    if args is not None and not isinstance(args, dict):
        return {"isError": True, "content": [{"type": "text", "text": "Invalid arguments: expected a JSON object"}]}
    a = args or {}
    unknown = [key for key in a if key not in PROPERTIES.get(name, a)]
    if unknown:
        return _refuse(f"Unknown argument for {name}: {', '.join(map(str, unknown))}. Accepted: {', '.join(PROPERTIES[name])}")
    missing = [key for key in REQUIRED.get(name, []) if not a.get(key)]
    if missing:
        text = f"Missing argument: {', '.join(missing)}"
        return {"isError": True, "content": [{"type": "text", "text": text}]}
    proj = a.get("project")
    if name == "t3build_open":
        cmd = ["open", proj, *_options(a, ("title", "lang", "port"), ("fresh",))]
        if a.get("no_browser", True):
            cmd.append("--no-browser")
        return _run_cli(cmd)
    if name in ("t3build_plan", "t3build_step", "t3build_try", "t3build_build"):
        action = name.removeprefix("t3build_")
        key = "parts" if action == "plan" else "set"
        items = a.get(key, [])
        if not isinstance(items, list) or not all(isinstance(item, str) for item in items):
            text = f"Invalid {key}: expected a list of strings"
            return {"isError": True, "content": [{"type": "text", "text": text}]}
        cmd = [action, proj]
        if action == "plan":
            cmd += _options(a, ("title", "summary"))
            if a.get("size"):
                cmd += ["--size", *map(str, a["size"])]
            cmd += [f"--part={part}" for part in items]
        else:
            if action == "step":
                cmd += _options(a, ("say", "next"))
            elif action == "try":
                cmd += _options(a, flags=("limits",))
            else:
                cmd += _options(a, ("printer",))
            cmd += [f"--set={item}" for item in items]
        return _run_cli(cmd)
    if name == "t3build_verify":
        return _run_cli(["verify", proj, *_options(a, ("version",))])
    if name == "t3build_physics":
        values = ("mode", "height", "tilt", "part", "duration", "friction", "torque", "rpm", "collision", "probe_count", "probe_seed")
        cmd = ["physics", proj, *_options(a, values, ("assembled", "flick", "free_base"))]
        if a.get("force") is not None:
            force = a["force"]
            if not isinstance(force, list) or len(force) != 3:
                return {"isError": True, "content": [{"type": "text", "text": "Invalid force: expected [Fx, Fy, Fz]"}]}
            try:
                nums = [float(x) for x in force]
            except (TypeError, ValueError):
                return {"isError": True, "content": [{"type": "text", "text": "Invalid force: elements must be numbers"}]}
            cmd += ["--force", *[f"{x:.9f}" for x in nums]]  # argparse takes -1e-05 for an option
        for flag, key in (
            ("probe-shape", "probe_shape"), ("probe-mass", "probe_mass_g"), ("probe-friction", "probe_friction"),
            ("zone-part", "target_zone_part"), ("sweep-phases", "sweep_phases"), ("travel-speed", "travel_speed_mm_s"), ("settle-speed", "settle_speed_mm_s"),
        ):
            if a.get(key) is not None:
                cmd.append(f"--{flag}={a[key]}")
        try:
            size = a.get("probe_size_mm")
            if size is not None:
                cmd += _numbers("--probe-size", "probe_size_mm", size if isinstance(size, list) else [size], (1, 2, 3))
            starts = a.get("probe_positions_mm") or []
            if not isinstance(starts, list):
                raise ValueError("Invalid probe_positions_mm: expected a list of [x, y, z]")
            for start in starts:
                cmd += _numbers("--probe-pos", "probe_positions_mm", start, (3,))
            for flag, key, count in (
                ("--zone", "target_zone_mm", 6), ("--probe-region", "probe_region_mm", 6), ("--travel-dir", "travel_dir", 3),
            ):
                if a.get(key) is not None:
                    cmd += _numbers(flag, key, a[key], (count,))
        except ValueError as exc:
            return _refuse(str(exc))
        return _run_cli(cmd)
    if name == "t3build_section":
        parts = a.get("parts") or []
        if not isinstance(parts, list) or not all(isinstance(part, str) for part in parts):
            return _refuse("Invalid parts: expected a list of part IDs")
        cmd = ["section", proj, *_options(a, ("plane", "output"), ("include_reference",))]
        for flag, key in (("offset", "offset_mm"), ("svg", "svg_output")):
            if a.get(key) is not None:
                cmd.append(f"--{flag}={a[key]}")
        cmd += [f"--part={part}" for part in parts]
        try:
            for flag, key in (("--normal", "normal"), ("--origin", "origin_mm")):
                if a.get(key) is not None:
                    cmd += _numbers(flag, key, a[key], (3,))
        except ValueError as exc:
            return _refuse(str(exc))
        return _run_cli(cmd)
    if name == "t3build_trajectory":
        return _run_cli(["trajectory", proj, *_options(a, ("file", "source", "notes"))])
    if name == "t3build_live_physics":
        cmd = ["live-physics", proj]
        if a.get("stop"):
            cmd.append("--stop")
        else:
            if a.get("port"):
                cmd += ["--port", str(a["port"])]
            if a.get("assembled"):
                cmd.append("--assembled")
            cmd += _options(a, ("mode",), ("free_base",))
            if a.get("no_browser", True):
                cmd.append("--no-browser")
        return _run_cli(cmd)
    if name == "t3build_studio":
        cmd = ["studio", proj]
        if a.get("stop"):
            cmd.append("--stop")
        else:
            if a.get("port"):
                cmd += ["--port", str(a["port"])]
            if a.get("no_browser", True):
                cmd.append("--no-browser")
        return _run_cli(cmd)
    if name == "t3build_preview_html":
        cmd = ["preview-html", proj]
        if a.get("output"):
            cmd += ["-o", a["output"]]
        return _run_cli(cmd)
    if name == "t3build_look":
        cmd = ["look", proj]
        if a.get("view"):
            cmd += ["--view", a["view"]]
        if a.get("part"):
            cmd += ["--part", a["part"]]
        if a.get("plates"):
            cmd.append("--plates")
        if a.get("all"):
            cmd.append("--all")
        return _run_cli(cmd)
    if name == "t3build_notes":
        cmd = ["notes", proj]
        if a.get("all"):
            cmd.append("--all")
        if a.get("wait") is not None:
            cmd += ["--wait", str(a["wait"])]
        return _run_cli(cmd)
    if name == "t3build_reply":
        return _run_cli(["reply", "--", proj, a["note"], a["text"]])
    if name == "t3build_status":
        return _run_cli(["status", proj])
    if name == "t3build_close":
        return _run_cli(["close", proj])
    if name == "t3build_easyeda_status":
        return _run_cli(["easyeda", "status", *([proj] if proj else [])])
    if name == "t3build_easyeda_pull":
        return _run_cli(["easyeda", "pull", proj, *_options(a, ("window",), ("start_bridge", "enclosure"))])
    if name == "t3build_easyeda_import":
        return _run_cli(["easyeda", "import", proj, *_options(a, ("file", "board", "thickness"), ("enclosure",))])
    if name == "t3build_easyeda_enclosure":
        return _run_cli(["easyeda", "enclosure", proj, *_options(a, ("lid",), ("force",))])
    if name == "t3build_easyeda_export_outline":
        options = _options(a, ("part", "out", "window"), ("push", "replace"))
        return _run_cli(["easyeda", "export-outline", proj, *options])
    if name == "t3build_sculta_status":
        return _run_cli(["sculta", "status"])
    if name == "t3build_sculta_eval":
        return _run_cli(["sculta", "eval", proj, *_options(a, ("script", "code", "title", "scale"), ("force",))])
    if name == "t3build_sculta_render":
        return _run_cli(["sculta", "render", proj, *_options(a, ("out", "size", "view"))])
    if name == "t3build_sculta_draw":
        return _run_cli(["sculta", "draw", proj, *_options(a, ("out", "part"))])
    if name == "t3build_sculta_convert":
        return _run_cli(["sculta", "convert", proj, *_options(a, ("to", "part", "out"))])
    if name == "t3build_circuit_status":
        return _run_cli(["circuit", "status", *([proj] if proj else [])])
    if name == "t3build_circuit_simulate":
        opts = _options(a, ("preset", "supply_v", "pwm_duty", "pwm_freq", "load_torque", "current_limit", "duration_ms"), ("no_diode",))
        return _run_cli(["circuit", "simulate", proj, *opts])
    if name == "t3build_circuit_from_pcb":
        return _run_cli(["circuit", "from-pcb", proj, *_options(a, ("supply_v", "load_duty"))])
    if name == "t3build_pcb_status":
        return _run_cli(["pcb", "status", *([proj] if proj else [])])
    if name == "t3build_pcb_generate":
        opts = _options(a, ("template", "spec_file"), ("no_enclosure", "no_simulate", "force"))
        return _run_cli(["pcb", "generate", proj, *opts])
    if name == "t3build_firmware_status":
        return _run_cli(["firmware", "status", *([proj] if proj else [])])
    if name == "t3build_firmware_flash":
        return _run_cli(["firmware", "flash", proj, *_options(a, ("file", "lang"))])
    if name == "t3build_firmware_step":
        cmd = ["firmware", "step", proj, *_options(a, ("encoder", "ticks", "dt_ms", "v3v3", "total_ma"), ("reset", "brownout"))]
        btns = a.get("btn", [])
        if isinstance(btns, str):
            btns = [btns]
        if not isinstance(btns, list) or not all(isinstance(b, str) for b in btns):
            text = "Invalid btn: expected a string or a list of strings"
            return {"isError": True, "content": [{"type": "text", "text": text}]}
        cmd += [f"--btn={b}" for b in btns]
        if a.get("touch") is not None:
            touch = a["touch"]
            if not isinstance(touch, list) or len(touch) != 2:
                return {"isError": True, "content": [{"type": "text", "text": "Invalid touch: expected [x, y]"}]}
            try:
                tx, ty = float(touch[0]), float(touch[1])
            except (TypeError, ValueError):
                return {"isError": True, "content": [{"type": "text", "text": "Invalid touch: coordinates must be numbers"}]}
            cmd += ["--touch", str(tx), str(ty)]
        return _run_cli(cmd)
    if name == "t3build_report":
        flags = ("include_design", "include_board", "submit")
        # The text "false" would count as true and publish the issue.
        wrong = [key for key in flags if not isinstance(a.get(key) or False, bool)]
        if wrong:
            return _refuse(f"Invalid {wrong[0]}: expected true or false")
        labels = a.get("labels") or []
        if not isinstance(labels, list) or not all(isinstance(label, str) for label in labels):
            return _refuse("Invalid labels: expected a list of strings")
        cmd = ["report", *([proj] if proj else []), *_options(a, ("title", "summary", "kind", "repro", "repo", "output"), flags)]
        return _run_cli(cmd + [f"--label={label}" for label in labels])
    return {"isError": True, "content": [{"type": "text", "text": f"Unknown tool: {name}"}]}


def _write(msg):
    sys.stdout.write(json.dumps(msg, ensure_ascii=False) + "\n")
    sys.stdout.flush()


def main():
    for raw in sys.stdin:
        raw = raw.strip()
        if not raw:
            continue
        try:
            req = json.loads(raw)
        except ValueError:
            continue
        req_id = req.get("id")
        method = req.get("method")
        params = req.get("params") or {}
        if method == "initialize":
            _write(
                {
                    "jsonrpc": "2.0",
                    "id": req_id,
                    "result": {
                        "protocolVersion": PROTOCOL_VERSION,
                        "capabilities": {"tools": {}},
                        "serverInfo": SERVER_INFO,
                    },
                }
            )
        elif method == "notifications/initialized":
            continue
        elif method == "ping":
            _write({"jsonrpc": "2.0", "id": req_id, "result": {}})
        elif method == "tools/list":
            _write({"jsonrpc": "2.0", "id": req_id, "result": {"tools": TOOLS}})
        elif method == "tools/call":
            if not isinstance(params, dict):
                res = {"isError": True, "content": [{"type": "text", "text": "Invalid params: expected a JSON object"}]}
            else:
                try:
                    res = _dispatch(params.get("name"), params.get("arguments"))
                except Exception as exc:
                    res = {"isError": True, "content": [{"type": "text", "text": f"Tool dispatch error: {exc}"}]}
            _write({"jsonrpc": "2.0", "id": req_id, "result": res})
        elif req_id is not None:
            _write(
                {
                    "jsonrpc": "2.0",
                    "id": req_id,
                    "error": {"code": -32601, "message": f"Method not found: {method}"},
                }
            )


if __name__ == "__main__":
    main()
