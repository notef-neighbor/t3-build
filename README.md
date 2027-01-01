# T3 Build

**The T3 Code edition of Claude 3D Build — Open-Source Multi-Model Hardware Studio (`Claude` · `GPT / Codex` · `Gemini`).**

*Built for [T3 Code](https://t3.codes) — and also works standalone in **Codex**, **Claude Code**, and **Gemini CLI**.*

[English](README.md) · [日本語](README.ja.md) · [Changelog](CHANGELOG.md)

> **AI doesn't just write code anymore.**
> From everyday desk stands, dustpans, and toys to working mechanical assemblies, autorouted PCBs, and real compiled C/Rust firmware running live on a 3D gadget — **Vibe Build** anything with the AI model you already use in [T3 Code](https://t3.codes).

<p align="center">
  <img src="docs/media/t3-build-preview.gif" alt="T3 Build — Vibe Build Live Preview" width="100%" />
</p>

- **Launch Demo Videos (720p, audio & large subtitles)**: [English (`t3-build-demo-en.mp4`)](https://raw.githubusercontent.com/notef-neighbor/t3-build/main/docs/media/t3-build-demo-en.mp4) · [Japanese (`t3-build-demo.mp4`)](https://raw.githubusercontent.com/notef-neighbor/t3-build/main/docs/media/t3-build-demo.mp4)

### Showcase

| Vibe Build (Everyday Items · Toys · Gadgets) | Deep Engineering (CAD · Pure-Rust PCB · Sculta · MuJoCo · ngspice · FEA · HIL) |
| --- | --- |
| ![Vibe Build Showcase](docs/media/t3-build-vibe-showcase-en.png) | ![Pro Engineering Showcase](docs/media/t3-build-pro-showcase-en.png) |

| Live Compiled Rust Firmware HIL (`rustc` + `ngspice 47`) | 3D Tetrahedral FEA (`gmsh` + `scikit-fem`) |
| --- | --- |
| ![Live compiled Rust firmware running on 3D WebGL 2 Pocket Controller](docs/media/t3-build-rust-hil-3d.png) | ![Smooth outward-oriented 3D tetrahedral FEA stress heatmap](docs/media/t3-build-fea-3d.png) |

---

## Quick Start (Zero-Setup or 1-Command Install)

- **Zero-setup option (just paste this repo URL!)**: Paste `https://github.com/notef-neighbor/t3-build` into **T3 Code**, **Claude Code**, or **Codex** and say *"Use this to build a ..."*. Built-in [`AGENTS.md`](AGENTS.md) / [`CLAUDE.md`](CLAUDE.md) guide the agent to install `t3build` if needed and render an interactive 3D preview right inside your chat within the first minute!

1. **Install in 1 command (macOS Apple Silicon & Linux)**
   ```bash
   curl -fsSL https://raw.githubusercontent.com/notef-neighbor/t3-build/main/install.sh | bash
   ```
   **Windows (PowerShell — experimental):**
   ```powershell
   irm https://raw.githubusercontent.com/notef-neighbor/t3-build/main/install.ps1 | iex
   ```
   *(First-time setup installs an isolated Python 3.12 CAD/FEA/MuJoCo engine via `uv` — takes ~1–3 min and ~1.5 GB.)*

   **Updating an existing install (1 command):**
   ```bash
   t3build update skill
   ```
   *(Studio's top bar and `t3build doctor` notify you automatically when a new version is published; users on `v0.1.x` can re-run the 1-line `install.sh` / `install.ps1` command once.)*

2. **Verify your setup**
   ```bash
   t3build doctor
   ```
   - **Everyday 3D Vibe Builds**: Ready as soon as `coreReady: true` (CadQuery, FEA, MuJoCo 4.2).
   - **Full Electronics & PCB Stack**: Ready when `ok: true` (+ `ngspice`, Pure-Rust `t3-pcb`, Sculta, `clang` / `rustc`).

3. **Just talk to your AI in T3 Code — or standalone in Codex, Claude Code, or Gemini CLI**
   > *"Design an adjustable desk phone & pen stand with custom parameters and open it in T3 Build Studio."*
   > *"Build a pocket gadget with a touchscreen, rotary dial, autorouted JLCPCB PCB, and live Rust firmware."*

No 3D printer yet? Export `.3mf`, `.stl`, or `.step` in 1 click and upload directly to JLCPCB 3D Printing, PCBWay, or Shapeways.

### Bundled Examples (`examples/`)

- **Everyday Vibe Builds**:
  - [`examples/desk-phone-stand-design.py`](examples/desk-phone-stand-design.py) — Adjustable phone & pen stand with mechanical backrest stop, hinge pin collar, and 3 parametric sliders
  - [`examples/mini-desk-dustpan-design.py`](examples/mini-desk-dustpan-design.py) — Mini desk dustpan with 35-fin flexible TPU brush head & 5 mm handle socket
- **Mechanisms & Full Electronics**:
  - [`examples/boxer-engine/design.py`](examples/boxer-engine/design.py) — 21-part cutaway twin-piston geared boxer engine with PETG snap-fit conrods, wrist pins, and crankshaft FEA
  - [`examples/smart-pocket-gadget-design.py`](examples/smart-pocket-gadget-design.py) — Touchscreen & rotary-dial pocket controller enclosure

---

## Why T3 Build?

| Capability | T3 Build |
| --- | --- |
| **Multi-Model & Multi-CLI Freedom** | Works natively in **T3 Code** across **Claude**, **GPT / Codex**, and **Gemini** — and runs standalone in **Codex**, **Claude Code**, and **Gemini CLI** |
| **Parametric B-Rep CAD (`Editor`)** | Exact CadQuery + OpenCASCADE solids, crisp CAD crease edges, exploded views, 2-point measure, **Pin-to-Edit** (`Change`), live **`Following Agent`** banner |
| **Real 500 Hz Physics & Universal Robotics (`Try it`)** | Real **MuJoCo 4.2** coupled gears, slides, cams, cranks, 4-bar closed linkages, 6-DOF drop/tilt/grab, and **multi-DOF articulated robots & humanoids** (`d.base` / `d.joint` / `d.fix` / `d.couple` / `d.pose` / `d.sensor` → canonical **`robot.xml` (MJCF) + `robot.urdf` + `contract.json`** via `t3build robot export`, headless **MP4 simulation video export** via `t3build video` / `t3build_video`, Studio hierarchical Joint Tree with symmetric `*_l`/`*_r` grouping, `Hold pose / Limp / Manual`, operational-space `(J M⁻¹ Jᵀ)⁻¹` grab, concave SDF collision, and an upgraded **4-grip realistic 3D studio hand** powered by a **Pure-Rust WASM+Native 3D kernel** `t3_kernel.wasm`) |
| **Direct-Manipulation 0.13 ms 3D FEA** | Exact 3-axis quadratic tetrahedral stress analysis via **gmsh + scikit-fem + `t3_kernel.wasm`** — drag the 3D force arrow for magnitude & 3D direction in **0.13 ms** (works offline!), auto-discover the **weakest load direction**, move the load site live (`30–120 ms`), interactive cross-section cutaway, dashed fixed-face outlines, and honest yield-onset load estimates |
| **Code → PCB → JLCPCB (`PCB`)** | **1-prompt autorouted PCB** (`t3-pcb`, native Rust, zero Node.js) with power-rail short & LCSC consistency guards, exporting **JLCPCB Order Pack ZIP** (`gerbers.zip`, LCSC `bom_jlcpcb.csv`, Pick & Place `cpl_jlcpcb.csv`), **real KiCad `.kicad_pcb`/`.kicad_sch`**, live copper/schematic SVGs, plus live **EasyEDA Pro** bridge & `.epro` / `.kicad_pcb` / STEP import → auto-fitted enclosure |
| **Electronic Circuit Co-Sim (`Circuit`)** | Real **ngspice 47** SPICE transient simulation (MOSFET PWM motor drivers, flyback kickback & overcurrent checks, power-conserving PCB power trees with replayable `.cir`) **directly driving the 3D MuJoCo 4.2 mechanism** |
| **Live C & Rust Firmware HIL (`Firmware`)** | Real **`clang` (C / Arduino)** and zero-dependency **`rustc` (Rust `.rs`)** firmware compiled natively and projected live onto the **3D WebGL 2 touchscreen** with depressing physical 3D buttons, emissive RGB LED, and closed-loop **`ngspice 47` 3.3V brownout reboot** |
| **Animated Print Bed & Assembly (`Build it`)** | Open-front 3D printer diorama with moving gantry & printhead (`0% → 100%`), step-by-step 3D assembly, geometry printability warnings (floating islands, center-of-mass stability, thin walls), 1-click **3MF, STEP, STL (ZIP), GLB, BOM, Build Guide** |
| **Photorealistic Studio Renders (`t3build render`)** | 1-command path-traced product photography driven by the single `materials.py` optical table (**8001 Clear Resin** refraction & absorption, **TPU 95A** matte grain, brushed **Al 6061**, `iso` / `exploded` / `lineup` / `--transparent`) via **[Bob](https://github.com/Bndrwe/bob)** (~1.5 MB single binary, ~1 s Metal GPU / CPU) or **Blender Cycles**, with automatic **Sculta** fallback |
| **Fast 3D DSL & Blueprints (`Sculta`)** | Pure-Rust **Sculta** script editor, 4-view studio PNG renders, dimensioned 2D mm SVG blueprints, and 20-format conversion (`USDZ`, `BLEND`, `OBJ`, `VOX`, …) |
| **Desktop Studio + Inline Mobile (`390px`)** | Full-viewport Studio side-by-side in T3 Code Preview **and** zero-network inline WebGL cards in chat with 2-finger pinch-zoom, auto-framing sheets, and copy-to-chat Pin-to-Edit |

---

## What the Installer Sets Up

`install.sh` (supports `--help`, `--dry-run`, and `--skip-native`) automatically sets up:
1. **T3 Build Skill & CLI** (`t3build` / `open3dbuilds`) symlinked for Claude, Codex/GPT, and Gemini in T3 Code
2. **Isolated Python 3.12 CAD + FEA + Physics Engine** (`uv`, CadQuery, Manifold3D, trimesh, gmsh, scikit-fem, **MuJoCo 4.2**)
3. **Sculta** native binary + `sculta-mcp` (from official GitHub releases)
4. **ngspice** SPICE circuit simulator (auto-installed via Homebrew on macOS; on Linux, `install.sh` prints the `apt-get install ngspice` command to run manually)
5. **Code-to-PCB Engine** (`t3-pcb`, compiled offline with the Rust standard library — zero external crates, zero Node.js)
6. **EasyEDA Pro API skill** (for live ECAD bridge)

> **Platform note:** Apple Silicon macOS (`arm64`) and Linux (`x86_64`/`arm64`) are supported out of the box; Windows (`x64`) is experimental (Sculta and ngspice are installed optionally via manual download / `winget`). For PCB generation, install Rust (`https://rustup.rs`) or point `T3_PCB_BIN` at a prebuilt `t3-pcb` binary, then run `t3build update pcb`.

---

## PCB Generation (`t3-pcb` v0.2.2)

The native Rust router (`t3-pcb`, zero external crates, zero Node.js) routes two-layer PCBs on an **adaptive fine-pitch grid (`0.5 mm`, `0.25 mm`, or `0.125 mm` auto-selected or set via `gridMm`)** with **variable per-trace & high-current power widths** (`0.127–5.0 mm` via `widthMm`, `traceWidthMm`, `powerWidthMm`) and `0.65/0.30 mm` vias.

Supported native packages include **SOIC/SOP, TSSOP/SSOP/MSOP (e.g. PCA9685), QFN/DFN/LGA with exposed thermal pad (e.g. BMI270, RP2040), QFP/LQFP/TQFP, DIP (including 40-pin Raspberry Pi Pico), SOT-223/TO-252, SOT-23 MOSFETs, 0603/0805 R/C, LEDs, diodes, 2.54 mm pin headers, mounting holes, and arbitrary `custom` pad arrays** (`pads: [{name, x, y, w, h, drill?}]`). Supply a JSON board spec with `name`, `widthMm`, `heightMm`, `components`, and `traces` (millimetres from board centre, positive Y up — see generated `pcb_mfg/board_spec.json` for a full example).

Use `t3build pcb generate` for ZIP packaging, preflight safety checks (normalized power-rail shorts, LCSC catalog consistency, oriented pad clearance, CPL bounds), board-aware SPICE power simulation, and auto-fitted enclosure generation. Always inspect `packReady`, `preflightIssues`, part polarity, placement rotations, track current ratings, and fab rules before ordering.

---

## Connect to T3 Code (Optional MCP)

The installed skill (`~/.agents/skills/t3-build`) works automatically via CLI (`t3build`) in T3 Code, Claude Code, Codex, and Gemini CLI. If you also want native MCP tool calls (`t3build_*`), paste this once in any T3 Code thread (or add via T3 Code's MCP settings):

> Add MCP server `t3-build` running `python3 ~/.agents/skills/t3-build/scripts/mcp_server.py` and `sculta` running `~/.local/bin/sculta-mcp`.

---

## Quick CLI Reference

Run these examples from a fresh directory with the companion engines installed. Firmware runs as a native program on your computer. Only flash code you trust.

```bash
# Health check & 1-command self-update (skill + t3-pcb + companion engines)
t3build doctor
# Update T3 Build skill & rebuild t3-pcb to the latest release:
# t3build update skill
# Update companion engines (mujoco, ngspice, easyeda, pcb):
# t3build update

# Parametric CAD workflow
t3build init ./my-gearbox --example gears
t3build build ./my-gearbox
t3build verify ./my-gearbox

# Simulate the mechanism, export a robot bundle, or open live Studio
t3build physics ./my-gearbox --mode mechanism --rpm 60
t3build robot export ./my-robot --target warp
# Draft a privacy-redacted GitHub bug/feature report (never submits without --submit):
t3build report --kind bug --title "Short title" --summary "What happened" --project ./my-gearbox

# Simulate a motor driver with ngspice
t3build circuit simulate ./my-gearbox --preset n20_6v --supply-v 6.0 --pwm-duty 75

# Generate manufacturing files, a KiCad board and a matching enclosure
t3build pcb generate ./my-controller --template pwm_motor_controller
t3build build ./my-controller

# Import that KiCad board into a separate case project and simulate its power tree
t3build easyeda import ./my-pcb-case --file ./my-controller/pcb_mfg/kicad/t3_pwm_motor_controller.kicad_pcb --enclosure
t3build circuit from-pcb ./my-pcb-case --supply-v 5.0
t3build easyeda export-outline ./my-pcb-case

# Reuse the generated spec with the CLI or the standalone Rust binary
t3build pcb generate ./custom --spec-file ./my-controller/pcb_mfg/board_spec.json
t3-pcb ./my-controller/pcb_mfg/board_spec.json ./raw-manufacturing

# Other templates (including PCA9685 TSSOP-28 + BMI270 LGA-14 IMU/servo controller) and virtual firmware
t3build pcb generate ./sensor --template sensor_breakout
t3build pcb generate ./imu-servo --template imu_servo_controller
t3build pcb generate ./pocket --template smart_pocket_gadget
t3build firmware status ./pocket
t3build firmware flash ./pocket --lang c
t3build firmware step ./pocket --btn btn_a --ticks 3 --dt-ms 16.5 --png ./screen.png

# Sculta 4-view studio PNG, 2D SVG blueprint & 20-format conversion
t3build sculta render ./my-gearbox --size 1200 --view quad
t3build sculta draw ./my-gearbox
t3build sculta convert ./my-gearbox --to usdz,obj,blend

# Export a standalone preview, then open Studio
t3build preview-html ./my-gearbox
t3build studio ./my-gearbox
# When finished with Studio, run t3build close ./my-gearbox
```

---

## Architecture & Credits

T3 Build stands on the shoulders of outstanding open-source engineering tools:
- **[Open3DBuilds](https://github.com/limin112/Open3DBuilds)** (Apache-2.0) — parametric CadQuery pipeline, interference checking, slicer plates & FEA foundation
- **[MuJoCo 4.2](https://github.com/google-deepmind/mujoco)** (Apache-2.0) — 500 Hz rigid-body & articulated mechanism physics
- **[ngspice](https://ngspice.sourceforge.io/)** (BSD-3-Clause) — industrial SPICE circuit simulator
- **[Bob](https://github.com/Bndrwe/bob)** (MIT) — ~1.5 MB zero-dependency Metal/CPU path-tracing renderer for `t3build render`
- **[Sculta](https://github.com/wrong-nebula/sculta)** — pure-Rust 3D polyhedral modeling, studio rendering, blueprints & 20-format conversion
- **[EasyEDA Pro API Skill](https://github.com/easyeda/easyeda-api-skill)** — live EasyEDA Pro WebSocket bridge
- **CadQuery / OpenCASCADE**, **Manifold3D**, **gmsh**, and **scikit-fem**

Independent open-source community project (Apache-2.0) — not affiliated with Anthropic or T3 Tools. See [LICENSE](LICENSE) and [NOTICE](NOTICE) for full license details.
