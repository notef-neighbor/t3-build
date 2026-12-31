# Changelog

All notable changes to **T3 Build** are documented in this file.
Versioning follows `MAJOR.MINOR.PATCH` and stays in lockstep across `VERSION`, `skill/scripts/open3dbuilds/__init__.py`, `skill/SKILL.md`, `t3build doctor`, and the MCP `t3-build` server (`initialize`).

---

## [0.5.2] - 2026-12-31

Semi-automatic, privacy-first GitHub Issue reporting for AI agents and users (`t3build report` / `t3build_report`) with strict local-path & secret redaction, offline diagnostics, and explicit human confirmation before submission.

### Added
- **Semi-Automatic GitHub Issue Reporting (`scripts/open3dbuilds/report.py`, `t3build report`, MCP `t3build_report` — 36 MCP tools)**:
  - Drafts structured GitHub Issue markdown (`--kind bug|feature`, `--title`, `--summary`, `--repro`, `--expected`, `--actual`, `--project`, `--log-tail`, `--json`) automatically populated with sanitized environment details (`t3build` version, OS, Python, installed optional engines).
  - **Strict Privacy Redaction**: Automatically strips local home directories, usernames, project absolute paths, API keys/tokens, email addresses, and private URLs before creating drafts or pre-filled GitHub Issue URLs.
  - **Human-in-the-Loop Safety Gate**: Defaults to draft-only mode (returns redacted markdown, saved draft file path, and pre-filled `https://github.com/notef-neighbor/t3-build/issues/new?...` URL). Only submits via `gh issue create` when `--submit` (or MCP `submit: true`, strictly boolean-validated) is explicitly requested after user approval.
  - **Zero-Network Drafts (`doctor(offline=True)`)**: Added `offline=True` mode to `scripts/open3dbuilds/doctor.py` so issue draft generation makes zero network requests and never triggers background installs.
  - Documented the semi-automatic reporting workflow in `AGENTS.md`, `CLAUDE.md`, `skill/SKILL.md`, and `skill/docs/API-REFERENCE.md`.

### Verification
- `scripts/tests/test_report.py`: **17/17 PASS** (Python 3.9.6 & 3.12, covering redaction, offline doctor, URL bounds, strict bool MCP validation, and mock `gh` submit).
- `test_integration.py` (**19/19**), `test_circuit.py` (**39/39**), `test_pcb_gen.py` (**48/48**), `py_compile -W error::SyntaxWarning`, live CLI & stdio MCP draft verification, and `t3build doctor` (`0.5.2`).

---

## [0.5.1] - 2026-12-31

Publication-grade engineering schematics in `t3-pcb v0.2.2` — standard IEEE/IEC electronic symbols, real orthogonal wiring & junctions, 4-sided functional ICs, and automatic functional grouping rendered from a single canonical Rust schematic engine to both KiCad 7 (`.kicad_sch`) and Studio (`schematic.svg`).

![Before v0.5.0 vs After v0.5.1 — BMI088 LGA-16 Breakout Schematic](docs/media/v051-schematic-before-after.png)

### Added & Changed
- **Canonical Readable Schematic Engine (`scripts/t3_pcb/src/schematic.rs` + `src/schematic/`, `t3-pcb v0.2.2`)**:
  - Replaced the flat vertical netlist box dump with a single 2.54 mm-grid schematic layout engine shared by **both** `kicad.rs` (`.kicad_sch` + `T3.kicad_sym`) and `svg.rs` (`schematic.svg`).
  - Draws proper standard symbols (`Device:R`, `Device:C`, `Device:L`, `Device:D`, `Device:LED`, `Device:Q_NMOS`, `Switch:SW_Push`, `power:+3V3` / `power:+5V` / `power:GND` / `power:PWR_FLAG`) and **4-sided functional IC symbols** (power pins on top, ground on bottom, bus/control inputs on left, outputs/interrupts on right).
  - Automatically organizes schematics into human-readable sections: left-to-right signal flow with real green orthogonal wires and junction dots (`Pull-ups` tapped directly onto horizontal bus wires, series resistors/LEDs/MOSFET stages, `Outputs` grid for high-fanout servo/GPIO banks), a dedicated **`Decoupling`** parallel capacitor bank, a **`Power`** section with `PWR_FLAG`s, and a clean A4/A3 title block.
  - Harmonized `.kicad_pcb` power/signal net naming (`+3V3`, `GATE`, `LED1_A`, etc.) with the schematic and added a read-back netlist/coordinate verifier (with automatic safe fallback if any mismatch occurs).
- **Verification**:
  - Rust `t3-pcb` suite: **26/26 PASS** (+7 new schematic tests including KiCad coordinate read-back across BMI088 LGA-16 + all 4 built-in templates and randomized board fuzzing with 0 miswiring and 0 overlaps; 4,000 random boards verified offline).
  - Python suites: `test_pcb_gen` (48/48), `test_circuit` (39/39), `test_integration` (18/18), `test_easyeda` (72/72, 2 skip), `test_studio` (127/127), `t3build doctor` (`0.5.1`, `t3-pcb 0.2.2`).

---

## [0.5.0] - 2026-12-31

True concave SDF collision in MuJoCo 4.2 (zero new dependencies), body-attached moving target zones, deterministic multi-probe scatter, honest part-vs-floor force breakdown, revision-bound physics freshness, and universal external solver trajectory playback in Studio.

### Added
- **Native MuJoCo 4.2 Concave SDF Collision (`--collision auto|sdf|hull`)**:
  - `contact-trial` now defaults to `collision="auto"`, automatically using native MuJoCo exact Signed Distance Field (`type="sdf"`) collision for every watertight concave part (`volume / convex_hull.volume < 0.96`) so probes enter hollow trays, hoppers, chutes, scoops, gripper jaws, grooves, and sockets instead of being blocked by a sealed convex hull.
  - Optional `--collision auto|sdf|hull` is also supported on `drop`, `stability`, and `push` (upgrading sibling geoms to SDF and tightening timestep to `0.5 ms` when part-to-part SDF contact is active).
  - `scope.contacts.collisionShapes` reports exact `sdf` vs `hull` part lists; when `--collision hull` leaves a target zone sealed inside a concave part's convex hull cavity, an explicit reachability warning is emitted alongside `warnings`.
- **Body-Attached Target Zones (`--zone-part <part_id>`) & Seeded Multi-Probe Scatter**:
  - `--zone-part` evaluates `--zone` in a moving/rotating part's CAD assembly coordinate frame using relative settle velocity (`zoneRelativeEndMm`, `zoneRelativeSpeedMmS`, 50 ms tail-averaged to filter SDF micro-chatter), enabling capture/sorting evaluation on translating vehicles, grippers, and sweeps.
  - Added deterministic seeded scatter (`--probe-count N --probe-region X1 Y1 Z1 X2 Y2 Z2 --probe-seed S`) for statistically repeatable batch trials (1–64 probes).
- **Universal External Solver Trajectory Replay (`t3build trajectory` / `t3build_trajectory`)**:
  - New module `scripts/open3dbuilds/trajectory.py` imports validated `t3build-trajectory-v1` JSON from any external C++/Python/DEM/CFD solver (`parts` poses + `markers`/`probes` 3D particles, `mm` or auto-converted `m` units, strict NaN/Inf rejection, subsampling above 600 frames) into `<project>/external_trajectory.json` and refreshes `t3_preview.html`.
  - Studio `Try it` adds an **External replay (`外部計算再生`)** mode with an unmistakable persistent **`External calculation · <source>` / `外部計算 · <source>`** badge, Play/Pause, timeline scrubber, speed selector (`0.25×`–`2×`), animated CAD part poses, and 3D WebGL 2 marker spheres (tracked by `id` across frames).
  - Added `"external_trajectory.json"` to `studio_server.py` `PAGE_SOURCES` so Studio reloads immediately pick up updated trajectories.

### Fixed
- **Part-vs-Floor Contact Force Breakdown (#50 P2-2)**: `contact-trial` now splits contact forces into `maxPartContactForceN` (probe ↔ CAD parts), `maxFloorContactForceN` (probe ↔ floor), `touchedByPart`, and `touchedProbes`, preventing untouched probes resting on the floor from showing misleading mechanism contact force.
- **Stale Physics Revision Guard (#50 P2-1)**: `try_physics.json` now stamps `pipeline.revision(project)`. Studio (`t3_preview.py` + `try.js` + `drawer.js`) flags outdated physics runs as stale (`physicsStale`), hides outdated inertia/metrics in both `Editor` and `Try it`, and displays an amber refresh notice.
- **Japanese Scope Localization & Strict MCP Argument Validation (#50 P3)**: Localized all `physics.simulation_scope()` reasons and limitations in Japanese UI (`SCOPE_JA` / `SCOPE_JA_FORMS` with automated test coverage), added warnings when contact-trial flags are passed to non-contact-trial modes, and rejected unknown arguments cleanly across all **35 MCP tools** (`t3build_*`).

### Verification
- Full single-process Python test suite: **468 tests** (466 PASS, 2 skipped, 0 fail; +36 new tests)
- Rust `t3-pcb` suite: **19/19 PASS**
- `t3build doctor` (`0.5.0`) & `t3build selftest`: **PASS**

---

## [0.4.0] - 2026-12-31

Universal physics transparency, coupled-joint introspection, rigid-body contact trials, and 2D cross-section geometry export — designed from first principles for all hardware assemblies (robots, gears, grippers, rollers, chutes, cams, latches, and enclosures).

### Added
- **Canonical Simulation Scope Contract (`physics.simulation_scope`)**:
  - Every `t3build physics` JSON result (`try_physics.json`), CLI/MCP response, and live `/physics/info` endpoint now includes a structured `scope` object declaring: `mode`, `solver`, `bodyModel` (`"rigid"`), user-specified `input`, `parts` (`moving` / `fixed` / `reference`), active & excluded `contacts` (`pairs` & `excluded` reasons), `evaluatedMetrics`, `notEvaluated` (explicitly flagging uncomputed metrics such as `max_contact_force_N`, `tipped`, `partToPartContact`, and `elasticDeformation` so `0` is never misread as "tested and zero"), and solver `limitations`.
- **Coaxial / Coupled-Part Joint Introspection & Inertia Units**:
  - Added single-source-of-truth `physics.describe_mechanism_links(scene)` shared across batch physics, live `/physics/info`, and Studio HTML (`t3_preview.py`).
  - `mechanism.joints[]` now lists all coupled dynamic part IDs (`parts`), `referenceParts`, unit `axis`, `pivotMm`, total `massG`, explicit `inertiaUnit` (`"kg·m²"` for hinge, `"kg"` for slide), and exact per-part `partContributions` summing to `inertiaEff`, alongside top-level `inertiaEffUnit`, `fixedParts`, and `referenceParts`.
- **Studio UI: Try-it Scope Drawer & 3D Coupled-Part Joint Highlight**:
  - Added a toggleable **Scope (`計算範囲`)** panel in `Try it` (plus a clickable `Contact: Not evaluated` / `接触: 未評価` HUD pill when contacts are off) displaying the solver scope, active/excluded contact pairs, unevaluated metrics, coupled parts, fixed parts, and effective inertia with units.
  - Clicking any joint in **Editor** or **Try it** highlights all coupled parts in 3D so coaxial and shared-motion assignments can be verified visually at a glance.
  - Fixed `freeArea()` in `assets/studio/input.js` and label placement in `frame.js` so opening the Scope sheet on 390px mobile reframes the model cleanly above the bottom sheet.
- **Universal Rigid-Body Contact Interaction Trial (`t3build physics --mode contact-trial` / `t3build_physics`)**:
  - Tests any CAD mechanism or static assembly against configurable rigid probe bodies (`--probe-shape sphere|box|capsule`, `--probe-size`, `--probe-pos`, `--probe-mass`, `--probe-friction`), optional `--zone` capture AABB, `--sweep-phases` multi-angle sweep, and optional `--travel-speed` / `--travel-dir` assembly translation.
  - Explicitly documents convex-hull rigid-body collision boundaries in `scope.limitations` and `scope.notEvaluated`.
- **Universal 2D Cross-Section & Kinematic Frame Export (`t3build section` / `t3build_section`)**:
  - New module `scripts/open3dbuilds/section.py` slices selected or all parts with any preset (`XY`/`YZ`/`XZ` + `--offset`) or arbitrary plane (`--normal` + `--origin`), exporting closed 2D/3D contours (with hole detection & net `areaMm2`), joint axes/pivots, 4×4 transforms, and `mm` units to JSON plus optional scaled SVG (`--svg`) for external solvers and drawings.
- **Version Metadata & Verification**:
  - Added `t3BuildVersion` metadata in `t3_preview.py` (`DATA`).
  - Expanded test coverage to **432** single-process Python tests (+28 new tests covering coaxial rotor inertia decomposition, scope/`notEvaluated` across modes, contact-trial sweeps, section export, and Playwright Studio Scope/Highlight UI) + **19/19** Rust `t3-pcb` tests.

---

## [0.3.7] - 2026-12-31

### Fixed
- **Full Studio Delegation for `live-physics`**: `live_physics.serve_live_physics` now delegates directly to `studio_server.serve_studio(..., default_tab="try", eager_physics=True)`, giving `live-physics` full `/note`, `/download/*`, `/pcb/*`, `/sculta/*`, `/live-status` revision tracking, live build reload, and strict `Host` validation (`403`).
- **Inline `html_render` Compatibility for PCB Cards**: Escaped `"/artifact/` inside offline `t3_preview.html` JSON payloads (`"\u002fartifact\u002f`) so host inline renderers accept PCB cards cleanly while base64 `DATA.boardImages` renders Copper & Schematic SVGs offline.
- **Verified 1-Screen Quickstart**: Fixed `SKILL.md` Quickstart example (`d.supplies.append`, positional `d.step`, non-interfering hinge lugs) and added `test_skill_quickstart_builds_and_verifies` to execute it directly in CI/tests.
- **Preview Preservation & Smooth Curved Display**: Preserved fresher `step` `t3_preview.html` previews on `serve_studio` startup, removed residual legacy white-canvas guidance in `SKILL.md`, and raised `_pack_mesh_b64` display budget to 8,000 faces with a 38° crease angle.

---

## [0.3.6] - 2026-12-31

### Changed
- Completed **$E=mc^2$ Phase 4b & 4c**: eliminated duplicate 417-line `LIVE_HTML` from `live_physics.py` (1,052 → 535 LOC), unified `cli.py` background daemon lifecycle helpers, extracted `LivePhysicsEngine._set_paused()`, and implemented real `manifold3d` display decimation in `t3_preview._pack_mesh_b64`.
- Added `test_versions_stay_in_sync` and de-flaked `test_reset_view_finds_parts_that_moved`.

---

## [0.3.5] - 2026-12-31

### Changed
- Unified the T3 Code sidebar preview to the dark **T3 Build Studio** (`t3build studio --no-browser`) from Step 1 (retiring legacy white `canvas` URLs in `preview_open`).
- Added `force_source=True` to `scene.load` / `t3_preview` so running `t3build step` after a `build` refreshes `t3_preview.html` immediately from live `design.py`.

---

## [0.3.4] - 2026-12-31

### Fixed
- Included `settings.json` in `pipeline._revision_files()` and excluded non-CAD drafts (`inputs/circuit.cir`, `inputs/firmware.c`, `inputs/firmware.rs`) to eliminate stale `step --set` revisions and spurious Studio reload prompts.
- Auto-reconnected live MuJoCo physics in `boot.js` when edits are reverted back to the page's revision.
- Hardened `studio_server.py` `pcb_mfg` order-pack gating using resolved `Path.relative_to(project)` to close percent-encoded path bypasses.

---

## [0.3.3] - 2026-12-31

### Added & Changed
- **First-60-Second Interactive 3D UX**: Added repo-root `AGENTS.md` and `CLAUDE.md` plus a 1-Screen Quickstart in `SKILL.md`; `step`, `build`, and `studio` automatically refresh `t3_preview.html` and emit canonical `inlineHtml` + `show` actions.
- **Unified `t3-build` Brand & MCP**: Migrated canonical skill install path to `~/.agents/skills/t3-build`, renamed the MCP server to `t3-build` and all 33 tools to `t3build_*` (keeping silent `open3dbuilds_*` dispatch aliases for backwards compatibility), and added automatic legacy migration in `install.sh`, `install.ps1`, and `doctor.py`.

---

## [0.3.2] - 2026-12-31

### Changed
- Completed **$E=mc^2$ Phase 3**: unified `pipeline.revision(project)` across Studio pages, `/live-status`, `/physics/info`, and `/physics/stream` (`409` on mismatch); added swap-on-success `Physics.get()` (zero HTTP 503 on syntax errors); extracted shared `scripts/open3dbuilds/scene.py` and `live.resolve_language()`; added `Design.t(zh, en, ja=None)`.
- Polished mobile 390px rotation framing, 720px download-menu dock clearance, and `?tab=build` offline kit ZIP downloads.

---

## [0.3.1] - 2026-12-31

### Changed
- Completed **$E=mc^2$ Phase 2b**: modularized `t3_preview.py` (4,704 → 795 LOC) into external `assets/studio/studio.css` and 8 `node --check`-validated JS modules (`core`, `stage`, `try`, `build_bed`, `input`, `drawer`, `frame`, `boot`) with byte-identical rendered HTML output.

---

## [0.3.0] - 2026-12-31

### Changed
- Completed **$E=mc^2$ Phase 1 & 2a** (−3,437 net LOC): introduced canonical `pcb_gen.order_state()` + `pcb_mfg/power.json` bound to `boardSha256`, unified `supply_v=None` auto-detection, MOSFET-switched external connector load warnings, structured `printHints` / `printers.plate_hint()`, canonical `exports.shopping_list()`, and removed 5 unused legacy viewer files.

---

## [0.2.0] – [0.2.11] - 2026-12-30 to 2026-12-31

- Shipped Pure-Rust `t3-pcb` v0.2.0–v0.2.1 (SOIC/SOP, TSSOP, QFN/DFN/LGA, QFP, DIP/Pico, SOT-223, `custom` pads, 0.125–0.5 mm adaptive grid, `widthMm`/`powerWidthMm` variable trace widths, `imu_servo_controller` 12-ch PCA9685 + BMI270 template, broad power-rail short & LCSC catalog guards).
- Fixed Gmsh `SIGPIPE` restoration, curved KiCad board arcs (33/33 watertight), 60× faster `planHand`, FEA bending cap, failed-circuit inspect-only ZIP gating, and zero-`vh` inline `t3_preview.html` cards for T3 Code `html_render`.
