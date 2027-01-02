# Changelog

All notable changes to **T3 Build** are documented in this file.
Versioning follows `MAJOR.MINOR.PATCH` and stays in lockstep across `VERSION`, `skill/scripts/open3dbuilds/__init__.py`, `skill/SKILL.md`, `t3build doctor`, and the MCP `t3-build` server (`initialize`).

---

## [0.8.1] - 2027-01-02

Fast, zero-dependency photorealistic studio rendering via **Bob** (`~1.5 MB` single static binary, Metal GPU / multi-core CPU path tracer, MIT) integrated cleanly into `t3build render` alongside Blender Cycles and Sculta fallback — driven by the same single `materials.py` optical table and shared shot/lighting geometry constants.

### Added
- **Bob Path-Tracer Backend (`t3build render --backend auto|bob|blender|sculta`, `render.py`, `commands.py`, `doctor.py`)**:
  - Auto-discovers `bob` (`T3_BOB_BIN`, `PATH`, `~/.local/bin/bob`) and prefers `bob` → `blender` → `sculta` in `--backend auto`, giving ~1 s Metal GPU / ~6 s CPU path-traced studio renders (refraction, Beer-Lambert `depth=` absorption for 8001 clear resin, brushed/anodized metal `aniso=`, matte TPU `rough_var=`, AgX tone mapping, denoising, straight-alpha `--transparent` RGBA PNG) with zero Blender installation required.
  - Pure-stdlib host execution: exports 32°-crease smooth-normal Wavefront `.obj` meshes and the same 20-segment curved studio cyclorama (`studio` / `white` / `dark`), sharing `ANGLES`, `STUDIO_LIGHTS`, `BG_COLORS`, and `_resolve_optical` with Blender Cycles (zero duplicate tables or constants).
  - Full shot parity (`iso`, `front`, `rear`, `closeup --focus`, `exploded`, `lineup` multi-material colorways and 3-angle sheets), atomic temp PNG writes, timeout handling, and OS-specific 1-line `bob` install advice in `t3build doctor` & Sculta fallback.
- **Thermal Properties in Unified Material Table (`open3dbuilds/materials.py`)**:
  - Added `thermal_conductivity_w_mk`, `thermal_expansion_1e6_k`, and `specific_heat_j_kgk` to the single `Material` table with strict B1 honesty (`None` → `notEvaluated` for generic/anisotropic materials such as `RESIN`, `FR4`, `CONCRETE`, `WOOD`, grade-sensitive `TITANIUM` conductivity, and any modified/filled grade such as `PETG-CF` or `Aluminum 7075`).

---

## [0.8.0] - 2027-01-01

Product-grade manufacturing & studio upgrade — turning T3 Build from a prototype tool into a unified design-to-production studio with photorealistic Cycles rendering, tamper-proof frozen CAD references, unified 3D keepout verification, declarative material/process DFM guardrails, honest elastomer FEA, Sculta/SDF-to-B-Rep promotion, and fundamental physics/CLI hardening — all built on the single unified `materials.py` / `scene.py` / `geometry.py` foundation with zero duplicate tables and 100% `v0.6.2`/`v0.7.0` backward compatibility.

### Added
- **Photorealistic Studio Renderer (`t3build render`, `open3dbuilds/render.py`, `doctor.py`)**:
  - Reads built `scene.npz` + `report.json` with zero `bpy` or CadQuery dependency on the host.
  - Primary **Blender Cycles** backend (auto-detects `METAL`/`OPTIX`/`CUDA`/`HIP`/`ONEAPI`/`CPU`, `AgX` tone mapping, OIDN denoising, studio cyclorama, `--shot iso|front|rear|closeup|exploded|lineup`, `--material PART=MAT[:#RRGGBB]|M1,M2,M3`) driven by 7 new optical columns (`ior`, `roughness`, `metallic`, `transmission`, `clearcoat`, `absorption`, `finish`) in the single `materials.py` table (`RESIN 8001`, `TPU TRANSLUCENT`, matte fine-grain `TPU`, sintered `PA12`, anodized `ALUMINUM`).
  - Automatic **Sculta** fallback when Blender is absent or `--fast`/`--backend sculta` is passed, emitting honest `limitations` and OS-specific `installRecommendation` (`brew install --cask blender`, `winget`, `snap`/`apt`) in both `render` and non-blocking `t3build doctor`.
- **Frozen External CAD References & Unified 3D Keepout Volumes (`design.py`, `scene.py`, `geometry.py`, `pipeline.py`, `recorder.py`, `section.py`, `t3_preview.py`, `look.py`, `assets/studio/*.js`)**:
  - `d.ref_part(key, path, *, locked=True, sha256=None, check_interference=True)` imports external read-only STEP/STL/3MF parts (including multi-solid assemblies), records raw-file SHA-256 in `report.json["partMeta"]`, automatically checks `0.0 mm³` interference against physical parts (skipping ref×ref seams), and strictly rejects any 1-byte source modification in `t3build verify`.
  - Single unified `d.keepout(key, shape, ...)` primitive with 3 thin geometric constructors (`d.keepout_cone` optical FOV with `offset_tol` equal-solid-angle vignetting %, `d.keepout_sweep` Ø16 finger touch access, `d.keepout_plug` USB-C plug envelope), evaluated through ONE `rtree`-free engine (`geometry.evaluate_keepouts`) at `build`, independently re-verified from `scene.npz` in `verify`, drawn dashed in `section --include-keepouts`, and toggled as Studio `Locked refs` / `Keepouts` layers.
- **Generic Process Taxonomy, Declarative DFM Guardrails & Order Manifest (`scene.py`, `dfm.py`, `pipeline.py`, `exports.py`, `step.py`)**:
  - Unified `scene.PROCESSES` capability table (`print`, `fdm`, `sla`, `sls`, `cnc`, `cut`, `buy`, `reference`) with 9 shared predicates; `cnc`/`sla`/`sls` skip FDM bed-fit & overhang warnings while staying 100% FEA-eligible.
  - `t3build verify <project> --process <profile>` (`jlc3dp_8001_clear`, `jlc3dp_tpu95a`, `jlc3dp_pa12_sls`, `cnc_al6061`, generic baselines, or custom JSON profile) checks 3D `thin_wall`, `tunnel_collapse` (with bilateral `finish_adder_mm`), `brittle_snap_undercut` (6-axis extraction sweep), `finish_interference`/`tight_clearance`, and emits a 64-char SHA-256 `orderManifest`.
- **Honest Elastomer / Lanyard FEA (`stress.py`, `design.py`)**:
  - Ergonomic presets `d.stress(..., preset="lanyard_pull"|"button_press"|"snap_deflect")`, `peakStrainPct`, `p95StrainPct`, `stiffnessNPerMm`, and Benchmark **B1** small-strain validity gate forcing `verdict="notEvaluated"` (`safetyFactor=None`, `code="large_strain_hyperelastic"`) whenever `peakStrainPct > linear_strain_limit_pct` (blocking false passes on large-deformation TPU snap-on/pull).
- **Sculta / SDF Prototype → CadQuery B-Rep Promotion (`t3build promote`, `sculta_bridge.py`)**:
  - Archives prototype STL into `inputs/promoted/` with SHA-256 and scaffolds a parameterized CadQuery `design.py` with locked `d.ref_part(...)` ghost overlay in the same project & version timeline, plus surface fidelity metrics in `verify`.
- **CLI Version Flag**: Added `t3build -V` / `--version` directly in `commands.py`.

### Fixed
- **Universal Pose-Relative Standing & Airborne Invariant (`physics.py`)**: `_StandLog` now measures baseline standing height by posing a fresh `MjData` in the robot's rest pose (`SUNK = 0.6`), and `_carried(model, data)` requires actual floor/desk contact (`geom_bodyid == 0`) before reporting `settled`/`standing` — eliminating false `fell=True` reports on upright high-drop landings and false `standing=True` passes while floating mid-air in weak gravity; excluded keepout volumes from MuJoCo collision geoms and added bilingual critical-damping hints for undamped passive springs.
- **MCP `switch=False` Forwarding (`commands.py`)**: `P.argv()` now emits `--no-<flag>` for `kind="switch"` when `value is False`, ensuring `default=True` switches like `section --no-include-keepouts` work identically in CLI and MCP.
- **Strict Scene & Stress Validation (`scene.py`, `design.py`, `stress.py`)**: Rejected negative/NaN/bool/str `Body.mass`, required explicit `mass` for open surfaces, hardened `Site(near=/normal=/x_axis=/patch=)` and `vec()`, preserved material `poisson` when `young=` is supplied with `poisson=None`, improved planar extremum / coarse `touch=` error hints, and removed hardcoded density from `skill/assets/imported.py`.
- **Passive Spring Damping Documentation (`design.py`, `API-REFERENCE.md`, `references/motion.md`)**: Documented setting `damping > 0` alongside passive `stiffness > 0` joints so spring-loaded mechanisms settle cleanly.

---

## [0.7.0] - 2027-01-01

Foundational architecture swap ("zero new physics, clean unified core") — replacing scattered material tables, duplicated geometry, and parallel relation dicts with a single first-principles scene model (`Material`, `Body(rest, place)`, `Site`, `Relation`, `State`, `world`), electromechanical actuator modeling, zero-gravity & spring joint support, and Benchmark B2 verification — while maintaining byte-for-byte MJCF backward compatibility with `v0.6.2`.

### Added
- **Unified Single-Table Material System (`scripts/open3dbuilds/materials.py`)**: Single source of truth for material density, yield strength, and stiffness (replacing `TYPICAL_DENSITY`, `YIELD_MPA`, and hardcoded `1.24` assumptions); unknown grades honestly drop yield strength to `notEvaluated`.
- **Unified Scene & Schema 2 (`scripts/open3dbuilds/scene.py`)**:
  - `Body(rest, place)` shared-mesh storage in `scene.npz` (e.g., 18 identical coils stored once instead of 18 copies), transformed cleanly into assembly coordinates at load time.
  - `Site(near=..., touch=..., net=...)` surface/point/mating-face/net selectors with coarse-mesh area inflation guards (rejecting meshes that pick `> 1.5×` the requested `near=` or mating `touch=` area instead of emitting inflated safety factors).
  - Single-list `Relation` (`report.json` schema 2) covering `joint`, `couple`, `fix`, `load`, `contact`, and `motion`, with explicit `notEvaluated` reporting for any scene relations not consumed by a given solver.
  - `State` unified trajectory/pose representation across mechanisms, articulated robots, and free-body simulations.
  - `d.world(gravity=...)` for zero-gravity, lunar, and custom-gravity worlds (with honest refusal of non-robot gravity-dependent `drop`/`stability`/`contact-trial` modes when downward gravity is absent, and browser preview guard for non-Earth gravity).
- **Electromechanical Actuators & Spring Joints (`scripts/open3dbuilds/robot.py`, `physics.py`, `design.py`)**:
  - Physical coil actuator spec (`volts`, `kt`, `r`, `gear`, `eff`, `rotor`, `i_peak`, `i_cont`) with post-clamp copper loss ($I^2 r$), continuous thermal load ratio + overheating warnings when `thermalLoad > 1.0`, explicit `rotor=0` vs `None`, and honest `notEvaluated` when `i_cont` is unspecified.
  - Joint `stiffness` and `springref` for spring-loaded hinges/slides (e.g., CubeSat solar panel deployment).
- **Benchmark B2 Foundational Gate (`scripts/tests/test_b2_foundation.py`, `scripts/tests/v062/`)**: 34 tests verifying single-table materials, shared `Body(rest, place)`, `Site` selection & coarse-mesh refusal, electromechanical actuators & thermal warnings, zero-gravity CubeSat momentum conservation (`≤ 1.1e-6 N·m·s`) and spring deployment (`90.0°`), schema 2 FEA relation single-truth, out-of-order `d.couple` preservation, and byte-identical MJCF backward compatibility against `v0.6.2` snapshots.

### Fixed
- **Audit Hardening (P0 & P1)**:
  - Refused false-PASS `stability` / `contact-trial` / free-base mechanism modes under zero/non-downward gravity.
  - Refused over-inflated `near=` / `touch=` FEA load areas on coarse meshes instead of silently overestimating safety factor.
  - Made FEA read load/constraint parameters directly from schema 2 `relations` (eliminating `studies[]` dual truth), emitted overheating motor warnings (`thermalLoad > 1`), preserved declared `d.couple` order, surfaced unhandled `Scene` relations in `notEvaluated`, and guarded browser local physics under non-Earth gravity.

### Verification
- **Benchmark B1 Honesty Gate (`test_b1_honesty.py`)**: **15/15 PASS**
- **Benchmark B2 Foundational Gate (`test_b2_foundation.py`)**: **34/34 PASS**
- Full Python regression suite, Rust `t3_kernel` & `t3-pcb`, `node --check`, and leak/sync checks verified with 0 failures.

---

## [0.6.2] - 2027-01-01

Honesty & GUI stabilization patch ahead of the `v0.7.0` foundational refactor — closing false-PASS loopholes (Benchmark B1), fixing all Playtester #2 GUI findings, pinning physics dependencies, and hardening volume/density/inertia checks without adding any architectural bloat.

### Fixed
- **Zero-False-PASS SPICE Verification (`scripts/open3dbuilds/circuit.py`)**: Unified transient completion, abort-log, non-finite value, channel-count, and timeout verification inside `_run_ngspice` (deleting 3 duplicate checks) so `circuit netlist` and all other SPICE entrypoints fail cleanly whenever ngspice stops early (e.g., `2.056 / 4 ms`).
- **Explicit `armature=0` Preserved (`robot.py`, `design.py`)**: Distinguished explicit `armature=0` (e.g., reaction wheels whose inertia is already in the `Body`) from `None` (unknown/estimated).
- **Silent Density Assumption Warning (`design.py`, `pipeline.py`, `step.py`)**: Emits explicit warnings in both `step` and `build` when a printed/cut part specifies a non-plastic material name without `density=` or `mass=` instead of silently assuming `1.24 g/cm³`.
- **Consistent Volume Check & Curved-Solid Mesh Fallback (`geometry.py`, `design.py`)**: Runs the same volume check in `step` and `build`, trusting converged two-level mesh volume (`≤ 0.2%` delta) when B-rep volume integration diverges on long closed swept surfaces.
- **Pinned Physics Dependencies & Drift Detection (`doctor.py`, `environment.py`, `requirements-physics.in/.txt`)**: Fixed `t3build update mujoco` so it installs pinned `mujoco` + `websockets` instead of `--upgrade` (which previously bumped `numpy` to `2.6.0` and broke `numba`), and added pin-drift diagnostics in `t3build doctor`.
- **Try it Under-Floor Camera Guard & GUI Polish (`assets/studio/input.js`, `frame.js`, `strength.js`, `drawer.js`, `studio.css`)**:
  - Unified `stayAboveDesk()` constraint across orbit, pan, zoom, and render frames so the camera never dips below the desk plane in `Try it` (verified on PC 1280×800 and Mobile 390×844 across 180–260 px upward drags).
  - Auto-frames the stressed part when opening/switching Strength tabs, scales the force arrow to the part's bounding box, and offsets the Peak Stress callout diagonally with a leader line so the red hotspot is never covered.
  - Enhanced dark-part selection visibility with adaptive warm tint + 2.5 px bright rim; clicking `Parts` smooth-scrolls directly to the parts list (and expands collapsed mobile sheets).
- **Documentation (`skill/SKILL.md`, `skill/docs/API-REFERENCE.md`)**: Fixed `d.stress(...)` example in `SKILL.md` (`young=2400`), documented `makeLoft` volume caution, and clarified honest multiphysics scope.

### Verification
- **Benchmark B1 Anti-False-PASS Gate (`scripts/tests/test_b1_honesty.py`)**: **15/15 PASS** (aborted SPICE across all 4 entrypoints, diverged physics / broken FEA, unknown-yield material `notEvaluated`, and 7 degenerate mesh cases).
- Full test suite: Python (`727` tests, 0 failures), Rust `t3_kernel` (`30/30`), Rust `t3-pcb` (`26/26`), `node --check` (`16/16`), Python 3.9.6 & 3.12 `py_compile`, `t3build doctor` (`0.6.2`), **38 MCP tools**, 0 leaks, 0 B skill diff.

---

## [0.6.1] - 2027-01-01

Hands-on UX & accuracy polish from blind desktop/mobile GUI playtesting, 3 zero-hint real-world robot builds, and external engineering review — fixing all 7 critical Studio UX bugs, adding universal headless **MP4 simulation video export (`t3build video` / 38th MCP tool `t3build_video`)**, raising FEA cantilever accuracy to `<1.2%` of theory, and eliminating Studio startup timeouts.

### Added
- **Universal Simulation Video Export (`scripts/open3dbuilds/video.py`, `t3build video`, 38th MCP tool `t3build_video`)**:
  - Renders headless MuJoCo 4.2 simulation videos (`.mp4` via `ffmpeg`) for mechanisms, articulated robots, free-body tests, or replayed `external_trajectory.json` runs (verified at 960×640 30 fps across gears, humanoids, and external trajectories, with clear `ffmpeg` guidance when absent).
- **1-Click Live Studio Rebuild (`POST /tool/build`, `assets/studio/joints.js`, `studio_tools.py`)**:
  - Added a sticky **Rebuild / 再ビルド** button directly on the `Design edited — run build first` banner in live Studio with live elapsed timer, inline 422 failure diagnostics, automatic reload to the new version, and scroll/camera preservation.
- **Pose Interference Checking & Total Floor Force (`pipeline.py`, `physics.py`)**:
  - `t3build build` now checks part interference across every declared `d.pose(...)` keyframe (non-blocking warning with exact overlap volume) and `t3build physics` reports `totalFloorForceN` alongside compact single-line JSON metrics.

### Fixed
- **Studio Startup 15 s Timeout & Orphan Server (#7)**: Eliminated double `design.py` execution on `t3build studio` startup; reuses a fresh `t3_preview.html` to launch in **0.4–0.5 s** (0 `design.py` runs, byte-identical page), raises cold startup timeout to 60 s, and guarantees zero orphan child servers on timeout.
- **Mobile Touch Scroll-Slider Guard (#1)**: Vertical finger scrolls in the mobile (`390×844`) parameter drawer no longer mutate sliders or fire `/param` POSTs (verified: 0/24 unintended mutations); added per-parameter `↺` reset buttons when values differ from defaults.
- **Honest Fixed-Scale 3D FEA Colormap & Surface Stress Accuracy (#2 & #52 P2-2)**: Fixed the FEA color ramp to `0 → yield strength` (proportional deformation, truthful `Relative scale (material strength not evaluated)` legend for unknown materials), smoothed cross-section cutaway shading, unified weakest-direction threshold to `1.20` in `stress.py`, and improved cantilever beam FEA accuracy (100×10×10 mm, 10 N, theory `6.00 MPa`: `4.53 → 6.02 MPa` at 6 mm, `5.07 → 5.93 MPa` at 3.4 mm; WASM vs Python delta `0.0022%`).
- **3D Force Arrow Clamping & Hit Targets (#3)**: Clamped the FEA force arrow length to `0.28–0.62R` so extreme loads (`0.05×`–`10×`) never fly off-screen, with generous `40 px` mouse / `46 px` touch hit targets.
- **Parts List Scroll & Selection Highlight (#5)**: Clicking any part preserves drawer scroll position and highlights the selected part in 3D while dimming non-selected parts.
- **Gravity Tilt Guard (#6)**: Clamped gravity tilt to `±25°` with camera tracking and auto-leveling before parts leave the desk.
- **Robotics & CLI Ergonomics**: Embedded part RGBA colors, lighting, and `<site group="5"/>` in exported `robot.xml`; added `removedStaleUrdf` warning; fixed `cli.py` stderr truncation so all floating parts are reported in one pass; allowed inline strings in `t3build build --changes "..."`; unified Japanese labels and `"Local physics / ローカル計算"` wording.
- **Cross-Platform Revision Cache & Test Portability (External Review #1, #2, #5)**: Fixed `pipeline.revision()` coarse-mtime same-size rewrite race by hashing small CAD sources (`≤ 256 KB`) directly while caching larger inputs by `(mtime_ns, size, ino)`; relaxed cross-platform OCCT mesh tessellation tolerance on `gears` inertia to `1e-4`; updated stale MuJoCo note in `skill/docs/STRUCTURE.md`.

### Verification
- Full Python test suite: **702 tests** (700 PASS, 2 skip, 0 fail; +41 new tests across `test_video`, `test_robot_studio`, `test_fea_interactive`, `test_studio`, `test_integration`)
- Rust `t3_kernel` (`build.sh --test`): **30/30 PASS**; Rust `t3-pcb` (`cargo test`): **26/26 PASS**
- `node --check` (16/16 JS), Python 3.9.6 & 3.12 `py_compile -W error::SyntaxWarning`, `t3build doctor` (`0.6.1`), **38 MCP tools**, 0 leaks, 0 B skill diff

---

## [0.6.0] - 2027-01-01

True $E=mc^2$ subtractive architecture overhaul — **Universal Robotics & Articulated Mechanisms ("Body")**, **Direct-Manipulation 0.13 ms Interactive 3D FEA**, **Pure-Rust 3D Compute Kernel (`t3_kernel.wasm` + Native)**, **Upgraded Realistic 4-Grip 3D Hand**, **Single Command & Scene Truth**, and **Dead Legacy Canvas Removal (−8,332 LOC)**.

![3D Hand Realism Upgrade — Before (top) vs v0.6.0 Procedural Skin Shader & True 17-Bone Skeleton (bottom)](docs/media/v060-hand-before-after.png)

### Added
- **Universal Articulated Robotics & Mechanism Core (`scripts/open3dbuilds/robot.py`, `design.py`, `physics.py`, `live_physics.py`)**:
  - Added the 6-word declarative robotics API on `Design` in CAD assembly coordinates (mm, degrees, grams): `d.base(part, free=...)`, `d.joint(name, parent, child, kind="hinge"|"slide"|"ball"|"fixed", axis=..., at=..., limits=..., motor=..., damping=..., frictionloss=..., armature=...)`, `d.fix(a, b)`, `d.couple(child, parent, ratio=...)`, `d.pose(name, **joints)`, and `d.sensor(name, part, kind=..., at=...)`, plus `d.part(..., mass=..., collide="hull"|"sdf"|"box"|"capsule"|"none")` and `d.stress(..., fix_label=..., load_label=...)`.
  - Unified legacy `d.move`/`d.drive` mechanisms, free-body tests, and multi-DOF robot graphs into ONE canonical Assembly Graph compiler emitting a single **`robot.xml` (MJCF)** source of truth (zero-rotation assembly subtraction transforms, union-find `fix` contraction, automatic `<connect>` closed-loop closure for 4-bar linkages, actionable `d.fix(...)` / `mass=` validation errors, and exact CAD `<inertial>`).
  - Added **`t3build robot export <project> [--out DIR] [--target warp|mjx-jax]`** and 37th MCP tool **`t3build_robot_export`**, exporting `robot.xml`, `meshes/*.stl`, derived `robot.urdf`, and `contract.json` (`t3build-robot-v1`, `bodyHash`, `interfaceHash`, `losses`, `parity`) with automated MuJoCo 4.2 L1 MJCF↔URDF parity verification (21-DOF humanoid verified: `t=0` `2.27e-13 mm`, FK `3.6e-16 m`, mass matrix `2.2e-15`, 10 s standing max tilt `0.63°`, 30 N push recovery `1.47°` → upright in `2.4 s`; 4-bar linkage error `0.022 mm`).
  - Added Studio hierarchical **Joint Tree (`assets/studio/joints.js`)** with left/right symmetric pair grouping (`*_l`/`*_r`, folding 21 joints into 12 tidy rows), descendant 3D highlighting, pose buttons, joint sliders, live `Try it` controller modes (`Hold pose` / `Limp` / `Manual`), operational-space effective mass `(J M⁻¹ Jᵀ)⁻¹` mouse grab, and a 48,000-triangle whole-scene display budget (21-DOF humanoid `t3_preview.html` is `532 KB` with `0 vh` units).
- **Direct-Manipulation Exact Quadratic 3D FEA (`stress.py`, `studio_server.py`, `assets/studio/strength.js`)**:
  - Solves 3 orthogonal unit-load basis vectors per load `Site` in a single matrix factorization (cutting full design-time FEA build from `8.1 s → 3.9 s`), packing 6 quadratic coefficients per element ($\sigma_{\text{vM}}^2 = \mathbf{f}^\top \mathbf{Q} \mathbf{f}$) so **both load magnitude AND 3D load direction evaluate EXACTLY (`0.0010%` error) in `0.13 ms` in Pure-Rust WASM** — working 100% offline in `t3_preview.html` with interactive cross-section cutaway and zero `"Rough estimate"` delay!
  - Automatically discovers the **weakest load direction** (principal eigenvector of $\mathbf{Q}$ across all elements) with a 1-click jump button.
  - Added cached pre-factorized **`POST /fea/move-site`** (`30–120 ms`) for dragging the 3D force arrow to a new surface location in live Studio, dashed white 3D fixed-face outlines, human-language callout pills, and honest yield-onset load wording (`Starts to yield ~X kg (estimate)` / `約 X kg で変形し始める（目安）`, marking unknown materials honestly as `notEvaluated` instead of assuming `42 MPa`).
- **Pure-Rust 3D Compute Kernel (`scripts/t3_kernel/`, `assets/studio/t3_kernel.wasm`, `assets/studio/kernel.js`) & Upgraded 4-Grip 3D Hand**:
  - Compiled one zero-dependency Pure-Rust crate to BOTH browser WASM (`105.1 KB` gzip+base64) and Python-callable native `.dylib` (`< 1e-6` delta), replacing heavy JS math for room/sight grids, hand grasp planning, BVH ray-picking (`~5 ms → 0.02 ms`, 3,200/3,200 exact match), surface snapping, free-fall stepping, vertex packing, and FEA quadratic/cutaway evaluation.
  - Upgraded the 3D Hand (`assets/studio/hand*.js`, shrunk `752 → 398 LOC`) with a 48-line procedural realistic skin shader (knuckle creases, skin grain, joint warmth, finger shadowing), true 17-bone rigid-length skeleton (`< 0.001%` length drift vs 6.9% shrinkage), per-finger contact closure, and **4 grip archetypes** (`pinch`, `wrap`, `press`, `palm`).
  - Added gzip compression for embedded scene/FEA/WASM/JS payloads, shrinking offline `t3_preview.html` by **11%–36%** even with `t3_kernel.wasm` and interactive FEA embedded!
- **Unified Single-Truth Architecture & Dead Weight Removal (Phases 0 & 1)**:
  - Deleted legacy white canvas (`scripts/open3dbuilds/server.py`, `assets/canvas/`, `assets/viewer/` — **−7,938 LOC**), upgraded `t3build look` to render 1400×1000 PNGs cleanly without a browser, moved `d.param(...)` sliders into Studio Editor, and unified `live-physics` as a thin alias to `studio --tab try`.
  - Consolidated all CLI, MCP (37 tools), and Studio HTTP parameter schemas & defaults into ONE stdlib-only **`scripts/commands.py`** registry (`mcp_server.py` `1,014 → 114 LOC`, zero `add_argument` outside `commands.py`, Python 3.9.6 stdlib-only startup).
  - Consolidated all built part meshes (including `reference` parts) into **`files/scene.npz`** per version (cutting PCB-bearing design physics load from `3.3 s / 1.2 s` down to **`~2 ms`** with zero `design.py` re-execution), moved bilingual (`ja`/`en`) `Answer` scope/warnings to Python, and introduced `Body` / `Site` / `Relation` in `scene.py`.
  - Fixed **#51 P2-1**: Running `physics` on an older built version while `design.py` has unbuilt edits emits an explicit bilingual `unbuiltEdits: true` warning, and Studio `/live-status` distinguishes unbuilt edits (`run build first`) from stale physics (`run physics again`).

### Changed & Compatibility Notes
- **Accurate Concave Free-Body Mass**: Free-body physics (`drop`, `push`, `stability`) now uses exact CAD `<inertial>` mass instead of convex-hull volume (e.g., `slide` `162 g` instead of old overcounted `917 g`; `spindle` `179 g` instead of `340 g`; `gears` `115 g` instead of `177 g`). Stability/push outcomes on concave parts now reflect true physical mass.
- **Unified Canonical Defaults (`scripts/commands.py`)**: Friction unified to `0.6` across batch physics and live `Try it` (was `0.65` in `Try it`), `circuit simulate` duration unified to `12 ms`, `pcb generate` preserves imported boards when template is omitted, and `circuit gadget` is now exposed on CLI.
- **CLI & Legacy Cleanups**: Removed dead `replay` command and white-canvas flags (`--by`, `--from-stdin`); `t3build setup` no longer takes a project argument; CLI argument errors now exit with code `1`; `circuit`/`pcb`/`firmware` errors return structured `{"ok": false, "error": ...}`; `straddlesTarget` replaced by `verdict: "review"`.

### Verification
- Full single-process Python test suite: **661 tests** (659 PASS, 2 skip, 0 fail; +174 new tests)
- Rust `t3_kernel` suite (`build.sh --test`): **30/30 PASS** (WASM byte-identical to source)
- Rust `t3-pcb` suite (`cargo test`): **26/26 PASS**
- Playwright Desktop (1100px) & Mobile (390px) across FEA, Hand, and 21-DOF Humanoid Studio: **0 console errors, 0 `vh` CSS units**; T3 Code `html_preview` verified with WASM + gzip
- `node --check` (16/16 JS), Python 3.9.6 & 3.12 `py_compile -W error::SyntaxWarning`, `t3build doctor` (`0.6.0`), 37 MCP tools, 0 leaks, 0 B skill diff

---

## [0.5.2] - 2026-12-31

Semi-automatic, privacy-first GitHub Issue reporting for AI agents and users (`t3build report` / `t3build_report`) with strict local-path & secret redaction, offline diagnostics, and explicit human confirmation before submission.

### Added
- **Semi-Automatic GitHub Issue Reporting (`scripts/open3dbuilds/report.py`, `t3build report`, MCP `t3build_report` — 36 MCP tools)**:
  - Drafts structured GitHub Issue markdown (`--kind bug|feature|feedback`, `--title`, `--summary`, `--repro`, `--project`, `--include-design`, `--include-board`, `--label`, `--repo`, `--output`, `--submit`) automatically populated with sanitized environment details (`t3build` version, OS, Python, installed optional engines).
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
