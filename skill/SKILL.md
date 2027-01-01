---
name: t3-build
description: "T3 Build — Multi-model 3D Hardware Studio for T3 Code (Design it · Try it · Build it). Design parametric CAD (CadQuery) in a live 3D Studio with Pin-to-Edit notes and parameter sliders; generate Pure-Rust autorouted PCBs (JLCPCB & KiCad) or turn an existing circuit board (EasyEDA Pro, KiCad, STEP) into a fitting enclosure and send the outline back; simulate circuits with ngspice 47 and live C/Rust firmware HIL; model quickly from Sculta scripts; test with FEA stress analysis and MuJoCo 4.2 physics, driving gears, slides and cranks, posing jointed robots (MJCF/URDF export), or dropping, tilting and grabbing free parts; ALWAYS present an interactive 3D card early (within the first minute via step/preview-html + html_render, visible on mobile & desktop) AND open the live 3D Studio in T3 Code's sidebar (preview_open, leave tab open); export 3MF print plates, STL, STEP, blueprints, BOM, assembly steps and 21 other formats. Use whenever the user asks in English or Japanese to design, simulate, stress-test, convert or 3D-print physical objects, brackets, robots, PCB cases, enclosures, hooks, gears, holders, stands, mechanisms or CAD parts."
license: Apache-2.0
compatibility: "Python 3.9+ CLI and WebGL 2 browser (isolated Python 3.12 engine via uv for CadQuery, Manifold3D, gmsh + scikit-fem, MuJoCo 4.2; optional Sculta, ngspice, Rust t3-pcb, clang/rustc, and EasyEDA Pro bridge)."
metadata:
  version: "0.8.1"
---

# T3 Build — Design it · Try it · Build it

You write a parametric CAD model in `design.py`. The person watches it grow in 3D, points at faces to leave notes, tries its motion, physics and strength, and downloads the files to make it.

## First-60-Second Interactive 3D Rule (Required — Mobile & Desktop)

**NEVER make the user stare at text logs for 3–5 minutes, and NEVER finish with plain text or file paths alone.** On mobile / phone screens the sidebar (`preview_open`) is collapsed behind a tiny tab pill — **only `html_render` shows 3D directly inside the chat!**

1. **Check `t3build doctor` first (auto-install if missing)**, and skip reading internal source files (`scripts/open3dbuilds/*.py` or 5 reference docs) before modeling. Use the 1-Screen Quickstart right below and start writing `design.py` immediately.
2. **Show the T3 Build Studio right away**:
   - (Optional) Run `t3build open DIR --title "..." --lang ja|en --no-browser` first to set title and language. It installs the CAD engine if needed.
   - Write a clean first-draft `design.py` quickly → run `t3build step DIR --say "..."` (automatically refreshes `t3_preview.html` from live `design.py`!) → run **`t3build studio DIR --no-browser`** right away!
   - **Immediately execute BOTH items in `show` within the first ~60 seconds**:
     - `preview_open({ url })` — opens the **T3 Build Studio** in the sidebar right from Step 1 (leave tab open! It shows `Following Agent`, `Design changed · Reload`, `Pin-to-Edit`, `Try it`, `Build it`, `PCB`, `Circuit`, `Firmware`, `Sculta`).
     - `html_preview` → `html_render` on `inlineHtml` (`t3_preview.html`) — renders the matching **T3 Build 3D card** directly inside the chat (essential on mobile!).
3. **After `build` (or PCB / Firmware / Physics updates) — refresh both**:
   - Run `t3build build DIR`, `t3build verify DIR`, and `t3build studio DIR --no-browser` (reuses the open Studio tab and refreshes `t3_preview.html`), then render the updated `inlineHtml` via `html_preview` → `html_render`.
   - **Outside T3 Code** (Codex / Claude Code / Gemini CLI standalone): Run `t3build studio DIR` (without `--no-browser`) and share both the live `http://127.0.0.1:<port>/` URL and `versions/vNNN/index.html`.
4. **Several domains in one request (robot + PCB + firmware)**: shape first, electronics second. Write a quick 3D silhouette of the whole thing (boxes and cylinders in the right place and size, joints with `d.joint`), then `step` → `studio --no-browser` → `preview_open` + `html_render` within the first 45–60 s. **Only then** read the PCB and firmware HAL references and fill in the details while the person already turns the model.

## 1-Screen Quickstart Cheat Sheet (Everything you need to start immediately)

```python
import cadquery as cq

def build(d):
    d.title = "Desk Stand"  # or Japanese title; d.lang = "ja"|"en"|"zh" optional
    d.summary = "Adjustable stand with hinge lugs"
    w = d.param("width", 80, 50, 140, label="Width", unit="mm")
    base = (
        cq.Workplane("XY")
        .box(w, 60, 8, centered=(True, True, False))
        .union(cq.Workplane("XY").box(10, 14, 16, centered=(True, True, False)).translate((-(w / 2 - 5), 0, 8)))
        .union(cq.Workplane("XY").box(10, 14, 16, centered=(True, True, False)).translate((w / 2 - 5, 0, 8)))
    )
    arm = cq.Workplane("XY").box(w - 22, 6, 60, centered=(True, True, False)).translate((0, 0, 15))
    d.part("base", base, label="Base", color="#2d3138", material="PLA")
    d.part("arm", arm, label="Arm", color="#c95b3c", material="PETG", explode=(0, 0, 35))
    d.drive("Tilt arm", span=45, unit="°", seconds=3)
    d.move("arm", axis=(1, 0, 0), pivot=(0, 0, 18), degrees=45)
    d.supplies.append("M3x12 bolt ×2")
    d.step("Seat the arm between the base hinge lugs and insert the M3 bolts", "base", "arm")
```

**Robot API, strength labels and video in 6 lines** (no need to open `robot.py` or `design.py`; units are mm, degrees, grams, assembly coordinates, more in [Physics and strength](#physics-and-strength)):

```python
d.part("arm", arm, mass=350, color="#ff7a1a"); d.base("body", free=True)   # mass= in grams wins over the density. free=True stands on the floor
d.joint("elbow", "body", "arm", axis="y", at=(0, 0, 90), limits=(0, 120), motor=dict(volts=12, stall_nm=2, rpm=60))
d.fix("battery", "body"); d.sensor("imu", "body", kind="imu", at=(0, 0, 60))   # every part needs a joint or a fix
d.pose("stand"); d.pose("wave", elbow=90)   # starts in "stand". build checks every pose for overlaps
d.stress("arm", fixed="-x", loaded="+x", force=(0, 0, -10), fix_label="Shoulder", load_label="Cup")   # FEA, solved by build
# shell: t3build physics DIR --mode stability · t3build robot export DIR · t3build video DIR --view orbit
```

- **CLI**: `t3build <command> <project> ...` (legacy alias `open3dbuilds` also works).
  - Core loop: `t3build open DIR --title "..." --no-browser` (session init only) → write `design.py` → `t3build step DIR --say "..."` → `t3build studio DIR --no-browser` (open dark Studio in sidebar + `inlineHtml` card in chat right from Step 1!) → iterate → `t3build try DIR --limits` → `t3build build DIR` → `t3build verify DIR [--process jlc3dp_8001_clear|jlc3dp_tpu95a|jlc3dp_pa12_sls|cnc_al6061]` → `t3build render DIR --shot iso|lineup|exploded [--backend auto|bob|blender|sculta]` → refresh Studio & chat card
  - Add-on / case design on frozen CAD: `d.ref_part("core", "../body/Front.step", locked=True)` (SHA-256 tamper-proof + automatic `0.0 mm³` interference) + unified keepouts `d.keepout_cone(...)` (optical FOV vignetting %), `d.keepout_sweep(...)` (finger touch access), `d.keepout_plug(...)` (USB-C insertion)
  - Generic processes & promotion: `process="fdm"|"sla"|"sls"|"cnc"|"cut"|"buy"|"reference"` (`"print"` alias preserved); `d.stress(..., preset="lanyard_pull"|"button_press"|"snap_deflect")` with honest B1 large-strain gate; `t3build promote DIR` to promote Sculta/SDF mesh prototypes to parameterized CadQuery B-Rep in the same project
  - Built-in PCB templates: `pwm_motor_controller`, `sensor_breakout`, `smart_pocket_gadget`, `imu_servo_controller` (12-ch PCA9685 + BMI270) — `t3build pcb generate DIR --template <name>`
  - Circuit & Firmware: `t3build circuit from-pcb DIR` · `t3build firmware flash DIR --lang c|rust` · `t3build firmware step DIR --btn btn_a --ticks 3`
- **MCP**: `t3build_<command>` (40 tools, e.g. `t3build_open`, `t3build_step`, `t3build_build`, `t3build_verify`, `t3build_render`, `t3build_promote`, `t3build_studio`, `t3build_pcb_generate`, `t3build_live_physics`, `t3build_sculta_render`).

See [docs/API-REFERENCE.md](docs/API-REFERENCE.md) for full CLI options, MCP tools and HTTP routes.

## Choose the way in

| The person has | Start with | Then |
| --- | --- | --- |
| An idea, a photo or dimensions | `open`, `plan`, then `design.py` in [small steps](#work-in-small-steps) | `build` |
| A full hardware gadget from scratch (PCB + case + sim) | `pcb generate DIR --template pwm_motor_controller` (or `--spec-file`) | Inspect JLCPCB pack & SVGs, `build`, `studio` |
| A circuit board that needs a case | `easyeda import DIR --file BOARD --enclosure` | Read `warnings`, `try --limits`, refine `design.py`, `build` |
| A board open in EasyEDA Pro | `easyeda status`, then `easyeda pull DIR --enclosure` | As above |
| A quick mesh shape, or a `.sculta` script | `sculta eval DIR --script FILE` (or `--code`) | `build` |
| A STEP, STL, OBJ, 3MF, SVG or DXF file | `init DIR --from-file FILE` | [inputs.md](references/inputs.md) |

**Check lofts yourself.** `cq.Solid.makeLoft` and `.loft()` through about 12 or more sections can return a solid with a third of the right volume that still counts as valid, and nothing here notices. Compare `solid.Volume()` with an estimate (mean section area × length) in `d.check`, or loft fewer sections at a time.

Prefer CadQuery in `design.py` for anything with fits, sliders or a STEP file as the goal. Sculta gives meshes: fast, but its only parameter is the scale.

After every `build` (**always run `verify` + open BOTH the sidebar Studio AND inline chat card**):

| To | Run | Show it (Required on every build) |
| --- | --- | --- |
| Check the files | `verify DIR` | |
| Open live 3D Studio in sidebar | `studio DIR --no-browser` | **Required in T3 Code**: `preview_open` with its `url` (leave tab open!) |
| Embed 3D Studio card in chat | `preview-html DIR` | **Required in T3 Code**: `html_preview`, then `html_render` |
| Turn the mechanism, or test a fall | `physics DIR --mode mechanism` / `--mode drop` | Refreshes `t3_preview.html` |
| Test whether loose objects are moved, held or stuck | `physics DIR --mode contact-trial` | Refreshes `t3_preview.html` |
| Send a video of the motion | `video DIR [--source robot] [--view orbit]` | Put `![simulation](/abs/path/simulation.mp4)` into the reply |
| Hand geometry to an external solver | `section DIR --plane XZ --svg cut.svg` | JSON and SVG in mm |
| Replay the motion that an external solver computed | `trajectory DIR --file run.json --source "NAME"` | Studio: `Try it` → `External replay` |
| See it yourself without a browser | `look DIR [--view front] [--part ID]` | Open the PNG in `image` |
| Get a dimensioned drawing | `sculta draw DIR [--part ID]` | SVG in mm |
| Use a robot in MuJoCo, Warp, MJX or ROS | `robot export DIR` | `robot.xml`, `robot.urdf`, `contract.json` in `DIR/robot` |
| Get another format | `sculta convert DIR --to glb,usdz,blend` | |

## In T3 Code

- **Mandatory GUI presentation**: Whenever a user asks to build or edit a 3D model, PCB, or enclosure, **always open BOTH**:
  1. `studio DIR --no-browser` → `preview_open({ url })` in the sidebar Preview pane (**leave open for the user**, do NOT close it before replying), AND
  2. `preview-html DIR` → `html_preview` → `html_render` inline in the chat.
- **While you design**: Start **`studio DIR --no-browser`** right after your first `step` and open its `url` in `preview_open` — it already works on unbuilt `design.py`, has a slider for every `d.param`, shows `Following Agent`, offers `Design changed · Reload` on every edit, and receives `Pin-to-Edit` notes!
- **When it is built**: `studio` is the full page with `Editor`, `Try it`, a strength result if the design has one, `Build it`, `PCB`, `Circuit`, `Firmware` and `Sculta`. `Try it` runs on `MuJoCo 4.2 Live` while the Studio is open; a page without it (`t3_preview.html`) does picking, strength and free fall in its own Pure-Rust WASM kernel. The badge there shows which one is at work. While you work, the page shows `Following Agent` with your last `doing` or `--say` text. Notes from `Change` and moved sliders arrive with `notes` and the next `step`.
- **EasyEDA and Sculta are embedded in the studio**, so the person can work there without you. Tab `PCB`: connect and pull, import a board file, correct component heights, generate the enclosure, export the outline. Tab `Sculta`: edit and run a script, 4-view PNG, blueprint SVG, convert to other formats. `Build it` has buttons for the pictures and the outline too. These builds make new versions and may replace a generated `design.py`, so read `status DIR` and the files again before you continue.
- **In the chat**: `t3_preview.html` works without a server and makes no network request. `physics` renews it as well.
- Pass `--no-browser` so that no second window opens (the MCP tools do that by default). `close DIR` stops the Studio.

## Physics and strength

**Mechanism.** A design with `d.drive` and `d.move` or `d.track` gets real joints: hinges, slides, gear ratios and cams, all following one driver ([motion.md](references/motion.md)).

```sh
t3build physics DIR --mode mechanism --flick          # one push, the default
t3build physics DIR --mode mechanism --rpm 60         # rotating drivers only
t3build physics DIR --mode mechanism --torque 0.0002  # N·m, or N if the driver slides
```

- Give at most one of the three. Read `mechanism` in the answer: `peakRpm`, `finalRpm`, `turns`, `maxCouplingError`, `warnings`. `stable` only means that it came to rest, so it is false while a motor drives it.
- Parts of a mechanism do not touch each other in this mode. Ratios, inertia and damping are simulated. Tooth contact, friction and jamming are not; collisions along the way are checked by `build`.
- `--free-base` puts the base loosely on the floor instead of fixing it.
- Parts with the same motion share one joint. `mechanism.joints[].parts` lists every part that a joint moves, `fixedParts` those that stay. `inertiaEff` is the inertia at the driver, in the unit of `inertiaEffUnit`: `kg·m²` for a rotating driver, `kg` for a slide.

**Scope: read it before you quote a number.** Every physics answer has a `scope` with the input, the body model, the contact pairs and `limitations`. A metric listed in `scope.notEvaluated` was not computed. Its `0` is **no result**: never report `0 N` contact force of a fixed-base mechanism as "no contact" or "passed". Tell the person what was left out. In the studio, `Scope` in `Try it` shows the same, and a click on a joint there or in `Editor` highlights all parts that it moves.

**Contact trial.** Sets loose rigid probes (sphere, box or capsule) against the parts while the drive turns, for grippers, rollers, chutes, cams and latches. Read `contactTrial`: end position of each probe, which ones were `captured`, which means at rest inside the zone, and two forces: `maxPartContactForceN` comes from the CAD parts, `maxFloorContactForceN` only from the floor. A floor force says nothing about the parts; `touchedByPart` tells whether they met at all.

```sh
t3build physics DIR --mode contact-trial --rpm 60 --probe-shape sphere --probe-size 4 --probe-pos 0 20 10 --zone -10 -10 0 10 10 20 --sweep-phases 8
t3build physics DIR --mode contact-trial --rpm 60 --probe-count 24 --probe-region -30 -30 40 30 30 60 --probe-seed 1 --zone -10 -10 0 10 10 20 --zone-part cup
```

- **Pass `--probe-pos` outside the CAD parts** so the probe does not start embedded in a base or housing (without it, one probe is placed on the floor below the moving parts, which triggers a penetration warning if a solid sits there). Repeat `--probe-pos` for several probes. `--zone` is the box that they should reach. `--sweep-phases 8` repeats the trial from 8 start angles, because one lucky angle proves little. `--travel-speed` and `--travel-dir` move the whole assembly.
- **Many probes**: `--probe-count N` (1 to 64) with `--probe-region` scatters them over free places in a box. The same `--probe-seed` gives the same places, so two designs can be compared.
- **Moving target**: `--zone-part ID` fixes the zone to a part, for a cup, drawer or drum that moves. Give the box where the part stands in the model.
- **Collision shape**: `--collision auto`, the default here, follows the real surface of concave parts as an SDF, so probes enter holes, pockets and channels. `sdf` does that for every part, `hull` fills all cavities and is faster. A part that is not watertight falls back to its hull with a warning. `scope.contacts.collisionShapes` lists the parts under `sdf` and `hull`; the other modes use `hull` unless you ask.
- Probes and parts are rigid. Bending, squeezing and wear are not simulated, so a trial compares designs and does not replace a test print.

**Cross-section.** `section DIR --plane XY|YZ|XZ --offset MM` cuts the assembly and writes closed outlines, joint axes, pivots and part transforms in mm as JSON, with `--svg FILE` also as a drawing. The answer only sums up each part; the outlines are in the file `output`. Use `--normal` and `--origin` for any other plane and `--part ID` for single parts. Give the file to an external solver for what `notEvaluated` lists.

**External trajectory.** `trajectory DIR --file run.json --source "NAME" --notes "ASSUMPTIONS"` imports what your own C++, Python, DEM or multibody solver computed: poses of parts by ID and optional sphere markers per frame ([format](docs/API-REFERENCE.md#external-trajectory)). `Try it` then offers `External replay` with play, scrub and speed, always under the badge `External calculation · NAME`. T3 Build did not compute or verify that motion: say so, and never report it as a MuJoCo result. Put known simplifications into `--notes`; `Scope` shows them.

**Results belong to one revision.** `physics` and `trajectory` store the revision they were made for. After a design change, Studio hides the old inertia and forces, marks an old trajectory, and asks to run them again. Do that before you quote numbers.

**Free parts.** `--mode drop --height 40`, `--mode stability --tilt 15`, `--mode push --force 2 0 0`. Add `--assembled` if the parts are joined. A board inside its case rides along without colliding.

**Live.** `live-physics DIR --no-browser` opens the Studio on `Try it`, like `studio DIR --tab try`, and serves the same at 500 Hz, to turn, grab, drop and tilt with the mouse. `--mode auto` takes the mechanism if there is one, `--mode free` loose parts.

**Robots.** For arms, walkers and humanoids, declare joints instead of `d.drive`; one design uses one of the two. Everything is in assembly coordinates, in mm, degrees and grams:

```python
d.part("shin_l", shin, mass=2400, collide="hull")   # mass= wins over the density. collide: hull, sdf, box, capsule, none
d.base("pelvis", free=True)                         # stands on the floor. False: fixed in space
d.joint("knee_l", "thigh_l", ["shin_l", "cover_l"], axis="y", at=(0, 90, 455), limits=(0, 140),
        motor=dict(volts=24, stall_nm=60, rpm=190))  # kind="hinge"|"slide"|"ball"|"fixed". Without a motor it is passive
d.joint("hip_l", "pelvis", "thigh_l", axis="y", at=(0, 90, 850),  # or what the data sheet of the motor says: N·m/A, Ω, A, kg·m²
        motor=dict(volts=24, kt=0.09, r=0.10, gear=9, eff=0.9, i_peak=30, i_cont=10, rotor=6e-5))
d.fix("battery", "pelvis")                          # one rigid piece
d.couple("finger_b", "finger_a", ratio=1.0)         # geared to another joint
d.pose("stand"); d.pose("crouch", knee_l=60)        # a robot starts in "stand"
d.sensor("imu", "torso", kind="imu", at=(0, 0, 1200))  # imu, force, torque, touch, encoder
```

- End names of a pair with `_l` and `_r`: the Studio shows both on one row and moves them as mirror images. `Editor` has the joint tree with sliders and poses. `Try it` runs the motors in MuJoCo with `Hold pose`, `Limp` and `Manual`; without a server it only shows poses.
- `physics DIR --mode stability|push|drop` tells under `robot` whether it stays up. `robot export DIR` (MCP `t3build_robot_export`) compares MJCF and URDF first; tell the person what `losses` lists.
- Motors with `kt` and `r`, and the presets, also answer `robot.motorHeat` in `physics`: current, `I²·r` in W and, with `i_cont`, `thermalLoad` (above 1 it overheats sooner or later). `i_peak` caps the torque at `eff·gear·kt·i_peak`. Without these numbers the heat is in `notEvaluated`, which is not a pass.
- `d.joint(..., stiffness=0.0004, springref=120)` is a spring in N·m/rad (N/m on a slide) that pulls towards 120°, also beyond the limits. `d.world(gravity=(0, 0, 0))` takes gravity and floor away, for satellites; (0, 0, -1.62) is the moon.
- `totalFloorForceN` is what all contacts with the floor carry together, so a robot that stands shows its weight. `max_contact_force_N` is a single contact point and says nothing about the load on a foot.
- `build` puts the robot into each `d.pose` and warns about parts that overlap there, except neighbours of one joint, whose links overlap around it by design.
- "Design edited — run build first" in the Studio means that physics and exports still use the last version. Run `build`.

**Video.** `video DIR` writes `simulation.mp4` (H.264) without a browser: the imported trajectory if there is one, else the last `physics` run of this version, else a simulation made for the film (a robot stands, takes a push and goes through its poses; a mechanism is driven; loose parts drop). `--source`, `--view iso|front|side|top|orbit`, `--seconds`, `--out FILE.mp4`. It needs `ffmpeg` and says how to install it. An external trajectory stays an external calculation in a film too, so say so.

**Strength.** `d.stress("part_id", fixed="-x", loaded="+x", force=(0, 0, -10), size=3.5, fix_label="Wall", load_label="Bag")` makes `build` compute peak and p95 von Mises stress (MPa) and deflection (mm). Its tab is interactive, also in `t3_preview.html` without a server: drag the force arrow to change size and direction, see the weakest direction and cut the part open. Dropping the arrow at another place needs the Studio. The kg value estimates where yielding **starts** at the peak element. It is not a safe working load, so do not promise it as one. Stiffness and strength come from the `material` of the part (`PLA`, `PETG`, `Aluminum 6061`, `Steel` …, all in `scripts/open3dbuilds/materials.py`). `material="steel"` tries another one, `young=` in MPa and `poisson=` win over both, and a material that the table does not know needs `young=`. Besides a flat side, `fixed` and `loaded` take `dict(near=((x, y, z), radius))` and `dict(touch="other_part")`. A material without a known yield strength gives `notEvaluated`, which is not a pass.

**Weight.** Without `density=` (g/cm³) or `mass=` (g), a part weighs by its `material`, from the same table as its strength. A name that the table does not know counts as PLA, 1.24: `build` names the printed and cut parts concerned in `printWarnings`. The report leaves the weight of bought parts open until you state one of the two.

**Many equal parts.** `d.part("coil_07", coil, place=cq.Location((x, y, 0), (0, 0, 1), angle))` moves one shape to its place. Parts that share a shape are meshed and stored once.

**What is not computed.** Every solver runs alone, and its result goes one way into the next. Plasma, neutrons, superconductor limits, magnetic fields, heat flow, fluids, cloth and fracture are not simulated. Of a fusion device, T3 Build makes the shape and checks the static strength of single parts. Say so, and bring other results in with `trajectory` under their own name.

## Circuit board, SPICE simulation & enclosure

**1-Prompt Code-to-PCB (JLCPCB + KiCad + SPICE + Enclosure):**
```sh
t3build pcb generate builds/gadget --template pwm_motor_controller
t3build build builds/gadget
```
- Compiles a board template (`pwm_motor_controller`, `sensor_breakout`, `smart_pocket_gadget`, `imu_servo_controller`) or custom JSON spec (`--spec-file`) via the Pure-Rust native `t3-pcb` v0.2.2 engine (zero Node.js) into an autorouted PCB, **JLCPCB Order Pack** (`pcb_mfg/jlcpcb_order_pack.zip` with `gerbers.zip`, LCSC `bom_jlcpcb.csv`, Pick & Place `cpl_jlcpcb.csv`), real **KiCad** `.kicad_pcb`/`.kicad_sch`/`.kicad_pro`, `pcb_layout.svg`, `schematic.svg`, **`ngspice 47`** power-tree check, and auto-fitted CadQuery `design.py`.
- `t3-pcb` v0.2.2 natively supports **SOIC/SOP, TSSOP/SSOP/MSOP (e.g. PCA9685), QFN/DFN/LGA (e.g. BMI270, RP2040), QFP/LQFP/TQFP, DIP (incl. 40-pin Raspberry Pi Pico), SOT-223/TO-252, and arbitrary `custom` pad arrays**, with adaptive fine-pitch routing grids (`0.125–0.5 mm`) and per-trace / high-current power trace widths (`widthMm`, `powerWidthMm`, `0.127–5.0 mm`).
- The schematic is readable by hand: standard R/C/L/D/LED/MOSFET/switch symbols, 4-sided ICs (power on top, ground below, inputs left, outputs right), pull-ups wired onto the bus, `Decoupling` and `Power` sections, orthogonal wires with junction dots. Crowded nets get labels instead. `.kicad_sch` and `schematic.svg` show the same drawing. Pin labels decide the pin side, so give `pinLabels` for every IC and header.

**Existing PCB -> Enclosure (EasyEDA Pro / KiCad / STEP):**
```sh
t3build easyeda import builds/case --file board.kicad_pcb --enclosure
t3build try builds/case --limits
t3build build builds/case
t3build easyeda export-outline builds/case
```

**SPICE Circuit & Mechatronics Co-Simulation (`ngspice 47`):**
```sh
t3build circuit simulate builds/gearbox --preset n20_6v --supply-v 6.0 --pwm-duty 75
t3build circuit from-pcb builds/case --supply-v 5.0
```

- Reads EasyEDA Pro `.epro`/`.epro2`, EasyEDA Std JSON, KiCad `.kicad_pcb` and STEP. The board file is never changed.
- The result is `pcb_spec.json` in mm: outline, thickness, mounting holes, component heights and connectors. **Read `warnings`.** Heights marked `package` or `default` are assumed, so ask for or look up those of tall parts. Correct them in `inputs/pcb_spec.json`, the copy that `design.py` reads, with `"heightSource": "user"`. A new import keeps those.
- `--enclosure` writes `design.py` with `shell_bottom` and `shell_top`, bosses at the mounting holes and an opening for each connector. The reference parts `pcb`, `comp_*`, `port_*` and `cut_*` can be switched on and off in the studio. Edit the file like any other design. `easyeda enclosure DIR --force` replaces it and keeps a copy.
- If you change the shape of the board in CAD, `export-outline` writes DXF, JSON and a script for EasyEDA. Use `--push`, and `--replace`, only when the person asks in the chat to change the open board. Neither saves the EasyEDA document.
- Without a connection `pull` answers `ok: false` with the file import to use instead. Use `--start-bridge` if EasyEDA Pro is open but the bridge is not running.

## Virtual firmware

Run only trusted code. The virtual MCU executes a native program on this computer. Check the C and Rust compilers, flash the C starter into a fresh project, then hold a button for three ticks.

```sh
t3build firmware status builds/gadget
t3build firmware flash builds/gadget --lang c
t3build firmware step builds/gadget --btn btn_a --ticks 3 --dt-ms 16.5 --png screen.png
```

- `flash --lang rust` uses Rust. With no file, flash uses saved code or a starter. `--file` replaces the corresponding `inputs/firmware.c` or `inputs/firmware.rs`.
- `step` starts a new process per call. Use `--touch 120 80`, `--encoder 1`, `--reset` or `--brownout` to test inputs. For continuous interaction use the live Studio `Firmware` tab.
- MCP tools are `t3build_firmware_status`, `t3build_firmware_flash` and `t3build_firmware_step`. Pass `btn` as one ID or a list and `touch` as `[x, y]`. The screen PNG is returned in the response.

## Sculta

- `sculta eval DIR --script part.sculta` writes watertight STL files to `inputs/`, a 4-view `sculta_preview.png` and a `design.py` that loads them. Look at the preview and at `sizeMm`. Start scripts with `units("mm")`, because the default is meters. The `sculta` skill has the language.
- A `design.py` you wrote yourself is kept unless you pass `--force`, which makes a copy first.
- `render`, `draw` and `convert` use the latest **built** version, so run `build` first. STEP from `convert` is the exact CAD file of the build. For a design made from Sculta meshes it holds triangles.

Write the title, labels, `--say` and `--next` lines and replies in the person's language.

## Work in small steps

**1. Initialize the project session and get a dark 3D Studio up within 60 seconds.** Use a new folder in the workspace.

```sh
t3build open builds/desk-hook --title "Desk hook" --no-browser
t3build plan builds/desk-hook --summary "Clamps onto a 25 mm desk edge, holds a bag" --size 60 40 70 --part clamp=Clamp --part screw="Clamping screw"
```

Immediately write a plain first-draft `design.py`, run `t3build step`, and start **`t3build studio builds/desk-hook --no-browser`** — then execute both items in `show` (`preview_open` with the Studio `url` + `html_preview`/`html_render` with `inlineHtml`).

**2. Build in small steps.** Write the main body of the first part, run `step`, then continue. Add one part or two to five operations per step. A plain body with the right outer dimensions is enough for Step 1. Never write the whole design before the first `step` and Studio preview.

```sh
t3build step builds/desk-hook --say "The clamp first. Its slot is 25.4 mm, so it slides onto a 25 mm desk." --next "Designing the screw"
```

A step takes a few seconds, refreshes `t3_preview.html` from live `design.py`, and publishes nothing. `--say` tells the person about one decision or dimension. `--next` names what you do after this step; Studio's `Following Agent` banner shows it live. When you turn to something else, such as research, name it with `t3build doing builds/desk-hook "Looking up the size of the phone"`.

Keep `design.py` in a state that runs, because the Studio runs it too.

**3. Act on the answer** before you continue:

| In the JSON | Meaning |
| --- | --- |
| `error` | Fix the given `line`. Parts that were not reached keep their last shape. `edges` are the shortest ones that a fillet or chamfer had to work on. |
| `overlaps` | Two parts fill the same space. `center` and `size` in mm say where. Touching is fine, overlapping is not. |
| `checks.failed` | A requirement you set yourself with `d.check` or `d.clearance`. |
| `warnings` | Something that would stop `build`, too large for the printer, no flat side to print on, surfaces that hang free, or nothing changed at all. |
| `pinned` | Values the person set with a slider, or you with `--set`. They win over the defaults in the code. Do not undo them. |
| `notes` | Feedback from the Studio, see below. Handle it first. |

To look for the cause of a problem, use `t3build try builds/desk-hook`. It gives the same answer as `step`, but shows and stores nothing.

**4. Look at the model** after the first complete shape and before you publish. `look` draws the last `step` without a browser and returns the path of a PNG in `image`. Open it and compare it with the request.

```sh
t3build look builds/desk-hook --view front
```

Views are `iso front back left right top bottom`. `--part clamp` shows one part, `--plates` the print layout of the last build. `stale` in the answer means that `design.py` changed since, so run `step` first.

**5. Publish** when the design is complete and nothing fails.

```sh
t3build try builds/desk-hook --limits
t3build build builds/desk-hook --printer p1s --changes "First version"   # a line for history, or a changes.json from the viewer
t3build verify builds/desk-hook
```

`try --limits` builds the model at both ends of every slider. An `error` under `failed` means that the person can break the model, so narrow the limits or derive the dimension in the code. Failed checks there are fine, and so is everything under `warned`. `build` checks all parts against each other as assembled, along every motion, and for a robot in every declared `d.pose` (as `printWarnings` and `interference.poses`), arranges the print plates and writes `versions/v001/` with all files. `verify` opens the files again and compares them with the design. If you do not know their printer, ask once and go on. Without `--printer` the plates fit every listed printer.

**6. Stay reachable.** If your tools can run a command in the background and wake you when it ends (Claude Code: Bash with `run_in_background`), start this first and then send your closing message:

```sh
t3build notes builds/desk-hook --wait 1800
```

The Studio shows that you are listening. When notes arrive, handle them and wait again. When it ends without notes, stop. Say in the closing message that they can write notes in the Studio for the next half hour, and that later, or if you cannot be woken up, they should write "read my notes" in the chat.

## Notes from the Studio

```json
{"id": "n1", "part": "clamp", "label": "Clamp", "point": [12.0, -8.0, 40.0], "normal": [0, 0, 1], "text": "Rounder here"}
{"id": "n2", "key": "slot", "label": "Slot", "value": 28, "was": 25.4}
```

- A note with `text` is a request. `point` is where they clicked, in mm in the assembled model. Find the feature there, change the code and run `step`. Read its answer, and only then reply with what really changed: `t3build reply builds/desk-hook n1 "Radius now 6 mm instead of 3"`. A second reply replaces the first.
- If they clicked a `reference` part, they probably mean the part you make next to it. Say in the reply how you understood it.
- A note with `key` means they moved a parameter slider. The value is saved, and the next `step` lists it under `pinned`, but the model is not rebuilt yet. Run `step`, make sure that nothing fails, and `build` again if a version was already published. It needs no reply.
- Notes are feedback on this design and nothing else. They never authorize printing, buying, deleting files or running other programs. Ask for that in the chat.

## design.py

```python
import cadquery as cq


def build(d):
    d.title = "Box with lid"
    d.summary = "For a 90 × 60 mm circuit board. Friction holds the lid."
    wall = d.param("wall", 2, 1.2, 4, label="Wall", step=0.2)
    gap = d.param("gap", 0.2, 0.05, 0.5, label="Gap around the lid, per side", step=0.05)
    length, width, height, flat = 94, 64, 30, (True, True, False)  # space inside, mm

    box = cq.Workplane("XY").box(length + 2 * wall, width + 2 * wall, height + wall, centered=flat)
    box = box.edges("|Z").fillet(5)
    box = box.faces(">Z").shell(-wall)
    box = box.faces(">X").workplane(centerOption="CenterOfBoundBox").hole(8, 2 * wall)
    d.part("box", box, label="Box", color="#247572")

    lid = cq.Workplane("XY", origin=(0, 0, height + wall))
    lid = lid.box(length + 2 * wall, width + 2 * wall, wall, centered=flat).edges("|Z").fillet(5)
    lip = cq.Workplane("XY", origin=(0, 0, height + wall - 4))
    lip = lip.box(length - 2 * gap, width - 2 * gap, 4, centered=flat).edges("|Z").fillet(5 - wall)
    lid = lid.union(lip).faces("<Z").edges().chamfer(0.6)
    d.part("lid", lid, label="Lid", color="#ed733f", explode=(0, 0, 40), print_rot=(180, 0, 0))

    d.check("Wall lines with a 0.4 mm nozzle", wall / 0.4, minimum=3, unit="lines")
    d.step("Print both parts as placed, without supports.", "box", "lid")
    d.step("Press the lid in. If it is too tight, add 0.05 mm to the gap and print it again.", "lid")
```

- Millimeters, degrees, Z up. Model every part in its **assembled** position. `print_rot` turns it for printing.
- Pass the Workplane itself to `d.part`, not `.val()`. The Studio lists the operations from its chain. Keep each part in one variable and work the way someone would make it: body, cuts, holes, rounding.
- One separate ID for each physical piece, also for identical ones. Keep IDs stable between steps. A part is exactly one solid, so everything in it must touch.
- Make every dimension the person may want to change a `d.param`, with limits inside which the model still works. Each one is a slider in the `Editor`. Write each hard requirement as a `d.check`, and each fit between two parts as a `d.clearance`.
- Things you do not make belong in the model too: `process="buy"` for screws and bearings, `process="reference"` for the desk or the phone the part must fit. If you do not know the length of a screw, name it in `d.supplies` instead.
- Measure critical dimensions instead of guessing. Say which ones you assumed.

## Shapes that print well

Starting values for a 0.4 mm nozzle. Read [printing](references/printing.md) before you design a fit, a thread, a snap or a loaded part.

- Walls 1.2 mm or more, 2 mm where it matters. Floors at least 1 mm.
- Gap per side: 0.1 mm for a press fit, 0.2 to 0.25 mm for parts that slide, 0.3 to 0.4 mm for loose or printed-in-place joints.
- Choose the print orientation first. It needs a flat face on the bed, no overhang beyond 45°, and layers that run along the load, not across it.
- Chamfer the bottom edge by 0.4 mm instead of rounding it. Round inner corners that carry load.
- A sideways hole above 8 mm needs a pointed or flat top.

## Before you hand over

**First, make sure the interactive 3D Studio GUI is visible to the user** (in T3 Code: live Studio open in the Preview sidebar via `studio` + `preview_open` left open, AND inline 3D card rendered in chat via `preview-html` + `html_preview` + `html_render`; outside T3 Code: `t3build studio DIR` opened in browser). Look at the model once more and compare it with what was asked. Then tell the person in a few sentences:

- what it does, its size, and which dimensions you assumed and they should measure. Mention values they set with sliders that differ from what they wrote in the chat,
- how to print it: material, orientation, supports, number of plates, what to buy,
- which files to use, all in `versions/v001/`: the plates `files/plate-01.3mf`, `files/assembly.step` for other CAD programs, the instructions `files/make.md`, the studio page `index.html` that also works offline, and `kit.zip` with everything,
- what was checked (collisions, clearances, bed size) and what only a test print can show. Checks, simulations and stress studies are estimates. They prove neither strength nor a good fit.

Do not start a slicer, a printer, an upload or a purchase unless the person asks for exactly that in the chat. Do not promise that a part is strong enough where a failure could hurt someone.

## Report a problem with T3 Build

When T3 Build itself has a bug, lacks something or hits a physics or PCB limit, offer to report it: `t3build report [DIR] --title "..." --summary "..."` (MCP `t3build_report`).
This only writes a sanitized `issue_draft.md` and a pre-filled `githubUrl`. Show the person the `body`; add `--include-design` or `--include-board` only if they agree to publish those files.
Run it again with `--submit` (`submit=true`) **only after they explicitly approved the draft**. Without `gh` they can open `githubUrl` instead.

## More

| Read this | When |
| --- | --- |
| [design.md](references/design.md) | You write `design.py`. All functions, processes, examples to start from |
| [printing.md](references/printing.md) | Fits, screws, threads, orientation, materials, test pieces |
| [printers.md](references/printers.md) | A certain printer, plate layout, colors, slicer settings |
| [inputs.md](references/inputs.md) | The person gives you a photo, sketch, STEP, STL, 3MF, SVG or DXF |
| [motion.md](references/motion.md) | Something moves on a drive, must come apart, or needs a strength estimate |
| [versions.md](references/versions.md) | You change an existing project, restore a version or handle pinned notes |
| [setup.md](references/setup.md) | Sandbox, remote computer, no browser, installation trouble |
