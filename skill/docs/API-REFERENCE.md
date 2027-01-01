# API reference

Every command prints JSON. `ok: false` or an error exits with 1. MCP tools run the same command and return the same JSON; they set `isError` when it fails. The types of the MCP arguments are in `tools/list`.

Everything runs on this computer. No command needs an account or key, except `report --submit`. `design.py` is executed, so run only projects you trust.

## CLI and MCP tools

CLI: `t3build COMMAND PROJECT [options]`. MCP: `t3build_COMMAND` with `-` written as `_`, `project` required unless noted.

### Installation and checks

| Command | Purpose | MCP |
| --- | --- | --- |
| `doctor` | Report core and optional engine availability, versions and installation hints. `checks.pins.drift` and `warnings` list engine packages that differ from the locked `requirements*.txt` | CLI only |
| `update [COMPONENT ...]` | Install or update any subset of `mujoco`, `ngspice`, `easyeda`, `pcb`. Omit the list to update all four. `mujoco` installs the locked core and physics packages, which also repairs a drift | CLI only |
| `report [PROJECT]` | Draft a sanitized GitHub issue, see [below](#report) | `t3build_report` |

#### Report

`t3build report [PROJECT] --title TEXT --summary TEXT [--kind bug|feature|feedback] [--repro TEXT] [--include-design] [--include-board] [--label L ...] [--repo OWNER/REPO] [--submit] [-o FILE]`

MCP `t3build_report`: `title` and `summary` are required, `labels` is a list, the other names are the same with `_`. `submit` must be a real boolean. Neither needs the CAD engine.

- Without `--submit`, nothing is sent: no network request, no `gh`. It writes `issue_draft.md` into the project, or into `~/.cache/open3dbuilds/` without one, and replaces an earlier draft there.
- With `--submit`, `gh issue create` publishes the report. Authentication is that of `gh auth login`. Labels that the repository does not know are left out and listed in `labelsDropped`. The report is made anew from the options and the current project, so do not change the project between the approved draft and `--submit`. Edits in `issue_draft.md` are not sent; use `githubUrl` for those.
- Contents: versions, `doctor` summary, the end of the setup log if the CAD engine is missing. With a project also the last failed run, `mode`, `revision`, `stable`, `warnings` and `scope` of the last physics run, and the order and power state of the board. `design.py` and its lines, and the board spec, only with `--include-design` and `--include-board`, each up to 8 KB.
- Removed: the project path (`<project>`), home folders (`~`), and tokens, keys and passwords (`<REDACTED>`). Names and other private facts in your own text stay, so read the draft.
- Answer: `{"ok","submitted","repo","kind","title","labels","draftPath","githubUrl","body","redactions","nextAction"}`, `issueUrl` if submitted, `reason` if `--submit` could not send it (`ok` stays true), `warning` if the project folder does not exist. The body in `githubUrl` is cut at about 5500 encoded bytes. Invalid options exit with 1.

```sh
t3build report builds/gears --title "Gears slip at 600 rpm" --summary "The driven gear stands still" --label physics
# {"ok":true,"submitted":false,"draftPath":"…/builds/gears/issue_draft.md","githubUrl":"https://github.com/…/issues/new?title=…",…}
```

### Design

| Command | Options | MCP |
| --- | --- | --- |
| `open` | `--title` `--lang ja\|en\|zh` `--fresh`, and the options of `studio` but `--stop` | yes, `no_browser` defaults to true |
| `plan` | `--title` `--summary` `--size X Y Z` `--part ID=LABEL` | yes, `parts` |
| `step` | `--say` `--next` `--set KEY=NUMBER` | yes |
| `try` | `--limits` `--set KEY=NUMBER` | yes |
| `look` | `--view` `--part` `--plates` `--all` | yes, `all` fits reference parts in the frame |
| `notes`, `reply NOTE TEXT` | `notes`: `--wait SECONDS` `--all` | yes, `wait` in seconds and `all` for notes |
| `status`, `close` | | yes |
| `init` | `--example NAME` or `--from-file FILE` | no |
| `say TEXT`, `doing TEXT`, `setup` | | no |

- `open` creates or continues the session. If there is a `design.py`, it answers like `studio`. Otherwise, and while the CAD engine is being installed, it answers with `"studio": "closed"` and `nextAction`.
- `look` draws the model of the last `step` without Studio or browser: `{"image","view"}`, and `stale` if `design.py` changed since. `image` is a PNG of 1400 × 1000 in `.live/shots/`. `--view` is `iso` (default), `front`, `back`, `left`, `right`, `top` or `bottom`. `--plates` draws the print plates of the last build.
- `step` lists under `pinned` the values set with a slider or `--set`.
- `step` holds every part against the same mesh and volume checks as `build`. A warning `build would stop here: …` names the part. If the volume integral of the CAD kernel is more than 2 % off but two tessellations agree within 0.2 %, both commands use the volume of the mesh.

```sh
t3build look builds/gears --view front
# {"image":"…/builds/gears/.live/shots/1f0c9a3e.png","view":"front"}
```

### Publish

| Command | Options | MCP |
| --- | --- | --- |
| `build` | `--printer ID` `--set KEY=NUMBER` `--changes FILE\|TEXT` and more, see `build --help` | yes, `printer`, `set` |
| `verify` | `--version` `--process PROFILE` (`jlc3dp_8001_clear`, `jlc3dp_tpu95a`, `jlc3dp_pa12_sls`, `cnc_al6061`, or JSON path) | yes, `version` defaults to the latest |
| `render` | `--shot iso\|front\|rear\|closeup\|exploded\|lineup` `--backend auto\|blender\|sculta` `--fast` `--material PART=MAT[:#RRGGBB]` `--focus ID` `--width` `--height` `--samples` `--background studio\|dark\|white` `--transparent` `-o FILE` | `t3build_render` (Cycles GPU + automatic Sculta fallback) |
| `promote` | `--from sculta\|vNNN\|FILE.stl` `--part ID` `--force` | `t3build_promote` (archive prototype STL + scaffold parameterized CadQuery `design.py`) |
| `preview-html` | `-o FILE` | yes, `output` |
| `history`, `restore`, `inspect`, `printers`, `check-printers`, `import-printers`, `slice-check`, `selftest`, `--version` / `-V` | `COMMAND --help` | no |

- `build --changes` takes a `changes.json` from the viewer, which is applied, or a sentence, which is only kept: as `changeNote` in the answer, as `note` in `history`, and in `versions/vNNN/note.txt`. A file name that does not exist is an error, not a sentence.
- `interference.poses` of a robot has `checked` (number of poses), `names`, and `overlaps` as `{"pose","a","b","volumeMm3"}` for parts that share more than 1 mm³ in a pose of `d.pose`. Each is a sentence in `printWarnings` too and does not stop the build. Links that a joint, a coupling or a closed loop connects are left out, the same as in the simulation. `checked: 0` with a warning means that the poses could not be computed, for example without MuJoCo.

### Physics

| Command | Options | MCP |
| --- | --- | --- |
| `physics` | `--mode drop\|stability\|push\|mechanism\|contact-trial` `--height MM` `--tilt DEG` `--force FX FY FZ` `--part ID` `--duration S` `--friction` `--assembled`; for `mechanism`: one of `--flick` `--torque` `--rpm`, and `--free-base`; for `contact-trial`: [below](#contact-trial); `--collision auto\|sdf\|hull` | yes, `free_base`, `collision` |
| `section` | `--plane XY\|YZ\|XZ` `--offset MM` `--normal NX NY NZ` `--origin X Y Z` `--part ID` (repeatable) `--include-reference` `--include-keepouts` / `--no-include-keepouts` `-o FILE.json` `--svg FILE.svg` | `t3build_section`, see [below](#cross-section) |
| `trajectory` | `--file FILE.json` (required) `--source LABEL` `--notes TEXT` | `t3build_trajectory`, see [below](#external-trajectory) |
| `video` | `--source auto\|physics\|trajectory\|robot` `--out FILE.mp4` `--seconds S` `--fps N` `--width PX` `--height PX` `--view iso\|front\|side\|top\|orbit` | `t3build_video`, see [below](#video) |
| `studio` | `--tab TAB` `--mode auto\|mechanism\|free` `--free-base` `--assembled` `--port` `--no-browser` `--stop` | yes, `tab`, `no_browser` defaults to true |
| `live-physics` | the same | yes, `free_base`, `no_browser` defaults to true |

- `--duration` defaults to 1.5 s, or 3 s for `mechanism`. `--torque` is N·m, or N if the driver slides. `--rpm` needs a rotating driver.
- `physics` writes `try_physics.json` (§1.3) and renews `t3_preview.html`.
- `totalFloorForceN` is the sum over all contacts with the floor, as the mean over the last 200 ms of the run. A robot at rest shows its weight. `max_contact_force_N` is the largest force at a single contact point during the whole run. With a fixed base, or without gravity, `totalFloorForceN` is in `notEvaluated`. `gravity_m_s2` is the size of the gravity of `d.world`.
- `studio` returns once the server answers. Before the first build it takes the page from `t3_preview.html` if that shows the present `design.py`, `inputs/` and settings, and otherwise runs `design.py` once. A server that does not answer within 60 s is stopped, and the command fails.
- `live-physics` is `studio --tab try`, except that loose parts move one by one unless `--assembled` is given. Both use the same server, so `--stop` of either closes the Studio.
- With `--tab try` the answer also has `engine` and `mode`. If the Studio runs in another mode than the one asked for, it is started again at the same address. Without live physics, for example without MuJoCo, the command fails and says why. The Studio stays open.

```sh
t3build physics builds/gears --mode mechanism --rpm 60 --duration 2
```

#### Robots

A design with `d.base` and `d.joint` is a robot. `t3build_robot_export` is one of 40 MCP tools.

| Word in `design.py` | Meaning |
| --- | --- |
| `d.base(part, free=False)` | The part that carries the rest, fixed in space or free on the floor |
| `d.joint(name, parent, child, kind="hinge", axis="z", at=(0,0,0), limits=None, motor=None, damping=0, frictionloss=0, armature=None, stiffness=0, springref=0)` | `kind`: `hinge`, `slide`, `ball`, `fixed`. `child` is one part or a list. `at` is a point on the axis, `limits` count from the assembled pose. `motor`: a preset, `dict(volts, stall_nm, rpm)`, or for a slide `dict(volts, stall_n, mm_s)`, or the data sheet, see below. `stiffness` in N·m/rad or N/m is a spring that pulls towards `springref` in degrees or mm, which may lie beyond the limits; for a passive spring (`stiffness > 0` without a motor), also set `damping > 0` (e.g. `c_crit ≈ 2·sqrt(stiffness·I)`) so it settles instead of oscillating indefinitely. `armature` is the rotor inertia at the output in kg·m² or kg: `None` estimates it for a motor, `0` adds none, for a rotor that is a part itself, such as a reaction wheel. Joints may close a loop |
| `motor=dict(volts, kt, r, gear=1, eff=1, rotor=None, i_peak=None, i_cont=None)` | Torque at the output `eff·gear·kt·I` with a current of at most `i_peak`, and `volts = I·r + gear·kt·ω`. `kt` in N·m/A (N/A on a slide), `r` in Ω, currents in A. `rotor` in kg·m² adds `gear²·rotor` to the joint: `0` adds none, `None` estimates it. Say either `rotor` or `armature` |
| `d.world(gravity=(0, 0, -9.81))` | In m/s². Where nothing pulls down, a free robot floats and there is no floor |
| `d.fix(a, b)` | One rigid piece |
| `d.couple(child_joint, parent_joint, ratio=1)` | Gears one joint to another |
| `d.pose(name, **joints)` | Named joint values. A robot starts in `stand`. `assembled` always exists |
| `d.sensor(name, part, kind="imu", at=(0,0,0))` | `imu`, `force`, `torque`, `touch`, `encoder` |
| `d.part(…, density=None, mass=GRAMS, collide="hull")` | `mass` wins over `density`, which wins over that of the `material` in the table. A material that is not in the table weighs as PLA (1.24 g/cm³), and for a printed or cut part `printWarnings` says so. `collide`: `hull`, `sdf`, `box`, `capsule`, `none` |

| Command | Options | MCP |
| --- | --- | --- |
| `robot export` | `--out FOLDER` (default `PROJECT/robot`) `--target warp\|mjx-jax` | `t3build_robot_export` |

It writes `robot.xml` (MJCF, the model that T3 Build runs), `robot.urdf`, `meshes/*.stl` and `contract.json` with motor and sensor ports, poses and hashes. Both models are compared in MuJoCo before anything is written (`parity`). Each part has its color as `rgba` in the MJCF and as a `<material>` in the URDF. The MJCF has two lights, and its sensor sites are in group 5, which viewers hide at first. If a robot has no URDF, for example because of a ball joint, a `robot.urdf` of an earlier export is removed; the answer then has `removedStaleUrdf: true` and a warning. `losses` names what a format or target cannot hold, `unbuiltEdits` is true if the design changed since the exported version.

`/physics/info` of a robot has `mode: "robot"`, `robotTree`, `controllers` and `freeBase`, and `totalFloorForceN` at this moment if the base is free. Each state has the same force, `controller`, `pose` and `joints` as `{"q","qd","target","effort"}` in degrees or mm; `effort` is the share of what the motor can give, from -1 to 1.

`robot.motorHeat` of a `physics` run has for each joint whose motor is a preset or has `kt` and `r`: `peakA`, `rmsA`, `copperLossW` (the mean of I²·r), `peakCopperLossW`, and `thermalLoad` = (`rmsA` / `i_cont`)², or `null` without `i_cont`. The current is the one after the limit of `i_peak`. What is missing is named in `notEvaluated` as `motorHeat` or `thermalLoad`. `contract.json` has the same motor under `ports.motors[].coil`.

| `POST /physics/cmd` | Effect |
| --- | --- |
| `{"cmd":"set_controller","mode":"hold"}` | `hold`, `limp` or `manual` |
| `{"cmd":"set_pose","name":"crouch"}` | Moves there within 1 s and holds |
| `{"cmd":"set_joint_target","name":"knee_l","value":40}` | Only joints with a motor. Switches to `manual` |

```sh
t3build robot export builds/walker
# {"ok":true,"output":"…/builds/walker/robot","files":["contract.json",…,"robot.urdf","robot.xml"],"parity":{"ok":true,…},"losses":[…],…}
```

#### Video

`video PROJECT` films the design in motion and writes H.264 (`yuv420p`, `faststart`) for browsers, phones and chats. It needs `ffmpeg` and no browser, display or Studio.

| CLI | MCP | Default |
| --- | --- | --- |
| `--source auto\|physics\|trajectory\|robot` | `source` | `auto` |
| `--out FILE.mp4` | `out` | `PROJECT/simulation.mp4` |
| `--seconds S` | `seconds` | all of a recording, at most 120. `6` for a simulation |
| `--fps N` | `fps` | `30`, 1 to 120 |
| `--width PX`, `--height PX` | `width`, `height` | `960`, `640`. Odd numbers lose one pixel |
| `--view iso\|front\|side\|top\|orbit` | `view` | `iso`. The camera frames the whole motion. `orbit` turns once around the model |

- `trajectory` replays `external_trajectory.json` with its markers. `physics` replays `try_physics.json` if it belongs to the current revision, with the probes of a contact trial as spheres. Without such a run it simulates: a robot stands, takes a push and goes through its poses, a mechanism is driven, loose parts drop. `robot` always simulates the robot. `auto` takes the trajectory if there is one, otherwise `physics`.
- A simulation for a video writes no `try_physics.json` and is no test result.
- Answer: `ok`, `output`, `bytes`, `durationS`, `frames`, `fps`, `size`, `view`, `source`, `warnings`, `show` as markdown for the reply. For a replay also `mode` and `replayed`, or `solver`. For a simulation also `mode` and `maxTiltDeg`.
- Without `ffmpeg` the answer is `{"ok": false, "error": "…"}` with the command to install it.

```sh
t3build video builds/walker --source robot --view orbit --seconds 8
# {"ok":true,"output":"…/builds/walker/simulation.mp4","bytes":700242,"durationS":8.0,"frames":240,…}
```

#### Scope

Every physics answer, `try_physics.json` and `GET /physics/info` carry the same `scope`. It says what the numbers cover.

| Field | Content |
| --- | --- |
| `mode`, `solver`, `bodyModel` | For example `mechanism`, `MuJoCo 4.2.0`, `rigid` |
| `input` | `kind`, `value`, `unit` and a readable `summary` of what was asked for |
| `parts` | IDs under `moving`, `fixed`, `reference` |
| `contacts` | `evaluated`, `pairs`, `excluded` as `{"pair","reason"}`, and `collisionShapes` as `{"sdf":[IDs],"hull":[IDs]}` |
| `evaluatedMetrics` | Names of the metrics that were computed |
| `notEvaluated` | Metric → reason. **Its value elsewhere in the answer, such as `max_contact_force_N: 0`, is no result** |
| `limitations` | Assumptions as sentences |
| `ja` | English sentence → Japanese, for every sentence above and in `warnings`. Only in `try_physics.json`, `/physics/info` and the page data. The page looks its texts up here and translates nothing itself |

For a mechanism, `mechanism` and `/physics/info` also have `inertiaEff` with `inertiaEffUnit` (`kg·m²`, or `kg` if the driver slides), `fixedParts` and `referenceParts`. Each entry of `joints` names all parts that move with it in `parts`, with `ratio`, `axis`, `pivotMm`, `massG`, `inertiaUnit` and the share of each part in `partContributions`. `part` is only the first of them.

The page data has `unbuiltEdits` while `design.py`, `inputs/` or a parameter differs from the version on the page. Studio then says to build first.

`try_physics.json` also has the `revision` that it was made for. The page data has `physicsStale` if that is not the revision shown. Studio then leaves its inertia, forces and scope out and asks to run physics again. A running live engine always belongs to the page.

#### Contact trial

`physics PROJECT --mode contact-trial` puts loose rigid probes against the parts. `--flick`, `--torque` and `--rpm` work as for `mechanism`; `--free-base` does not apply.

| CLI | MCP | Default |
| --- | --- | --- |
| `--probe-shape sphere\|box\|capsule` | `probe_shape` | `sphere` |
| `--probe-size MM [MM [MM]]` | `probe_size_mm`, a list | `2`. Sphere: diameter. Box: edge, or X Y Z. Capsule: diameter, or diameter and length |
| `--probe-pos X Y Z`, repeatable | `probe_positions_mm`, a list of `[x, y, z]` | one probe on the floor below the moving parts |
| `--probe-mass G` | `probe_mass_g` | by its size at 1.1 g/cm³ |
| `--probe-friction` | `probe_friction` | `0.35` |
| `--zone X1 Y1 Z1 X2 Y2 Z2` | `target_zone_mm` | none |
| `--sweep-phases N` | `sweep_phases` | `1`, at most `48` |
| `--travel-speed MM/S` | `travel_speed_mm_s` | `0` |
| `--travel-dir DX DY DZ` | `travel_dir` | `1 0 0` |
| `--settle-speed MM/S` | `settle_speed_mm_s` | `5` |
| `--zone-part ID` | `target_zone_part` | none: the zone stands still. Otherwise it moves with this part |
| `--probe-region X1 Y1 Z1 X2 Y2 Z2` | `probe_region_mm` | none. Box in which scattered probes get free places, in addition to `--probe-pos` |
| `--probe-count N` | `probe_count` | `8` with a region, `1` to `64` |
| `--probe-seed N` | `probe_seed` | `0`. The same seed gives the same places |
| `--collision auto\|sdf\|hull` | `collision` | `auto`, in all other modes `hull` |

`sdf` follows the real surface, so holes, pockets and gaps stay open. `hull` fills them. `auto` takes SDF for concave parts and the hull for the rest. A part that is not watertight collides as its hull and gives a warning.

```sh
t3build physics builds/gripper --mode contact-trial --rpm 30 --probe-shape box --probe-size 8 8 8 --probe-pos 0 0 12 --zone -20 -20 0 20 20 30 --sweep-phases 6
t3build physics builds/hopper --mode contact-trial --rpm 30 --probe-count 32 --probe-region -20 -20 60 20 20 90 --probe-seed 3 --collision auto
```

The answer has `contactTrial.trials`, one entry per start angle, with `endMm`, `inZone`, `captured`, `touchedByPart` and three peak forces for each probe: `maxPartContactForceN` from CAD parts, `maxFloorContactForceN` from the floor, and `maxContactForceN` from anything, other probes included. `summary` has the same forces over all trials and `touchedProbes`. A probe is captured if it ends inside the zone slower than `--settle-speed`, measured relative to the part given as `--zone-part`. Positions over time (`trajectoryMm`) are only in `try_physics.json`.

#### Cross-section

`section` cuts the assembled parts with one plane and exports closed 2D outlines, joint axes and pivots, and a 4×4 transform per part, in mm.

| CLI | MCP | Default |
| --- | --- | --- |
| `--plane XY\|YZ\|XZ` | `plane` | `XY` |
| `--offset MM` | `offset_mm` | `0` |
| `--normal NX NY NZ` | `normal` | from the plane |
| `--origin X Y Z` | `origin_mm` | `0 0 0` |
| `--part ID`, repeatable | `parts`, a list | all except reference parts |
| `--include-reference` | `include_reference` | off |
| `-o FILE.json` | `output` | `PROJECT/section.json` |
| `--svg FILE.svg` | `svg_output` | none |

The file has `contours_2d_mm` and `contours_3d_mm` per part. The answer leaves the points out and gives `areaMm2` and the number of `contours` instead. Read `warnings`: a plane that only touches a surface gives no reliable outline.

```sh
t3build section builds/gears --plane XZ --offset 4 -o section.json --svg section.svg
```

MCP refuses an argument that a tool does not have, for example `offset` instead of `offset_mm`, and lists the accepted ones.

#### External trajectory

`trajectory` checks the result of another solver and stores it as `PROJECT/external_trajectory.json` with the current `revision`. In Studio, `Try it` → `External replay` plays it with a scrubber and 0.25× to 2× speed. The live engine stops meanwhile, and the badge `External calculation · SOURCE` stays visible. T3 Build does not verify the motion.

```json
{"format": "t3build-trajectory-v1", "units": "mm", "source": "Planar contact solver", "notes": "2D approximation",
 "frames": [
   {"t": 0.0, "parts": {"body": {"origin": [0, 0, 0], "quat": [1, 0, 0, 0]}}, "markers": [{"pos": [3, -35, 0.5], "radius": 0.5, "color": "#f59e0b"}]},
   {"t": 0.1, "parts": {"body": {"origin": [5, 0, 0], "quat": [1, 0, 0, 0]}}, "markers": [{"pos": [4, -35, 0.5], "radius": 0.5, "color": "#f59e0b"}]}
 ]}
```

- `units` is `mm` (default) or `m`. `t` is in seconds; without it the frames are `dt_s` apart, default 1/30. Poses between two frames are interpolated, so the frames need not be evenly spaced.
- `parts` maps part IDs to their motion away from the design position: `quat` (w, x, y, z) turns the part around the origin of the model, `origin` in mm then moves it. Name a moving part in every frame. Parts that a frame leaves out stand where they are designed.
- `markers` (or `probes`) are spheres for particles, probes or contact points: center `pos`, `radius` (default 1 mm), `color` as `#rrggbb`, or only `[x, y, z]`. With an `id` they may change their order and number between frames.
- `--source` and `--notes` replace those of the file. At most 25 MB and 2000 frames are read, and 600 are kept for playback. The answer has `warnings`, for example for part IDs that the project does not have.

```sh
t3build trajectory builds/hopper --file run.json --source "Planar contact solver" --notes "2D approximation, no friction at the walls"
```

### EasyEDA (§2.4)

| Command | Options | MCP tool |
| --- | --- | --- |
| `easyeda status [PROJECT]` | | `t3build_easyeda_status`, `project` optional |
| `easyeda pull PROJECT` | `--window ID` `--start-bridge` `--enclosure` | `t3build_easyeda_pull` |
| `easyeda import PROJECT` | `--file FILE` (required) `--board NAME` `--thickness MM` `--enclosure` | `t3build_easyeda_import` |
| `easyeda enclosure PROJECT` | `--lid auto\|screw\|snap` `--force` | `t3build_easyeda_enclosure` |
| `easyeda export-outline PROJECT` | `--part ID` `--out DIR` `--push` `--replace` `--window ID` | `t3build_easyeda_export_outline` |

`pull` and `import` answer:

```json
{"ok": true, "spec": "/abs/pcb_spec.json", "board": {"size": [48.0, 50.0], "thickness": 1.2},
 "counts": {"holes": 4, "components": 53, "connectors": 4}, "warnings": [], "design": "/abs/design.py"}
```

### PCB generation and circuit simulation

| Command | Options | MCP tool |
| --- | --- | --- |
| `pcb status [PROJECT]` | List board templates and check the native router | `t3build_pcb_status` |
| `pcb generate PROJECT` | `--template pwm_motor_controller\|sensor_breakout\|smart_pocket_gadget\|imu_servo_controller` or `--spec-file JSON`, `--no-enclosure` `--no-simulate` `--force` | `t3build_pcb_generate` |
| `circuit status [PROJECT]` | Check ngspice and the latest simulation | `t3build_circuit_status` |
| `circuit simulate PROJECT` | `--preset n20_6v\|dc130_5v\|ga370_12v` `--supply-v` `--pwm-duty` `--pwm-freq` `--load-torque` `--current-limit` `--duration-ms` `--no-diode` | `t3build_circuit_simulate` |
| `circuit from-pcb PROJECT` | `--supply-v` `--load-duty` | `t3build_circuit_from_pcb` |
| `circuit netlist PROJECT` | `--file FILE` (required), repeatable `--probe NAME` | CLI only |
| `circuit gadget PROJECT` | `--supply-v` `--backlight-pct` `--led-on/--no-led-on` `--led-r-ohm` `--wifi-tx` `--speaker-pct` `--motor-duty-pct` `--btn-pressed` | CLI only |

Every SPICE run has to reach its stop time with finite values. If ngspice gives up halfway, the command fails with the time it reached and the reason, and stores no result. The verdict `pass` of `circuit netlist` only means that the transient was solved to its end, not that the circuit does what it should.

Use underscores in MCP option names, for example `spec_file` and `supply_v`. The CLI also accepts `--board-file` for the JSON spec. Generation writes `pcb_mfg/`. Use `--force` only to replace an existing enclosure design. Run `circuit from-pcb` after generating or importing a board in the same project.

For `dip` and `pinheader`, `drillMm` defaults to 1.0 and `padDiameterMm` to 1.7. The generator requires a 0.30 mm minimum drill, a 0.15 mm minimum plated annular ring and at least `max(clearanceMm, 0.25)` mm from mounting holes to copper.

Set `"dnp": true` to keep a hand-fitted part on the board while omitting it from the JLCPCB BOM and placement files. Generation lists these designators in `dnpParts`. Set `"allowOverlap": true` on a component only for intentional body overlap, such as a capacitor under a socket. Copper checks still apply. Switching board names preserves the previous spec as `pcb_mfg/board_spec.json.bak-<timestamp>`.

`circuit from-pcb` auto-detects the board's nominal supply rail voltage when `--supply-v` / `supply_v` is omitted (across CLI, HTTP, and MCP). Nominal board power results are bound to the board's `boardSha256` in `pcb_mfg/power.json`, and `pcb_gen.order_state()` produces the single canonical `order` object returned by CLI, MCP, Studio HTTP endpoints (including `/easyeda/*`), and offline HTML. Motor/custom-netlist/firmware runs and exploratory voltage/load sweeps never overwrite or clear a nominal board power failure.

### Virtual firmware

| Command | Options | MCP tool |
| --- | --- | --- |
| `firmware status [PROJECT]` | Check compilers, saved code and flash status | `t3build_firmware_status` |
| `firmware flash PROJECT` | `--file FILE` `--lang auto\|c\|rust` | `t3build_firmware_flash` |
| `firmware step PROJECT` | `--btn ID` (repeatable) `--touch X Y` `--encoder` `--ticks` `--dt-ms` `--v3v3` `--total-ma` `--reset` `--brownout` `--png FILE` (CLI only) | `t3build_firmware_step` |

`flash` runs native code on your computer. Only use trusted sources. With no file it compiles the saved code or the bundled starter. Each CLI or MCP step starts a fresh process. Use multiple ticks in one call or keep Studio open for a continuous session. MCP accepts a button ID (`btn_a`, `btn_b`, `btn_action`) or a list in `btn`, a pixel pair in `touch`, and fractional milliseconds in `dt_ms`.

### Sculta

Needs only the `sculta` program (`~/.local/bin/sculta` or `PATH`), not the CAD engine.

| Command | Options | MCP tool |
| --- | --- | --- |
| `sculta status` | | `t3build_sculta_status`, no arguments |
| `sculta eval PROJECT` | `--script FILE` or `--code TEXT` `--title` `--scale` `--force` | `t3build_sculta_eval` |
| `sculta render PROJECT` | `--out FILE` `--size 64…4096` `--view quad\|front\|back\|right\|left\|top\|iso` | `t3build_sculta_render` |
| `sculta draw PROJECT` | `--out FILE` `--part ID` | `t3build_sculta_draw` |
| `sculta convert PROJECT` | `--to FORMAT[,FORMAT]` (required) `--part ID` `--out DIR` | `t3build_sculta_convert`, `to` required |

- `render`, `draw` and `convert` read the latest built version and answer with its `version` and the written paths.
- Formats: `glb gltf obj stl 3mf ply off usda usdz dae amf x3d wrl vox dxf step stp svg png blend fbx`. Workshop formats are in mm, scene formats in meters; each entry of `files` names its `unit`. If one format fails, `ok` is false, the others are still written and `failed` holds the reason.

## HTTP

The Studio server is the only one. It listens on `127.0.0.1` and chooses a free port unless `--port` is given. There is no login. It refuses other `Host` names and a POST from another `Origin` (403).

| Route | Answer |
| --- | --- |
| `GET /`, `GET /ping` | Page, name of the server |
| `GET /physics/info` | §1.6; without MuJoCo: `{"available": false, "reason": "…"}` |
| `GET /physics/stream` | Server-sent events at 60 Hz, §1.4 |
| `POST /physics/cmd` | §1.5; 400 bad request, 409 not possible in this mode |
| `GET /live-status` | What the agent does, version, unread notes, §3.1. `unbuiltEdits: true` while the design differs from the newest version |
| `POST /note` | `{"part","label","point","text"}` → `{"ok": true, "id": "n_…"}` |
| `POST /param` | `{"key","value"}` → `{"ok": true, "id": "n_…", "value": 28}` |
| `POST /fea/move-site` | A strength study with its load at another place, [below](#move-the-load-of-a-strength-study) |
| `GET /download/PATH` | A file of the latest version |
| `/easyeda/*`, `/sculta/*`, `GET /artifact/PATH` | [Below](#studio-easyeda-and-sculta) |

`POST /param` is what a slider in the `Editor` sends. It stores the value in `settings.json`, where it wins over the default in `design.py`, and leaves a note `{"id","key","label","value","was"}` for the agent. It does not rebuild the model. 400: unknown key, no number, or outside the limits of `d.param`.

```sh
curl -X POST -d '{"cmd":"drive","value":true}' http://127.0.0.1:PORT/physics/cmd
# {"ok":true,"mode":"mechanism"}
```

### Move the load of a strength study

`POST /fea/move-site` solves a study of the newest version again with its load at another place. The Studio sends it when somebody drops the force arrow somewhere else. It changes no file.

| Field | Meaning |
| --- | --- |
| `study`* | `1` or `"study-1"`, the first study of the version |
| `loadOriginMm`* | `[x, y, z]` on the surface of the part, in assembly coordinates. The load takes a region of about a fingertip around it |
| `loadDir` | Direction of the force, any length but zero. Default: as in the study |
| `loadN` | Size in N, 0.000001 to 1000000. Default: as in the study |
| `revision` | What the page shows. The answer is 409 when the design has changed since |

The answer has everything that `studies` in `report.json` has for the new load: `peak`, `p95`, `safetyFactor`, `verdict`, `yieldLoadKg`, `weakestDir`, `weakestRatio`, `loadOriginMm`, `loadOutlineMm`, `warnings`, `ja`. In addition it has `study`, `version`, `force` (N), `displacement` (mm), `solveMs` and `basis`. With `basis` the page computes every other size and direction at this place by itself, without another request.

The first request for a study takes up to a few seconds, later ones well under a second. Status codes: 400 malformed, not on the surface, or on the fixed face. 403 foreign `Origin` or `Host`. 404 no such study, or one of an older release. 409 other revision. 500 the calculation failed.

```sh
curl -X POST -d '{"study":"study-1","loadOriginMm":[30,7,2],"loadDir":[0,0,-1],"loadN":20}' http://127.0.0.1:PORT/fea/move-site
# {"ok":true,"study":"study-1","version":"v001","peak":10.314,"yieldLoadKg":8.9,…,"basis":{…},"solveMs":6.3}
```

### Studio: EasyEDA and Sculta

The routes behind the tabs `PCB` and `Sculta`. Bodies are JSON objects; `*` is required, everything else may be missing or null.

| Route | Body | Answer, next to `ok` |
| --- | --- | --- |
| `GET /easyeda/status` | | `state`, `bridge`, `windows`, `hint` (§2.1), `spec` (summary or null), `outputs` |
| `POST /easyeda/start-bridge` | `{}` | As `status` |
| `POST /easyeda/pull` | `window` `enclosure` `build` `force` | As `easyeda pull`, `summary`, `built` |
| `POST /easyeda/import` | `filename*` `content_b64*` `board` `thickness` `enclosure` `build` `force` | As `easyeda import`, `summary`, `built`. File at most 25 MB |
| `POST /easyeda/update-heights` | `heights*` `{"U1": 3.2}` in mm, `rebuild` | `updated`, `summary`, `built` |
| `POST /easyeda/enclosure` | `lid` `auto\|screw\|snap`, `force` `build` | `design`, `lid`, `warnings`, `built` |
| `POST /easyeda/export-outline` | `part` `push` `replace` `window` | As `easyeda export-outline`, `urls`, `links` |
| `GET /sculta/status` | | `available`, `version`, `code`, `scale`, `outputs` |
| `POST /sculta/eval` | `code*` `title` `scale` `force` `build` (default true) | As `sculta eval`, `previewUrl`, `built` |
| `POST /sculta/render` | `size` 64…4096, `view` | `url` of `/artifact/sculta_quad.png`, `version` |
| `POST /sculta/draw` | `part` | `url` of `/artifact/blueprint.svg`, `version` |
| `POST /sculta/convert` | `formats*` `["usdz","obj"]`, `part` | `files` with `url`, `links`, `failed` |
| `GET /artifact/PATH` | | Only `sculta_quad.png`, `blueprint.svg`, `sculta_preview.png`, `exports/*`, `easyeda/*`, `pcb_mfg/*`; else 404 |

- `enclosure`, `build`, `rebuild`, `force`, `push` and `replace` are false unless noted. `push` changes the board that is open in EasyEDA Pro, so send it only when the person asked for that.
- `built` is the new version, such as `v002`.
- `needsForce: true`: `design.py` is a design of its own and was kept. Send the request again with `force: true` to replace it; a copy stays as `design.py.bak-…`.
- Status codes: 200 with `ok: false` = the tool said no (EasyEDA not connected, one format failed). 400 malformed. 403 foreign `Origin` or `Host`. 409 `code: "busy"`, another action runs. 413 too large. 422 the action failed; with `stage: "build"` the earlier steps are done and only the build failed.

```sh
curl -X POST -d '{"heights":{"U1":3.2},"rebuild":true}' http://127.0.0.1:PORT/easyeda/update-heights
# {"ok":true,"updated":["U1"],"summary":{…},"built":"v002","printWarnings":[]}
```

## Commands and defaults

`scripts/commands.py` is the only place that defines a command, an option, a choice or a default. The command line, the MCP tools and the bodies of the Studio routes are read through it. A Studio body uses the name of the Python argument in camelCase (`pwmDuty`, `flybackDiode`) and may not name a file on this computer.

| Default | Value everywhere |
| --- | --- |
| Friction (`physics`, `Try it` live and offline) | 0.6 |
| `circuit simulate` duration | 12 ms |
| `circuit simulate` | preset `n20_6v`, duty 75 %, 2000 Hz, load 18 mN·m, limit 1500 mA, supply by the preset |
| `circuit from-pcb` load duty | 65 % |
| `circuit gadget` | 5 V, backlight 60 %, LED on with 330 Ω |
| `pcb generate` template | None given: an imported board is kept, otherwise `pwm_motor_controller` |
| `firmware step` | 1 tick of 60 ms, 3.28 V, 95 mA |

## Published geometry and strength

`versions/vNNN/files/scene.npz` holds the mesh of every part, references included, as `<id>.vertices` (`float32`, mm, assembly coordinates, Z up) and `<id>.faces` (`uint32`). Parts that share a shape store it once: the others have `<id>.rest`, the id of the part with the arrays, and a part with `d.part(place=)` has its 4 × 4 matrix in `<id>.place`. `scene.read(files)` gives all of them in assembly coordinates. `report.json` next to it has the metadata. Physics, sections, pictures and the Studio read these two and do not run `design.py`. Versions of older releases are read from their GLB, page and STL files. If a part is in none of them, physics asks for a new build.

Since `"schema": 2`, `report.json` says what holds the parts together in one list. What a design does not use is left out.

| Key | Content |
| --- | --- |
| `relations` | `{"kind","a","b","value","study"}`. `kind` is `joint`, `seam`, `load` or `contact`. `a` and `b` are places, `{"body","at","normal","x_axis","patch","near","touch","net"}`, and `b` is `"@world"` for the ground |
| | `joint`: the `value` of `d.base` and `d.fix` is `{"kind":"free"}` or `{"kind":"fixed"}`, that of `d.joint` has its `name`, `kind`, limits and motor, and `follows` if it is coupled. Without a `kind` it is the motion of `d.move` or `d.track` |
| | `load`: a force in N, or `{"pressure": MPa}`. `seam`: pairs of points. `study` is the number of the strength study in which the relation holds |
| `states` | `{"t","parts","q","name"}`. The poses of `d.pose` have `q`, in degrees and mm. `parts` has the form of the frames of [`t3build-trajectory-v1`](#external-trajectory) |
| `sensors`, `world`, `partMeta` | `d.sensor`, `{"gravity"}` if it is not that of the earth, and `mass_g`, `collide` and `weighed` of the parts that differ from the usual |

Python programs read and write the same with `open3dbuilds.scene.Scene(bodies, relations, states, sensors, gravity)`, `Scene.read(files)` and `scene.save(files)`. Reports of schema 1 (`robot`, `parts[].motion`) are read as before, and give the same models byte for byte.

Each entry of `studies` has `verdict` (`pass`, `review`, `marginal`, `weak`, `notEvaluated`), `verdictText`, `reason`, `yieldMpa`, `safetyFactor`, `filteredSafetyFactor`, `peakPctStrength` and `targetSf`, and `ja` in `report.json` and the page data. **For a material without a known yield strength `verdict` is `notEvaluated`, and `yieldMpa` and the factors are `null`.** Stress and deflection are still computed.

## Changes in 0.7.0 (2027-01-01)

- New: one table of materials for weight and strength. `d.stress` needs no `young` for a material of the table and takes `material=` to try another one. `fixed` and `loaded` also take `dict(near=(point, radius))` and `dict(touch="part")`.
- New: `place` of `d.part`, `d.world(gravity=)`, `stiffness` and `springref` of `d.joint`, motors by `volts`, `kt` and `r`, and `robot.motorHeat`.
- Changed: `report.json` has `"schema": 2`. `robot` and `parts[].motion` became `relations`, `states`, `sensors` and `partMeta`, see [above](#published-geometry-and-strength). Older versions are still read.
- Changed: a part without `density` and `mass` weighs by its `material`. Before, it weighed as PLA with a warning, so a part of `Aluminum 6061` was 2.2 times too light.
- Changed: `ports.motors[]` of `contract.json` has `coil` for presets and for motors with `kt`. `interfaceHash` stays the same.

## Changes in 0.6.1 (2027-01-01)

- New: `video` and `t3build_video`, see [above](#video).
- New: `build` checks the poses of a robot for overlaps, `interference.poses`. `totalFloorForceN` in physics answers, `/physics/info` and the live states of a robot. `build --changes "text"`. `removedStaleUrdf` of `robot export`.
- New: colors, lights and hidden sensor sites in `robot.xml`, colors in `robot.urdf`. `bodyHash` therefore changes with a color.
- Fixed: `studio` before the first build ran `design.py` twice before the server answered, and left the server running after a timeout of 15 s. It now runs it at most once, waits 60 s and stops a server that is too late.
- Fixed: an error of a build with a session shows all of its lines, for example every floating part of a robot with its `d.fix(...)`.
- Changed: the command line prints short objects and lists on one line. The JSON has the same fields.

## Changes in 0.6.0 (2027-01-01)

- New: robots with `d.base`, `d.joint`, `d.fix`, `d.couple`, `d.pose`, `d.sensor`, and `mass` and `collide` of `d.part`. `robot export` and `t3build_robot_export`, `set_controller`, `set_pose` and `set_joint_target`, see [above](#robots).
- New: joint tree in the Studio with one row for `_l` and `_r`, and robot controls in `Try it`. The page data has `robotTree` and `unbuiltEdits`, `/live-status` has `unbuiltEdits`.
- New: `fix_label` and `load_label` of `d.stress`. Picking, strength and free fall on the page run in `t3_kernel.wasm`, written in Rust without dependencies. The hand in `Try it` has four grips.
- Changed: a page draws at most 48,000 triangles in all and 8,000 per part, so that robots stay light. Files for printing and physics keep every triangle.
- **Breaking:** a study of a material without a known strength no longer assumes 42 MPa, see above. `straddlesTarget` in the page data is gone, `verdict: "review"` says the same.
- **Breaking:** the JSON in `versions/*/index.html` has only `report`. The meshes are in `files/scene.npz`.
- New: `POST /fea/move-site`, see [above](#move-the-load-of-a-strength-study). The strength tabs have a force arrow, a load slider, the weakest direction and a section, also in `t3_preview.html` without a server.
- Changed: meshes and scripts of a page are gzip in `<script id="scene-lists">` and `<script id="studio-js">`. In `scene-data` a mesh list is `[from, bytes]` of the first one, no longer Base64.
- Changed: one default per parameter, see [above](#commands-and-defaults). `Try it` used a friction of 0.65 and the `Circuit` tab simulated 3 ms.
- Changed: a wrong command line ends with exit code 1 (was 2) and is refused before the CAD engine starts. Errors of `circuit`, `pcb` and `firmware` are `{"ok": false, "error": "…"}`.
- New: `ja` in `scope`, `circuit gadget`.
- Removed: the canvas, its page and its server. `open` shows the Studio. The command `replay` is gone, send `t3_preview.html` instead.
- New: `look` draws without a browser. Parameter sliders in the `Editor` with `POST /param`. `studio --tab`.
- Changed: `live-physics` is the `Try it` tab of the Studio and has no server of its own.

## Changes in 0.5.2 (2026-12-31)

- New: `report` and `t3build_report`.
- Nothing was removed.

## Changes in 0.5.0 (2026-12-31)

- New: `trajectory` and `t3build_trajectory`, `External replay` in Studio. `physics` has `--collision`, `--zone-part`, `--probe-count`, `--probe-region` and `--probe-seed`, and reports forces from parts and from the floor separately.
- Changed: `contact-trial` collides concave parts with their real surface. `--collision hull` gives the former behavior. MCP tools refuse unknown arguments instead of ignoring them.
- Studio: results of another revision are no longer shown as current. The page data has `physicsStale`, `externalTrajectory` and `externalTrajectoryStale`. `Scope` is Japanese on a Japanese page.
- Nothing was removed.

## Changes in 0.4.0 (2026-12-31)

- New: `section` and `t3build_section`, `physics --mode contact-trial`, `scope` in every physics answer and in `/physics/info`, `parts`, `partContributions` and units for joints and inertia.
- Studio: `Scope` in `Try it`, a joint list in `Editor` and `Try it` that highlights coupled parts. The page data has `mechanismLinks` and `t3BuildVersion`.
- Nothing was removed. `max_contact_force_N` keeps its number, but counts only if `scope.notEvaluated` does not list it.

## Changes in v3 (2026-12-30)

- New: `easyeda` and `sculta` with 10 MCP tools, `physics --mode mechanism`, `live-physics --mode`, `/physics/*`, `/live-status`, `/easyeda/*`, `/sculta/*`, `/artifact/*`.
- Changed: `live-physics` turns the mechanism if the design has one. `--mode free` gives the former behavior.
- Nothing was removed.
