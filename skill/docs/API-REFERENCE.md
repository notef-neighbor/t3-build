# API reference

Every command prints JSON. `ok: false` or an error exits with 1. MCP tools run the same command and return the same JSON; they set `isError` when it fails. The types of the MCP arguments are in `tools/list`.

Everything runs on this computer. No command needs an account or key. `design.py` is executed, so run only projects you trust.

## CLI and MCP tools

CLI: `t3build COMMAND PROJECT [options]`. MCP: `open3dbuilds_COMMAND` with `-` written as `_`, `project` required unless noted.

### Installation and checks

| Command | Purpose | MCP |
| --- | --- | --- |
| `doctor` | Report core and optional engine availability, versions and installation hints | CLI only |
| `update [COMPONENT ...]` | Install or update any subset of `mujoco`, `ngspice`, `easyeda`, `pcb`. Omit the list to update all four. | CLI only |

### Design

| Command | Options | MCP |
| --- | --- | --- |
| `open` | `--title` `--lang ja\|en\|zh` `--fresh` `--port` `--no-browser` | yes, `no_browser` defaults to true |
| `plan` | `--title` `--summary` `--size X Y Z` `--part ID=LABEL` | yes, `parts` |
| `step` | `--say` `--next` `--set KEY=NUMBER` | yes |
| `try` | `--limits` `--set KEY=NUMBER` | yes |
| `look` | `--view` `--part` `--plates` `--all` | yes, `all` fits reference parts in the frame |
| `notes`, `reply NOTE TEXT` | `notes`: `--wait SECONDS` `--all` | yes, `wait` in seconds and `all` for notes |
| `status`, `close` | | yes |
| `init` | `--example NAME` or `--from-file FILE` | no |
| `say TEXT`, `doing TEXT`, `replay`, `setup` | | no |

### Publish

| Command | Options | MCP |
| --- | --- | --- |
| `build` | `--printer ID` `--set KEY=NUMBER` and more, see `build --help` | yes, `printer`, `set` |
| `verify` | `--version` | yes, `version` defaults to the latest |
| `preview-html` | `-o FILE` | yes, `output` |
| `history`, `restore`, `inspect`, `printers`, `check-printers`, `import-printers`, `slice-check`, `selftest` | `COMMAND --help` | no |

### Physics

| Command | Options | MCP |
| --- | --- | --- |
| `physics` | `--mode drop\|stability\|push\|mechanism` `--height MM` `--tilt DEG` `--force FX FY FZ` `--part ID` `--duration S` `--friction` `--assembled`; for `mechanism`: one of `--flick` `--torque` `--rpm`, and `--free-base` | yes, `free_base` |
| `live-physics` | `--mode auto\|mechanism\|free` `--free-base` `--assembled` `--port` `--no-browser` `--stop` | yes, `free_base`, `no_browser` defaults to true |
| `studio` | `--port` `--no-browser` `--stop` | yes, `no_browser` defaults to true |

- `--duration` defaults to 1.5 s, or 3 s for `mechanism`. `--torque` is N·m, or N if the driver slides. `--rpm` needs a rotating driver.
- `physics` writes `try_physics.json` (§1.3) and renews `t3_preview.html`.
- `live-physics` answers `{"ok","engine","mode","url","port","pid","project","browser"}`. If a server already runs in another mode than the one asked for, it is replaced and the port changes.

```sh
t3build physics builds/gears --mode mechanism --rpm 60 --duration 2
```

### EasyEDA (§2.4)

| Command | Options | MCP tool |
| --- | --- | --- |
| `easyeda status [PROJECT]` | | `open3dbuilds_easyeda_status`, `project` optional |
| `easyeda pull PROJECT` | `--window ID` `--start-bridge` `--enclosure` | `open3dbuilds_easyeda_pull` |
| `easyeda import PROJECT` | `--file FILE` (required) `--board NAME` `--thickness MM` `--enclosure` | `open3dbuilds_easyeda_import` |
| `easyeda enclosure PROJECT` | `--lid auto\|screw\|snap` `--force` | `open3dbuilds_easyeda_enclosure` |
| `easyeda export-outline PROJECT` | `--part ID` `--out DIR` `--push` `--replace` `--window ID` | `open3dbuilds_easyeda_export_outline` |

`pull` and `import` answer:

```json
{"ok": true, "spec": "/abs/pcb_spec.json", "board": {"size": [48.0, 50.0], "thickness": 1.2},
 "counts": {"holes": 4, "components": 53, "connectors": 4}, "warnings": [], "design": "/abs/design.py"}
```

### PCB generation and circuit simulation

| Command | Options | MCP tool |
| --- | --- | --- |
| `pcb status [PROJECT]` | List board templates and check the native router | `open3dbuilds_pcb_status` |
| `pcb generate PROJECT` | `--template pwm_motor_controller\|sensor_breakout\|smart_pocket_gadget\|imu_servo_controller` or `--spec-file JSON`, `--no-enclosure` `--no-simulate` `--force` | `open3dbuilds_pcb_generate` |
| `circuit status [PROJECT]` | Check ngspice and the latest simulation | `open3dbuilds_circuit_status` |
| `circuit simulate PROJECT` | `--preset n20_6v\|dc130_5v\|ga370_12v` `--supply-v` `--pwm-duty` `--pwm-freq` `--load-torque` `--current-limit` `--duration-ms` `--no-diode` | `open3dbuilds_circuit_simulate` |
| `circuit from-pcb PROJECT` | `--supply-v` `--load-duty` | `open3dbuilds_circuit_from_pcb` |
| `circuit netlist PROJECT` | `--file FILE` (required), repeatable `--probe NAME` | CLI only |

Use underscores in MCP option names, for example `spec_file` and `supply_v`. The CLI also accepts `--board-file` for the JSON spec. Generation writes `pcb_mfg/`. Use `--force` only to replace an existing enclosure design. Run `circuit from-pcb` after generating or importing a board in the same project.

For `dip` and `pinheader`, `drillMm` defaults to 1.0 and `padDiameterMm` to 1.7. The generator requires a 0.30 mm minimum drill, a 0.15 mm minimum plated annular ring and at least `max(clearanceMm, 0.25)` mm from mounting holes to copper.

Set `"dnp": true` to keep a hand-fitted part on the board while omitting it from the JLCPCB BOM and placement files. Generation lists these designators in `dnpParts`. Set `"allowOverlap": true` on a component only for intentional body overlap, such as a capacitor under a socket. Copper checks still apply. Switching board names preserves the previous spec as `pcb_mfg/board_spec.json.bak-<timestamp>`.

`circuit from-pcb` auto-detects the board's nominal supply rail voltage when `--supply-v` / `supply_v` is omitted (across CLI, HTTP, and MCP). Nominal board power results are bound to the board's `boardSha256` in `pcb_mfg/power.json`, and `pcb_gen.order_state()` produces the single canonical `order` object returned by CLI, MCP, Studio HTTP endpoints (including `/easyeda/*`), and offline HTML. Motor/custom-netlist/firmware runs and exploratory voltage/load sweeps never overwrite or clear a nominal board power failure.

### Virtual firmware

| Command | Options | MCP tool |
| --- | --- | --- |
| `firmware status [PROJECT]` | Check compilers, saved code and flash status | `open3dbuilds_firmware_status` |
| `firmware flash PROJECT` | `--file FILE` `--lang auto\|c\|rust` | `open3dbuilds_firmware_flash` |
| `firmware step PROJECT` | `--btn ID` (repeatable) `--touch X Y` `--encoder` `--ticks` `--dt-ms` `--v3v3` `--total-ma` `--reset` `--brownout` `--png FILE` (CLI only) | `open3dbuilds_firmware_step` |

`flash` runs native code on your computer. Only use trusted sources. With no file it compiles the saved code or the bundled starter. Each CLI or MCP step starts a fresh process. Use multiple ticks in one call or keep Studio open for a continuous session. MCP accepts a button ID (`btn_a`, `btn_b`, `btn_action`) or a list in `btn`, a pixel pair in `touch`, and fractional milliseconds in `dt_ms`.

### Sculta

Needs only the `sculta` program (`~/.local/bin/sculta` or `PATH`), not the CAD engine.

| Command | Options | MCP tool |
| --- | --- | --- |
| `sculta status` | | `open3dbuilds_sculta_status`, no arguments |
| `sculta eval PROJECT` | `--script FILE` or `--code TEXT` `--title` `--scale` `--force` | `open3dbuilds_sculta_eval` |
| `sculta render PROJECT` | `--out FILE` `--size 64…4096` `--view quad\|front\|back\|right\|left\|top\|iso` | `open3dbuilds_sculta_render` |
| `sculta draw PROJECT` | `--out FILE` `--part ID` | `open3dbuilds_sculta_draw` |
| `sculta convert PROJECT` | `--to FORMAT[,FORMAT]` (required) `--part ID` `--out DIR` | `open3dbuilds_sculta_convert`, `to` required |

- `render`, `draw` and `convert` read the latest built version and answer with its `version` and the written paths.
- Formats: `glb gltf obj stl 3mf ply off usda usdz dae amf x3d wrl vox dxf step stp svg png blend fbx`. Workshop formats are in mm, scene formats in meters; each entry of `files` names its `unit`. If one format fails, `ok` is false, the others are still written and `failed` holds the reason.

## HTTP

Servers listen on `127.0.0.1` only and choose a free port unless `--port` is given. There is no login. Studio refuses other `Host` names, and both refuse a POST from another `Origin` (403).

| Route | Studio | `live-physics` | Answer |
| --- | --- | --- | --- |
| `GET /`, `GET /ping` | yes | yes | Page, name of the server |
| `GET /physics/info` | yes | yes | §1.6; Studio without MuJoCo: `{"available": false, "reason": "…"}` |
| `GET /physics/stream` | yes | yes, also `/stream` | Server-sent events at 60 Hz, §1.4 |
| `POST /physics/cmd` | yes | yes, also `/cmd` | §1.5; 400 bad request, 409 not possible in this mode |
| `GET /live-status` | yes | no | What the agent does, version, unread notes, §3.1 |
| `POST /note` | yes | no | `{"part","label","point","text"}` → `{"ok": true, "id": "n_…"}` |
| `GET /download/PATH` | yes | no | A file of the latest version |
| `GET studio/` (Canvas server) | — | — | `302` redirect to live Studio (`503` if Studio cannot start) |
| `/easyeda/*`, `/sculta/*`, `GET /artifact/PATH` | yes | no | [Below](#studio-easyeda-and-sculta) |

```sh
curl -X POST -d '{"cmd":"drive","value":true}' http://127.0.0.1:PORT/physics/cmd
# {"ok":true,"mode":"mechanism"}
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
| `GET /artifact/PATH` | | Only `sculta_quad.png`, `blueprint.svg`, `sculta_preview.png`, `exports/*`, `easyeda/*`; else 404 |

- `enclosure`, `build`, `rebuild`, `force`, `push` and `replace` are false unless noted. `push` changes the board that is open in EasyEDA Pro, so send it only when the person asked for that.
- `built` is the new version, such as `v002`.
- `needsForce: true`: `design.py` is a design of its own and was kept. Send the request again with `force: true` to replace it; a copy stays as `design.py.bak-…`.
- Status codes: 200 with `ok: false` = the tool said no (EasyEDA not connected, one format failed). 400 malformed. 403 foreign `Origin` or `Host`. 409 `code: "busy"`, another action runs. 413 too large. 422 the action failed; with `stage: "build"` the earlier steps are done and only the build failed.

```sh
curl -X POST -d '{"heights":{"U1":3.2},"rebuild":true}' http://127.0.0.1:PORT/easyeda/update-heights
# {"ok":true,"updated":["U1"],"summary":{…},"built":"v002","printWarnings":[]}
```

## Changes in v3 (2026-12-30)

- New: `easyeda` and `sculta` with 10 MCP tools, `physics --mode mechanism`, `live-physics --mode`, `/physics/*`, `/live-status`, `/easyeda/*`, `/sculta/*`, `/artifact/*`.
- Changed: `live-physics` turns the mechanism if the design has one. `--mode free` gives the former behavior.
- Nothing was removed.
