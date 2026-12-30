# API reference

Every command prints JSON. `ok: false` or an error exits with 1. MCP tools run the same command and return the same JSON; they set `isError` when it fails. The types of the MCP arguments are in `tools/list`.

Everything runs on this computer. No command needs an account or key. `design.py` is executed, so run only projects you trust.

## CLI and MCP tools

CLI: `open3dbuilds COMMAND PROJECT [options]`. MCP: `open3dbuilds_COMMAND` with `-` written as `_`, `project` required unless noted.

### Design

| Command | Options | MCP |
| --- | --- | --- |
| `open` | `--title` `--lang ja\|en\|zh` `--fresh` `--port` `--no-browser` | yes, `no_browser` defaults to true |
| `plan` | `--title` `--summary` `--size X Y Z` `--part ID=LABEL` | yes, `parts` |
| `step` | `--say` `--next` `--set KEY=NUMBER` | yes |
| `try` | `--limits` `--set KEY=NUMBER` | yes |
| `look` | `--view` `--part` `--plates` `--all` | yes, without `all` |
| `notes`, `reply NOTE TEXT` | `notes`: `--wait SECONDS` `--all` | yes, without `wait` |
| `status`, `close` | | yes |
| `init` | `--example NAME` or `--from-file FILE` | no |
| `say TEXT`, `doing TEXT`, `replay`, `setup` | | no |

### Publish

| Command | Options | MCP |
| --- | --- | --- |
| `build` | `--printer ID` `--set KEY=NUMBER` and more, see `build --help` | yes, `printer`, `set` |
| `verify` | `--version` | yes, latest version |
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
open3dbuilds physics builds/gears --mode mechanism --rpm 60 --duration 2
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
