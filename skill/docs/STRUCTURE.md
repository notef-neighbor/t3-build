# Structure

| Folder | Content |
| --- | --- |
| `scripts/` | `cli.py` (entry, standard library only), `engine.py` (runs inside the CAD environment), `mcp_server.py` (calls `cli.py`) |
| `scripts/open3dbuilds/` | The modules behind the commands |
| `scripts/hand_sculptor/` | Makes the hand of the `Try it` tab (`assets/studio/hand_mesh.json`), see its README |
| `scripts/tests/` | Tests, see its README |
| `docs/` | Interfaces for people who change the skill |
| `references/` | Guides that the agent reads while designing |
| `assets/` | Canvas page (`assets/viewer/engine.js` & `viewer.min.js`), examples, printer list |
| `assets/studio/` | `PCB` and `Sculta` panels of the studio page and the hand in `Try it`, see its README. The server side of the panels is `scripts/open3dbuilds/studio_tools.py` |

`mcp_server.py` → `cli.py` → `engine.py` → `open3dbuilds/*`. Two shortcuts: `cli.py` serves the canvas itself, and runs `sculta_bridge.py` without the CAD environment.

MuJoCo 4.2.0 was installed by hand into `~/.cache/open3dbuilds/engine-*`. It is in no requirements file, so a rebuilt environment lacks it and `physics`, `live-physics` and the live part of the studio stop working.
