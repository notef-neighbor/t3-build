# Structure

| Folder | Content |
| --- | --- |
| `scripts/` | `commands.py` (the one table of commands, options and defaults, standard library only), `cli.py` (entry, standard library only), `engine.py` (runs inside the CAD environment), `mcp_server.py` (calls `cli.py`) |
| `scripts/open3dbuilds/` | The modules behind the commands. `robot.py` compiles joints to MJCF and URDF. `scene.py` has the published assembly in four words (`Body`, `Site`, `Relation`, `State`) plus the canonical `PROCESSES` capability table and role predicates. `materials.py` is the one table of densities, stiffness, strength, optical finish, and DFM traits. `dfm.py` holds declarative DFM profiles & order manifests, `render.py` drives Blender Cycles / Sculta fallback, and `answer.py` has the bilingual sentences of the solvers |
| `scripts/hand_sculptor/` | Makes the hand of the `Try it` tab (`assets/studio/hand_mesh.json`), see its README |
| `scripts/t3_kernel/` | Rust source of the 3D kernel: picking, strength for any force and its sections, the free fall, the hand. `build.sh` writes `assets/studio/t3_kernel.wasm`, and `assets/studio/kernel.js` is the bridge to it. See its README |
| `scripts/tests/` | Tests, see its README. `v062/` holds versions that 0.6.2 published, for the proof that they still give the same models |
| `docs/` | Interfaces for people who change the skill |
| `references/` | Guides that the agent reads while designing |
| `assets/` | Examples, printer list, firmware demos, icons |
| `assets/studio/` | The Studio page, the only interface, see its README. Its server is `scripts/open3dbuilds/studio_server.py`, the tools behind the panels are in `studio_tools.py` |

`mcp_server.py` → `cli.py` → `engine.py` → `open3dbuilds/*`. All three read `commands.py`. Shortcut: `cli.py` runs `sculta`, `circuit`, `pcb`, `firmware` and `report` itself, without the CAD environment.

`install.sh` installs `mujoco>=4.2.0` and `websockets` into `~/.cache/open3dbuilds/engine-*` alongside the CAD packages. If you rebuild the CAD environment without `install.sh`, install `mujoco>=4.2.0` and `websockets` as well so `physics`, `video`, and live `Try it` keep working.
