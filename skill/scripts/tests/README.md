# Tests

Created 2026-12-30. Each file runs alone with the Python of the CAD environment and writes only to temporary folders.

```sh
cd ~/.agents/skills/t3-build/scripts
for t in tests/test_*.py; do ~/.cache/open3dbuilds/engine-635e46dfb32c/bin/python "$t" || break; done
open3dbuilds selftest
```

| File | Covers | Also needs |
| --- | --- | --- |
| `test_b2_foundation.py` | Gate of 0.7: a plush toy, a skirt, a CubeSat, an arcade cabinet and a stellarator in the same four words. Byte-identical models of what 0.6.2 published (`v062/`, see its README). Motors by their data sheet, heat, springs, no gravity, one table of materials, places near a point or under a part | MuJoCo, gmsh, scikit-fem |
| `test_commands.py` | The table of commands: MCP contract, one default everywhere, standard library only. Published geometry loads without `design.py`. No strength verdict for an unknown material | MuJoCo |
| `test_mechanism.py` | Joints, couplings, drives, live engine and its commands | MuJoCo |
| `test_easyeda.py` | Board readers, bridge (faked), generated enclosure, outline export | Node. Two real boards are skipped if missing |
| `test_studio.py` | Studio server, parameter sliders, `PCB` and `Sculta` routes with real builds, page in a real browser. EasyEDA is always faked as offline | Node with global Playwright, `sculta` |
| `test_fea_basis.py` | One solved study gives the stress for any force: linearity, weakest direction, yield load, size on the page | gmsh, scikit-fem |
| `test_fea_interactive.py` | Strength tab in a real browser: arrow, slider, section, moved load, all compared with the engine | Node with global Playwright, gmsh |
| `test_kernel_wasm.py` | `t3_kernel.wasm`: is built from the source here, agrees with Python and trimesh, speed | Node with global Playwright, Rust for the build check |
| `test_robot_core.py` | Assembly graph, loops, couplings, motors, MJCF and URDF against closed formulas | MuJoCo |
| `test_robot_e2e.py` | A robot from `design.py` to report, export by command line and MCP, physics and live commands. Colors, overlaps in poses, all floating parts in one error, force on the floor | MuJoCo |
| `test_video.py` | `video`: real MP4 files of a mechanism, a simulated robot, an external trajectory, a contact trial and loose parts, read back with `ffprobe`. Colors, motion, wrong arguments, missing `ffmpeg` | MuJoCo, `ffmpeg` with `ffprobe` |
| `test_robot_studio.py` | Joint tree and robot controls of the page on a wide screen and a phone, poses against MuJoCo, live engine, triangle budget, notice of unbuilt edits | MuJoCo, Node with global Playwright |
| `test_hand.py` | The hand in `Try it`: its mesh, exact check that it cuts into nothing, dragging, live engine (faked) | Node with global Playwright |
| `test_sculta_bridge.py` | Script to project, render, drawing, conversion | `sculta` |
| `test_report.py` | Issue report: sanitizing, diagnostics, draft and submit (`gh` is faked) | Nothing, runs with any Python from 3.9 |
| `test_integration.py` | Commands and MCP tools reach the right function with the right arguments. `look` draws real pictures. Nothing of the former canvas is left. Studio starts without a second run of `design.py` and leaves no server after a timeout. `build --changes`, compact JSON | `sculta` |

Not covered: the real EasyEDA Pro program, and real EasyEDA Pro v2 and Std files. Those tests use files written by hand.
