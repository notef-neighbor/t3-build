# Tests

Created 2026-12-30. Each file runs alone with the Python of the CAD environment and writes only to temporary folders.

```sh
cd ~/.agents/skills/t3-build/scripts
for t in tests/test_*.py; do ~/.cache/open3dbuilds/engine-635e46dfb32c/bin/python "$t" || break; done
open3dbuilds selftest
```

| File | Covers | Also needs |
| --- | --- | --- |
| `test_mechanism.py` | Joints, couplings, drives, live engine and its commands | MuJoCo |
| `test_easyeda.py` | Board readers, bridge (faked), generated enclosure, outline export | Node. Two real boards are skipped if missing |
| `test_studio.py` | Studio server, `PCB` and `Sculta` routes with real builds, page in a real browser. EasyEDA is always faked as offline | Node with global Playwright, `sculta` |
| `test_hand.py` | The hand in `Try it`: its mesh, exact check that it cuts into nothing, dragging, live engine (faked) | Node with global Playwright |
| `test_sculta_bridge.py` | Script to project, render, drawing, conversion | `sculta` |
| `test_report.py` | Issue report: sanitizing, diagnostics, draft and submit (`gh` is faked) | Nothing, runs with any Python from 3.9 |
| `test_integration.py` | Commands and MCP tools reach the right function with the right arguments | `sculta` |

Not covered: the real EasyEDA Pro program, and real EasyEDA Pro v2 and Std files. Those tests use files written by hand.
