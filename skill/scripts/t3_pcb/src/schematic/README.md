# schematic/

Created 2026-12-31. Parts of `../schematic.rs`, the one schematic that `kicad.rs` and `svg.rs` draw.

| File | Contents |
| --- | --- |
| `symbols.rs` | Classification of parts, outlines, pins and texts of each symbol |
| `place.rs` | Pin sides, functional groups, columns, sections and sheet size |
| `wire.rs` | Orthogonal routing, junctions and net labels |
| `tests.rs` | Netlist, pin and overlap checks on templates and generated boards |
| `fixtures/` | Board specs for the tests: a BMI088 breakout and copies of the four templates in `pcb_gen.py` |
