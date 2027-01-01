# Motion, assembly paths and strength

- [Motion](#motion)
- [Computed paths](#computed-paths)
- [Can it be assembled?](#can-it-be-assembled)
- [Spin trial](#spin-trial)
- [Strength estimate](#strength-estimate)

## Motion

`d.drive` defines the motion that the person can play in the Studio, `d.move` says how each part follows.

```python
import cadquery as cq


def build(d):
    d.title = "Drawer"
    gap = 0.3
    case = cq.Workplane("XY").box(60, 80, 30).faces("<Y").workplane().rect(54, 24).cutBlind(-76)
    tray = cq.Workplane("XY").box(54 - 2 * gap, 75, 24 - 2 * gap).translate((0, -2.5, 0))
    d.part("case", case, label="Case", color="#247572", print_rot=(-90, 0, 0))
    d.part("tray", tray, label="Drawer", color="#ed733f")
    d.drive("Pull out", 60, unit="mm", seconds=3, samples=25)
    d.move("tray", slide=(0, -60, 0))
```

- `d.drive(label, span, unit="°", seconds=6, loop=False, samples=9)`. `span` is the number shown at the end of the way.
- `d.move(key, slide=(0,0,0), axis=(0,0,1), pivot=(0,0,0), degrees=0)`. First the rotation about `axis` through `pivot`, then the shift, both in the assembled model. Only the end is given, the way there is even.
- Gears: turn both, with opposite signs and the ratio of their teeth. `loop=True` needs an end that looks like the start.

`build` moves the parts through `samples` positions (2 to 181) and stops when two of them overlap by more than 0.0001 mm³. The error says where. `step` only checks the assembled position.

- Choose the steps smaller than the narrowest feature. For gears avoid a whole number of teeth per step, or every sample looks alike.
- Something thin can still slip through between two positions. Add a `d.check` or `d.clearance` for critical gaps.
- The motion is prescribed. It shows neither torque nor friction nor play.

## Computed paths

`d.track` takes a list of `[t, degrees, dx, dy, dz]` from all zeros to `t = 1`, for cranks, cams and levers:

```python
import math

import cadquery as cq


def build(d):
    d.title = "Crank and yoke"
    crank = cq.Workplane("XY").circle(20).extrude(4)
    crank = crank.faces(">Z").workplane().center(12, 0).circle(3).extrude(5)
    yoke = cq.Workplane("XY", origin=(12, 0, 5)).box(16, 46, 4, centered=(True, True, False))
    yoke = yoke.union(cq.Workplane("XY", origin=(19, 0, 5)).box(40, 8, 4, centered=(False, True, False)))
    yoke = yoke.cut(cq.Workplane("XY", origin=(12, 0, 0)).slot2D(34, 6.6, 90).extrude(20))
    d.part("crank", crank, label="Crank", color="#ed733f")
    d.part("yoke", yoke, label="Yoke", color="#247572")
    d.drive("Turn", 360, samples=49, loop=True)
    d.move("crank", degrees=360)
    turns = [i / 48 for i in range(49)]
    d.track("yoke", [[t, 0, 12 * math.cos(2 * math.pi * t) - 12, 0, 0] for t in turns])
```

Between two entries the way is straight. Use enough of them that the error stays well below the gap.

## Can it be assembled?

A scenario is another way to move the same parts, for example taking them apart. It is checked like the main motion and needs a `d.drive` in the same design.

```python
import cadquery as cq


def build(d):
    d.title = "Pin in a block"
    block = (
        cq.Workplane("XY")
        .box(30, 30, 20, centered=(True, True, False))
        .faces(">Z")
        .workplane()
        .hole(8.5, 15)
    )
    pin = cq.Workplane("XY", origin=(0, 0, 5)).circle(4).extrude(25)
    d.part("block", block, label="Block", color="#247572")
    d.part("pin", pin, label="Pin", color="#ed733f")
    d.drive("Turn the pin", 360, loop=True, samples=13)
    d.move("pin", degrees=360)
    out = d.scenario("Take it apart", seconds=4, samples=21, description="The pin comes out upwards.")
    out.track("pin", [[0, 0, 0, 0, 0], [1, 0, 0, 0, 30]])
```

Also check that a hand, a screwdriver and the screws reach their place.

## Spin trial

For gears and wheels, `d.spin(impulse=0.000095, damping=0.000012)` lets the person flick the input wheel in the studio. It needs a looping `d.drive` in degrees and only `d.move` rotations. Impulse is in N·m·s, damping in N·m·s/rad. The inertia comes from the solid parts, the damping is your guess. It does not predict how long the real thing turns.

## Strength estimate

Only with a known load, support and material. The first use installs two more packages, gmsh and scikit-fem. gmsh is GPL software.

```python
import cadquery as cq


def build(d):
    d.title = "Bracket arm"
    arm = cq.Workplane("XY").box(80, 16, 6)
    d.part("arm", arm, label="Arm", color="#247572", material="PETG", density=1.27)
    d.stress("arm", fixed="-x", loaded="+x", force=(0, 0, -10), size=4)
```

- `force` is the total in N, `size` is the element size in mm. Stiffness comes from the `material` of the part. `material="steel"` tries another one, and `young` in MPa and `poisson` win over both. Optional `preset="lanyard_pull"|"button_press"|"snap_deflect"` sets ergonomic default force & labels (explicit `force=` overrides).
- Passive spring joints (`d.joint(..., stiffness=..., springref=...)` without a motor) oscillate indefinitely unless you also set positive `damping=` (rule of thumb: `c_crit ≈ 2·sqrt(stiffness·I)`).
- `fixed` and `loaded` name the outermost flat faces: `-x +x -y +y -z +z`. To use only a piece, give a box: `["+z", [xmin, ymin, zmin], [xmax, ymax, zmax]]`. Any other surface is `dict(near=((x, y, z), radius))`, around a point, or `dict(touch="lid")`, where another part lies against this one. `normal="+z"` in either keeps only the faces that look that way.
- Elastomers (such as TPU 95A) report `peakStrainPct` alongside stress: if linear strain exceeds the material's `linear_strain_limit_pct` (5% for TPU), the verdict honestly becomes `notEvaluated` (`large_strain_hyperelastic`) instead of faking a linear small-strain pass.
- The result is the largest displacement and the stress in each element. Halve `size` and compare. If the displacement changes much, the mesh is too coarse. The peak stress at a sharp corner or at the support always grows and means little.
- The studio compares the stress with the yield strength of the part's `material`. For a material that it does not know, it says so and gives no verdict. The names it knows are in `reason`.
- It assumes a solid, even material that springs back. Layers, infill, screws, impact, buckling and creep are not in it. Printed parts can break at a fraction of the calculated load across the layers.
- Give the assumptions with the number, and never turn it into a promise or a safety factor. Where a failure could hurt someone, a qualified person has to check it.
