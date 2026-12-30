# Hand sculptor

Created 2026-12-30. Makes `assets/studio/hand_mesh.json`, the hand in the `Try it` tab of the studio page. No command runs it on its own. After a change here:

```sh
cd ~/.agents/skills/open3dbuilds
~/.cache/open3dbuilds/engine-635e46dfb32c/bin/python scripts/hand_sculptor                  # replaces the asset, about 10 s
~/.cache/open3dbuilds/engine-635e46dfb32c/bin/python scripts/hand_sculptor /tmp/hand.json   # writes somewhere else
~/.cache/open3dbuilds/engine-635e46dfb32c/bin/python scripts/tests/test_hand.py
```

| File | Content |
| --- | --- |
| `anatomy.py` | Bones, joint angles and the flesh around them. The shape of the hand is changed here |
| `grip.py` | Joint angles that put the pads of thumb and index finger on both sides of a knob |
| `field.py` | Distance fields: solids that melt into each other, soft brush strokes, shade between the fingers |
| `surface.py` | From the field to a closed mesh with small triangles only where the skin bends |
| `bake.py` | Nails and skin color |
| `rig.py` | Which bones move a point, the key poses, balls for collision checks, sticks for the shadow |
| `__main__.py` | Runs the steps and packs the result. `MESH` sets the number of triangles |

## The asset

The same input gives the same file, byte for byte. Lengths are mm of a life-size right hand. The origin is the middle between the two pads, +z points out of the model along the axis of a knob, the forearm leans to -y. A left hand is the mirror image in x.

| Field | Content (binary fields are Base64) |
| --- | --- |
| `n`, `vs`, `vb`, `nb` | Number of points, mm per unit, places and smooth normals (int16) |
| `cb` | Color and shade per point (4 × uint8) |
| `wb` | Three bones and the shares of the first two per point (5 × uint8) |
| `fb`, `fi` | Triangles, bytes per index |
| `rig.poses`, `gaps`, `curls`, `reach` | A 4×3 matrix (int16) for each curl of the free fingers, gap of the pinch and bone. The last column is in shares of `reach` |
| `rig.probes`, `capsules`, `nails` | Balls inside the flesh (bone, place, radius), sticks for the shadow, place of the finger nails |
| `rig.across`, `wrist`, `arm`, `armLength` | Direction from thumb to index finger, wrist, direction and length of the forearm |
