"""Draw the design into a PNG without a browser or a server, so that an agent can check the shape itself."""

from __future__ import annotations

import secrets
from pathlib import Path

import numpy as np

from . import mesher
from .live import Live, read_json
from .scene import is_keepout, is_locked_ref, is_physical, load as load_scene

# Directions from the model to the eye. Straight up has no upper edge of the picture, hence the small tilt.
VIEWS = {
    "iso": (0.86, -1.35, 1.05), "front": (0, -1, 0), "back": (0, 1, 0), "left": (-1, 0, 0),
    "right": (1, 0, 0), "top": (0, -1e-4, 1), "bottom": (0, -1e-4, -1),
}  # fmt: skip
SIZE = 1400, 1000
FILL = 0.9  # share of the picture that the model takes


def _current(project, live):
    """ID, look and mesh of every part as the last step or build left it, otherwise from the newest version."""
    parts = (read_json(live.root / "state.json") or {}).get("parts", {})
    files = {key: live.meshes / f"{part['mesh']}.bin" for key, part in parts.items()}
    if files and all(file.is_file() for file in files.values()):
        return [(key, parts[key]["look"], mesher.unpack(file.read_bytes())) for key, file in files.items()]
    loaded = load_scene(project, physics=False)["parts"]
    return [(p["id"], p, mesher.from_mesh(p["mesh"])) for p in loaded]


def _plates(project):
    """The printed parts of the newest version where its 3MF files put them, plates side by side."""
    scene = load_scene(project, physics=False)
    printed = [p for p in scene["parts"] if p.get("bed") and p.get("placement")]
    if not scene["version"] or not printed:
        raise ValueError("There are no print plates yet. Run build first")
    (width, depth), origin = scene["report"]["bed"][:2], scene["report"]["machine"].get("origin", (0, 0))
    found = []
    for number in sorted({p["bed"] for p in printed}):
        left = (number - 1) * width * 1.1
        corners = np.array([[0, 0, 0], [width, 0, 0], [width, depth, 0], [0, depth, 0]]) + [left, 0, -0.2]
        plate = mesher.Display(corners, np.tile([0.0, 0, 1], (4, 1)), np.array([[0, 1, 2], [0, 2, 3]]),
                               np.array([[0, 1], [1, 2], [2, 3], [3, 0]]))  # fmt: skip
        found.append((f"plate-{number}", {"color": "#d8d6cf"}, plate))
        for p in (p for p in printed if p["bed"] == number):
            place = np.array(p["placement"], float)
            place[:2, 3] += left - origin[0], -origin[1]
            found.append((p["id"], p, mesher.from_mesh(p["mesh"]).moved(place)))
    return found


def _draw(parts, framed, view, target):
    import vtkmodules.vtkRenderingOpenGL2  # noqa: F401  registers the renderer
    from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
    from vtkmodules.vtkCommonCore import vtkPoints
    from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkPolyData
    from vtkmodules.vtkIOImage import vtkPNGWriter
    from vtkmodules.vtkRenderingCore import (
        vtkActor, vtkPolyDataMapper, vtkRenderer, vtkRenderWindow, vtkWindowToImageFilter,
    )  # fmt: skip

    def cells(indices):
        made = vtkCellArray()
        made.SetData(indices.shape[1], numpy_to_vtkIdTypeArray(indices.astype(np.int64).ravel(), deep=1))
        return made

    renderer, window = vtkRenderer(), vtkRenderWindow()
    renderer.SetBackground(1, 1, 1)
    vtkPolyDataMapper.SetResolveCoincidentTopologyToPolygonOffset()  # edges lie exactly on their faces
    for _, look, mesh in parts:
        points = vtkPoints()
        points.SetData(numpy_to_vtk(mesh.points.astype(np.float32), deep=1))
        for edges in (False, True):
            data, mapper, actor = vtkPolyData(), vtkPolyDataMapper(), vtkActor()
            data.SetPoints(points)
            data.GetPointData().SetNormals(numpy_to_vtk(mesh.normals.astype(np.float32), deep=1))
            (data.SetLines if edges else data.SetPolys)(cells(mesh.edges if edges else mesh.faces))
            mapper.SetInputData(data)
            actor.SetMapper(mapper)
            paint = actor.GetProperty()
            paint.SetInterpolationToPhong()
            paint.SetLighting(not edges)
            color = "#20201d" if edges else look.get("color") or "#247572"
            paint.SetColor(*(int(color[i : i + 2], 16) / 255 for i in (1, 3, 5)))
            paint.SetAmbient(0.4)
            paint.SetDiffuse(0.65)
            paint.SetLineWidth(1.5)
            opacity = (
                0.18
                if is_keepout(look)
                else 0.85
                if is_locked_ref(look)
                else 0.28
                if not is_physical(look)
                else 1.0
            )
            paint.SetOpacity(opacity)
            renderer.AddActor(actor)

    eye = np.array(VIEWS[view], float) / np.linalg.norm(VIEWS[view])
    right = np.cross([0, 0, 1], eye)
    right /= np.linalg.norm(right)
    axes = np.array([right, np.cross(eye, right), eye])
    seen = np.concatenate([mesh.points for _, _, mesh in framed]) @ axes.T
    low, high = seen.min(axis=0), seen.max(axis=0)
    center, (wide, tall, deep) = (low + high) / 2 @ axes, high - low
    camera = renderer.GetActiveCamera()
    camera.ParallelProjectionOn()
    camera.SetFocalPoint(*center)
    camera.SetPosition(*(center + eye * (deep + 100)))
    camera.SetViewUp(*axes[1])
    camera.SetParallelScale(max(tall, wide * SIZE[1] / SIZE[0], 0.01) / 2 / FILL)
    renderer.ResetCameraClippingRange()

    window.SetOffScreenRendering(1)
    window.SetMultiSamples(8)
    window.SetSize(*SIZE)
    window.AddRenderer(renderer)
    window.Render()
    picture, writer = vtkWindowToImageFilter(), vtkPNGWriter()
    picture.SetInput(window)
    picture.ReadFrontBufferOff()
    writer.SetInputConnection(picture.GetOutputPort())
    writer.SetFileName(str(target))
    writer.Write()


def look(project, view="iso", part=None, plates=False, everything=False) -> dict:
    """Save one picture. Reference parts are glass and may be cut off, unless `everything` has to fit."""
    if view not in VIEWS:
        raise ValueError(f"Unknown view {view}. Choose one of {', '.join(VIEWS)}")
    project = Path(project)
    live = Live(project)
    if not live.active:
        live.create()
    parts = _plates(project) if plates else _current(project, live)
    if part:
        known = [key for key, _, _ in parts]
        if part not in known:
            raise ValueError(f"Unknown part {part}. Known parts: {', '.join(known)}")
        parts = [p for p in parts if p[0] == part]
    framed = [
        p
        for p in parts
        if everything or (not is_keepout(p[1]) and (is_physical(p[1]) or is_locked_ref(p[1])))
    ] or parts
    target = live.root / "shots" / f"{secrets.token_hex(4)}.png"
    target.parent.mkdir(exist_ok=True)
    _draw(parts, framed, view, target)
    if not target.is_file():
        raise ValueError("The picture could not be drawn on this computer")
    state, design = live.root / "state.json", project / "design.py"
    old = not plates and state.is_file() and design.is_file() and design.stat().st_mtime > state.stat().st_mtime
    return {"image": str(target), "view": view, **({"stale": "design.py changed since. Run step first"} if old else {})}
