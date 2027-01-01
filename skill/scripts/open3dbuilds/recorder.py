"""Watch a design run and tell what changed since the last one. A part that stayed the same costs nothing."""

import hashlib
import itertools

import cadquery as cq
import numpy as np

from . import mesher
from .geometry import OVERLAP_THRESHOLD, as_manifold
from .live import read_json, write_private
from .scene import is_physical
from .trace import Stage, condense, history

STAGES = 24  # operations listed per part
TOUCH = OVERLAP_THRESHOLD  # mm³ of overlap that still counts as contact, as in the final build


def signature(stage):
    """Identity of a solid without triangulating it."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    solid = stage.solid
    if not isinstance(solid, cq.Shape):
        return hashlib.sha256(solid.vertices.tobytes() + solid.faces.tobytes()).hexdigest()[:16]
    inside, outside = GProp_GProps(), GProp_GProps()
    BRepGProp.VolumeProperties_s(solid.wrapped, inside)
    BRepGProp.SurfaceProperties_s(solid.wrapped, outside)
    points = np.array([inside.CentreOfMass().Coord(), *(v.toTuple() for v in solid.Vertices())])
    if stage.matrix is not None:
        points = points @ stage.matrix[:3, :3].T + stage.matrix[:3, 3]
    # Round before sorting. The kernel's last digits differ between identical runs.
    points = np.round(points, 5) + 0.0
    points = np.concatenate((points[:1], points[1:][np.lexsort(points[1:].T)]))
    counts = f"{inside.Mass():.8g} {outside.Mass():.8g} {len(solid.Faces())} {len(solid.Edges())} "
    return hashlib.sha256(counts.encode() + points.tobytes()).hexdigest()[:16]


def body(display):
    """A solid for boolean work, or None when the surface is not closed."""
    try:
        return as_manifold(*display.shell())
    except ValueError:
        return None


def closed(part, shown):
    """The solid of a finished part. With gaps in its surface it could be neither checked nor printed."""
    solid = body(shown)
    if solid is None or (isinstance(part.shape, cq.Shape) and not part.shape.isValid()):
        raise ValueError(f"{part.id}: the surface of this part is not closed")
    return solid


def facts(part, shown):
    return {
        "bounds": [shown.points.min(axis=0).tolist(), shown.points.max(axis=0).tolist()],
        "volume": part.shape.Volume() if isinstance(part.shape, cq.Shape) else float(part.shape.volume),
    }


class Recorder:
    # One quality for every frame. Comparing two different tessellations would show false changes.
    quality = (0.055, 0.13)

    def __init__(self, live, color=None):
        self.live = live
        self.color = color or {}
        self.file = live.root / "state.json"
        state = read_json(self.file, {}) or {}
        self.before = state.get("parts", {})
        self.sent = state.get("sent", {})
        self.now = {}
        self.parts = {}
        self.shapes = {}
        self.news = {"new": [], "changed": [], "same": [], "removed": []}

    def store(self, display):
        return self.live.mesh(*display.pack())

    # Called by Design.part -------------------------------------------------------------------

    def part(self, part, source):
        self.parts[part.id] = part
        stages = history(source)
        keys = [signature(s) for s in stages]
        # The registered solid is the authority. Only the way there comes from the chain.
        last = Stage(
            "edit" if stages else "solid" if isinstance(part.shape, cq.Shape) else "import", part.shape
        )
        final = signature(last)
        if keys and keys[-1] == final:
            stages[-1] = Stage(stages[-1].op, part.shape, stages[-1].info)
        else:
            stages.append(last)
            keys.append(final)
        look = {
            "label": part.label,
            "color": self.color.get(part.id, part.color),
            "process": part.process,
            "material": part.material,
        }
        old = self.before.get(part.id)
        shared = 0
        if old:
            shared = sum(
                1 for _ in itertools.takewhile(lambda p: p[0] == p[1], zip(keys, old["stages"]))
            )
            if shared == len(keys) == len(old["stages"]):
                self.now[part.id] = {**old, "look": look}
                self.news["same" if old["look"] == look else "changed"].append(part.id)
                return
        whole = self.display(stages[-1], part)
        self.shapes[part.id] = closed(part, whole)
        # A change further back in the history is one edit, because its later operations are not new.
        edited = old and shared < len(old["stages"])
        for stage in [Stage("edit", part.shape)] if edited else condense(stages[shared:], STAGES):
            self.live.emit("op", part=part.id, op=stage.op, info=stage.info)
        self.now[part.id] = {"stages": keys, "mesh": self.store(whole), "look": look, **facts(part, whole)}
        self.news["changed" if old else "new"].append(part.id)

    def display(self, stage, part):
        if not isinstance(stage.solid, cq.Shape):
            return mesher.from_mesh(stage.solid)
        return mesher.tessellate(stage.solid, *self.quality).moved(stage.matrix)

    def load(self, name):
        path = self.live.meshes / (name + ".bin")
        return mesher.unpack(path.read_bytes()) if path.is_file() else None

    # After the design ran --------------------------------------------------------------------

    def _sync_part_flags(self):
        """Sync locked/check_interference/keepout flags set on Part after Design.part() returns."""
        for pid, part in self.parts.items():
            if pid not in self.now:
                continue
            look = self.now[pid].setdefault("look", {})
            for attr, key in (("locked", "locked"), ("check_interference", "checkInterference")):
                if getattr(part, attr, False):
                    look[key] = True
                else:
                    look.pop(key, None)
            if getattr(part, "keepout", None) is not None:
                look["keepout"] = True
            else:
                look.pop("keepout", None)

    def finish(self, complete=True):
        """Remember this run. After an error, parts that were never reached stay as they were."""
        self._sync_part_flags()
        if complete:
            self.news["removed"] = [key for key in self.before if key not in self.now]
        else:
            self.now = {**self.before, **self.now}
        self.save()

    def save(self):
        if self.live.active:
            write_private(self.file, {"parts": self.now, "sent": self.sent})

    def solid(self, key):
        if key not in self.shapes:
            shown = self.load(self.now[key]["mesh"])
            self.shapes[key] = body(shown) if shown else None
        return self.shapes[key]

    def clashes(self):
        """Overlapping volume at rest: physical×physical, physical×checked_ref, and physical×keepout."""
        found = []
        physical = [k for k, p in self.now.items() if is_physical(p["look"])]
        checked_refs = [
            k
            for k, p in self.now.items()
            if not is_physical(p["look"])
            and p["look"].get("checkInterference")
            and not p["look"].get("keepout")
        ]
        keepouts = [k for k, p in self.now.items() if p["look"].get("keepout")]
        pairs = [
            *((a, b, False) for a, b in itertools.combinations(physical, 2)),
            *((a, b, False) for a, b in itertools.product(physical, checked_refs)),
            *((a, b, True) for a, b in itertools.product(physical, keepouts)),
        ]
        for a, b, is_ko in pairs:
            low = np.maximum(self.now[a]["bounds"][0], self.now[b]["bounds"][0])
            high = np.minimum(self.now[a]["bounds"][1], self.now[b]["bounds"][1])
            if (high - low < 1e-6).any() or not self.solid(a) or not self.solid(b):
                continue
            common = self.solid(a) ^ self.solid(b)
            if common.volume() > TOUCH:
                entry = self.locate(a, b, common.volume(), common)
                if is_ko:
                    entry["keepout"] = True
                found.append(entry)
        return sorted(found, key=lambda c: -c["mm3"])

    def locate(self, a, b, volume, common):
        box = np.reshape(common.bounding_box(), (2, 3))
        return {
            "a": a,
            "b": b,
            "mm3": float(f"{volume:.4g}"),
            "center": [round(float(x), 2) for x in box.mean(axis=0)],
            "size": [round(float(x), 2) for x in np.ptp(box, axis=0)],
        }


class Trial(Recorder):
    """Compares and measures a design like a step, but stores nothing.

    Several runs share one cache, so parts that stay the same are tessellated only once.
    """

    def __init__(self, live, cache):
        super().__init__(live)
        self.cache = cache

    def part(self, part, source):
        self.parts[part.id] = part
        last = Stage("trial", part.shape)
        key = signature(last)
        if key not in self.cache:
            shown = self.display(last, part)
            self.cache[key] = shown, closed(part, shown)
        shown, self.shapes[part.id] = self.cache[key]
        self.now[part.id] = {
            "stages": [key],
            "mesh": key,
            "look": {"process": part.process},
            **facts(part, shown),
        }
        old = self.before.get(part.id)
        change = "new" if not old else "same" if old["stages"][-1] == key else "changed"
        self.news[change].append(part.id)

    def load(self, name):
        return self.cache[name][0]

    def finish(self, complete=True):
        self._sync_part_flags()
        if complete:
            self.news["removed"] = [key for key in self.before if key not in self.now]

    def store(self, display):
        return ""

    def save(self):
        pass
