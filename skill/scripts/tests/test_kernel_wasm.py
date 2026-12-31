"""The 3D kernel (`scripts/t3_kernel`) as the page and Python use it.

Run with the engine Python:  python tests/test_kernel_wasm.py

Every calculation runs twice, in `t3_kernel.wasm` under Node and in the library that `build.sh --native` makes, and both
have to agree with each other and with plain formulas written down here. The browser classes open pages from `file://` in
Chromium and WebKit through Node's Playwright. What is not installed is skipped. `cargo test` covers the inside.
"""

import base64
import ctypes
import gzip
import json
import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

import numpy as np

import test_hand as hands
import test_studio as studio

from open3dbuilds import stress

CRATE = Path(__file__).resolve().parents[1] / "t3_kernel"
STUDIO = hands.WASM.parent
KINDS = {"f32": np.float32, "f64": np.float64, "u32": np.uint32, "u16": np.uint16, "i16": np.int16, "u8": np.uint8}
PINCH, WRAP, PRESS, PALM = range(4)
BONES = 17
EYE = np.eye(4, dtype=np.float32).ravel()


def setUpModule():
    hands.setUpModule()


def signatures():
    """name -> (types of the arguments, type of the result) of all exported functions, from the Rust source."""
    found = {}
    for path in sorted((CRATE / "src").glob("*.rs")):
        for name, args, back in re.findall(r'no_mangle\]\s*pub (?:unsafe )?extern "C" fn (\w+)\(([^)]*)\)(?: -> ([^{]+?))? \{', path.read_text("utf-8")):
            found[name] = ([a.split(":")[1].strip() for a in args.split(",") if ":" in a], (back or "").strip())
    return found


# Both builds behind the same few calls ------------------------------------------------------------------

NODE = r"""
const K = new WebAssembly.Instance(new WebAssembly.Module(require('fs').readFileSync(process.argv[2])), { m: Math }).exports;
const T = { f32: Float32Array, f64: Float64Array, u32: Uint32Array, u16: Uint16Array, i16: Int16Array, u8: Uint8Array };
const act = {
  call: a => K[a.name](...a.args.map(x => x === 'inf' ? Infinity : x)) ?? null,
  write: a => { const raw = Buffer.from(a.raw, 'base64'); new Uint8Array(K.memory.buffer, a.at, raw.length).set(raw); return null; },
  read: a => Buffer.from(K.memory.buffer, a.at, a.bytes).toString('base64'),
};
require('readline').createInterface({ input: process.stdin }).on('line', line => {
  const a = JSON.parse(line);
  let answer;
  try { answer = { value: act[a.act](a) }; } catch (e) { answer = { error: String(e) }; }
  console.log(JSON.stringify(answer, (k, v) => v === Infinity ? 'inf' : v));
});
"""


class Kernel:
    def put(self, kind, values):
        raw = np.asarray(values, KINDS[kind]).tobytes()
        at = self.call("reserve", max(16, len(raw)))
        self.write(at, raw)
        return at

    def get(self, kind, at, count):
        return np.frombuffer(self.read(at, count * np.dtype(KINDS[kind]).itemsize), KINDS[kind])

    def arg(self, first, *values):
        flat = np.concatenate([np.ravel(np.asarray(v, float)) for v in values])
        self.write(self.io + 8 * first, flat.tobytes())

    def out(self, first, count):
        return self.get("f64", self.io + 8 * first, count)


class Wasm(Kernel):
    def __init__(self):
        self.folder = tempfile.TemporaryDirectory(prefix="o3d_kernel_")
        script = Path(self.folder.name) / "kernel.cjs"
        script.write_text(NODE)
        self.child = subprocess.Popen(["node", str(script), str(hands.WASM)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.io = self.call("io")

    def ask(self, **what):
        self.child.stdin.write(json.dumps(what) + "\n")
        self.child.stdin.flush()
        answer = json.loads(self.child.stdout.readline())
        if "error" in answer:
            raise AssertionError(f"{what}: {answer['error']}")
        return float("inf") if answer["value"] == "inf" else answer["value"]

    def call(self, name, *args):
        return self.ask(act="call", name=name, args=["inf" if x == float("inf") else x for x in args])

    def write(self, at, raw):
        self.ask(act="write", at=at, raw=base64.b64encode(raw).decode())

    def read(self, at, size):
        return base64.b64decode(self.ask(act="read", at=at, bytes=size))

    def close(self):
        self.child.stdin.close()
        self.child.wait(20)
        self.child.stdout.close()
        self.folder.cleanup()


class Native(Kernel):
    def __init__(self, path):
        self.lib = ctypes.CDLL(str(path))
        plain = {"usize": ctypes.c_size_t, "u32": ctypes.c_uint32, "i32": ctypes.c_int32, "f32": ctypes.c_float, "f64": ctypes.c_double, "": None}
        for name, (args, back) in signatures().items():
            function = getattr(self.lib, name)
            function.argtypes = [plain.get(a, ctypes.c_void_p) for a in args]
            function.restype = plain.get(back, ctypes.c_void_p)
        self.io = self.call("io")

    def call(self, name, *args):
        return getattr(self.lib, name)(*args)

    def write(self, at, raw):
        ctypes.memmove(at, raw, len(raw))

    def read(self, at, size):
        return ctypes.string_at(at, size)

    def close(self):
        pass


class FileTest(unittest.TestCase):
    """What is in the file, without running it."""

    def test_imports_are_plain_functions_of_math(self):
        raw = hands.WASM.read_bytes()
        self.assertEqual(raw[:8], b"\0asm\x01\0\0\0")
        at, imports = 8, []

        def number():
            nonlocal at
            value = shift = 0
            while True:
                byte = raw[at]
                at += 1
                value |= (byte & 127) << shift
                shift += 7
                if byte < 128:
                    return value

        def text():
            nonlocal at
            size = number()
            at += size
            return raw[at - size : at].decode()

        while at < len(raw):
            section, size = raw[at], None
            at += 1
            size = number()
            end = at + size
            if section == 2:
                for _ in range(number()):
                    imports.append((text(), text(), raw[at]))
                    at += 1
                    number()
                self.assertEqual(at, end)
            at = end
        # Kind 0 is a function. 0x7e would be the compact form that Binaryen writes with --all-features and no browser reads.
        self.assertEqual({(module, kind) for module, _, kind in imports}, {("m", 0)})
        self.assertLessEqual({name for _, name, _ in imports}, {"sin", "cos", "acos", "cbrt", "exp"})

    def test_small_enough_for_a_page(self):
        raw = hands.WASM.read_bytes()
        self.assertLess(len(raw), 256 * 1024)
        self.assertLess(len(base64.b64encode(gzip.compress(raw, 9))), 128 * 1024)

    @unittest.skipUnless((Path.home() / ".cargo/bin/cargo").exists() and shutil.which("wasm-opt"), "needs cargo and wasm-opt")
    def test_the_file_comes_from_this_source(self):
        made = subprocess.run(["bash", str(CRATE / "build.sh"), "--check"], capture_output=True, text=True, timeout=600)
        self.assertEqual((made.returncode, made.stdout.strip()), (0, "t3_kernel.wasm is up to date"), made.stderr)


def hills(n=24):
    x, y = np.meshgrid(np.arange(n + 1.0), np.arange(n + 1.0))
    points = np.stack([x, y, 5 * np.sin(x * 0.4) * np.cos(y * 0.3)], -1).reshape(-1, 3).astype(np.float32)
    a = (np.arange(n)[:, None] * (n + 1) + np.arange(n)).ravel()
    return points, np.concatenate([np.stack([a, a + 1, a + n + 1], 1), np.stack([a + 1, a + n + 2, a + n + 1], 1)])


def ray_hits(points, faces, origin, direction):
    """Möller and Trumbore for all triangles at once: the nearest distance and its triangle, or (inf, -1)."""
    a, b, c = points.astype(float)[faces].transpose(1, 0, 2)
    e1, e2, back = b - a, c - a, origin - a
    p = np.cross(direction, e2)
    det = (e1 * p).sum(1)
    with np.errstate(divide="ignore", invalid="ignore"):
        u = (back * p).sum(1) / det
        q = np.cross(back, e1)
        v, t = (q @ direction) / det, (e2 * q).sum(1) / det
    t = np.where((abs(det) >= 1e-7) & (u >= 0) & (u <= 1) & (v >= 0) & (u + v <= 1) & (t > 0.5), t, np.inf)
    return (t.min(), int(t.argmin())) if np.isfinite(t.min()) else (np.inf, -1)


def directions(count, seed):
    v = np.random.default_rng(seed).normal(size=(count, 3))
    return v / np.linalg.norm(v, axis=1)[:, None]


def von_mises(q, f):
    x, y, z = f
    return np.sqrt(np.maximum(q @ np.array([x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z]), 0))


def study(seed=1, count=6):
    """Tetrahedra of a block with a random stress and shift per newton. Not solved: only the evaluation is under test."""
    dice = np.random.default_rng(seed)
    grid = np.arange((count + 1) ** 3).reshape((count + 1,) * 3)
    nodes = np.stack(np.meshgrid(*[np.arange(count + 1.0)] * 3, indexing="ij"), -1).reshape(-1, 3).astype(np.float32)
    first = np.stack(np.meshgrid(*[np.arange(count)] * 3, indexing="ij"), -1).reshape(-1, 3)
    tets = []
    for way in ((0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)):
        at = first.copy()
        corners = [grid[tuple(at.T)]]
        for axis in way:
            at[:, axis] += 1
            corners.append(grid[tuple(at.T)])
        tets.append(np.stack(corners, 1))
    tets = np.concatenate(tets)
    faces = np.concatenate([np.delete(tets, k, 1) for k in range(4)])
    _, index, times = np.unique(np.sort(faces, 1), axis=0, return_index=True, return_counts=True)
    outer = index[times == 1]
    a = dice.uniform(-1, 1, (len(tets), 3, 3)) * np.array([1.0, 0.3, 0.05])
    full = np.einsum("eki,ekj->eij", a, a)
    return {"nodes": nodes, "tets": tets, "tris": faces[outer], "owner": outer % len(tets), "q": full[:, stress.PAIRS[0], stress.PAIRS[1]],
            "disp": dice.uniform(-0.01, 0.01, (len(nodes), 3, 3))}  # fmt: skip


HAND = json.loads(hands.ASSET.read_text("utf-8"))


class Session:
    """The kernel with calls that take and give arrays."""

    def __init__(self, kernel):
        self.k = kernel

    def scene(self, *parts):
        """(points, faces) or (points, faces, axis, pivot, degrees)"""
        self.k.call("scene_clear")
        for points, faces, *turn in parts:
            axis, pivot, degrees = turn or ((0, 0, 1), (0, 0, 0), 0)
            self.k.arg(0, bool(turn), pivot, axis, degrees, [0, 0, 0])
            self.k.call("part_add", self.k.put("f32", points), len(points), self.k.put("u32", faces), len(faces), 0, 0, 0)
        self.count = len(parts)

    def pick(self, origin, direction, mats=None):
        self.k.arg(0, origin, direction)
        mats = self.k.put("f32", np.tile(EYE, self.count) if mats is None else mats)
        part = self.k.call("pick", mats, self.k.put("u8", np.ones(self.count)), 1e9)
        return part, (self.k.out(0, 8) if part >= 0 else None)

    def snap(self, part, place, far=1e9):
        self.k.arg(0, place)
        return self.k.call("snap", part, far), self.k.out(0, 7)

    def open_study(self, s, packed=False):
        q, scale, scales, frame, disp = self.k.put("f32", s["q"]), 0, 0, None, s["disp"]
        if packed:  # as the page gets it: 16 bits in a frame of its own
            basis = stress.pack_basis(s["q"], s["disp"])
            frame, _, disp = stress.unpack_basis(basis)
            q, scale, scales = self.k.put("i16", stress.unpack(basis)["q"]), self.k.put("f32", basis["qScale"]), 1
        return self.k.call("fea_open", self.k.put("f32", s["nodes"]), len(s["nodes"]), self.k.put("u32", s["tets"]), q, scale, scales, len(s["tets"]),
                           self.k.put("f32", disp), self.k.put("u32", s["tris"]), self.k.put("u32", s["owner"]), len(s["tris"]),
                           0 if frame is None else self.k.put("f64", frame))  # fmt: skip

    def paint(self, study, force, bend, red, triangles):
        room = [self.k.call("reserve", triangles * 36) for _ in range(3)]
        self.k.call("fea_paint", study, *force, bend, red, *room)
        return [self.k.get("f32", at, triangles * 9) for at in room]

    def cut(self, study, normal, d, red, most):
        room = [self.k.call("reserve", most * 36) for _ in range(3)]
        count = self.k.call("fea_cut", study, *normal, d, red, *room, most)
        surface = int(self.k.out(0, 1)[0])
        return count, surface, [self.k.get("f32", at, count * 9) for at in room]

    def open_hand(self, radius, low, scale=0.9):
        k, rig, n = self.k, HAND["rig"], HAND["n"]
        k.arg(0, HAND["vs"], rig["reach"], scale, radius, low, rig["gaps"], rig["curls"], rig["arm"], rig["across"][:2], 0, rig["wrist"], rig["joints"], rig["rest"])
        probes = hands.numbers(rig["probes"], "<f4")
        k.call("hand_open", n, k.put("i16", hands.numbers(HAND["vb"], "<i2")), k.put("i16", hands.numbers(HAND["nb"], "<i2")), k.put("u8", hands.numbers(HAND["wb"], "u1")),
               k.put("i16", hands.numbers(rig["poses"], "<i2")), k.put("f32", probes), len(probes) // 5)  # fmt: skip

    def plan(self, part, grip, eye, ground, hit=None, normal=None):
        look = np.array(eye, float) / np.linalg.norm(eye)
        self.k.arg(0, look * 420, look, [0, 0, 1], ground, 1.5, hit is not None, hit or [0] * 3, normal or [0] * 3, 0, 0, [0] * 9, hit is None)
        found = self.k.call("hand_plan", part, grip, self.k.put("f32", EYE))
        o = self.k.out(0, 28)
        return dict(grip=grip, turn=o[:9], side=o[9], out=o[10:13], offset=o[13:16], curl=o[16], gap=o[17], clip=o[18], cost=o[19], end=int(o[20]),
                    local=o[21:24], ground=ground) if found else None  # fmt: skip

    def pose(self, grip, gap=0.0, curl=0.0, close=0.0, held=-1, plan=None):
        mats, place = self.k.call("reserve", BONES * 48), 0
        if plan:
            place = self.k.put("f64", np.concatenate([plan["turn"], [plan["side"]], plan["local"] + plan["offset"]]))
            self.k.arg(0, plan["local"], [0, 0, 1], plan["ground"])
        touch = self.k.call("hand_pose", grip, gap, curl, close, place, held, plan["end"] if plan else -1, mats)
        return touch, self.k.get("f32", mats, BONES * 12).reshape(BONES, 4, 3).astype(float)


JOINTS = np.array(HAND["rig"]["joints"], float)
PARENT = [0, 0, 0, 2, 3, 0, 5, 6, 0, 8, 9, 0, 11, 12, 0, 14, 15]
POINTS = hands.numbers(HAND["vb"], "<i2").reshape(-1, 3) * HAND["vs"]


def weights():
    raw = hands.numbers(HAND["wb"], "u1").reshape(-1, 5).astype(int)
    share, full = raw[:, 3:], np.zeros((len(raw), BONES))
    for column, w in zip(raw[:, :3].T, (share[:, 0], share[:, 1], 255 - share.sum(1))):
        np.add.at(full, (np.arange(len(raw)), column), w / 255)
    return full


WEIGHTS = weights()


def bone_drift(bones):
    """The largest change of a bone length against the sculpted hand, in shares of it."""
    at = lambda bone, joint: np.append(JOINTS[joint], 1) @ bones[bone]  # noqa: E731
    long = [(b, np.linalg.norm(JOINTS[b] - JOINTS[PARENT[b]])) for b in range(2, BONES) if PARENT[b] >= 2]
    return max(abs(np.linalg.norm(at(b, b) - at(PARENT[b], PARENT[b])) / size - 1) for b, size in long)


def skin(plan, bones, scale=0.9):
    """All points of the hand in the axes of the model."""
    local = np.einsum("nb,bki,nk->ni", WEIGHTS, bones, np.c_[POINTS, np.ones(len(POINTS))]) * [plan["side"], 1, 1] * scale
    return local @ np.reshape(plan["turn"], (3, 3)) + plan["local"] + plan["offset"]


def rod_mesh(radius, length, center, axis="z"):
    mesh = hands.rod(radius, length, center, axis)
    return np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces)


def box_mesh(size, center):
    mesh = studio.box(size, center)
    return np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces)


CRANK = ((0, 0, 1), (36, 0, 0), 720)
# grip -> (parts, the one to hold, place, normal, camera, height of the desk)
HOLDS = {
    PINCH: ([box_mesh((124, 88, 7), (0, 0, 3.5)), (*rod_mesh(18, 6, (36, 0, 11.4)), *CRANK), (*rod_mesh(3.8, 12, (47.2, 0, 20.4)), *CRANK)], 2, None, None, (1, -1, 0.8), -1),
    WRAP: ([rod_mesh(16, 150, (0, 0, 75))], 0, [11.3, -11.3, 80], [0.7071, -0.7071, 0], (1, -1, 0.5), 0),
    PRESS: ([box_mesh((90, 60, 30), (0, 0, 15)), rod_mesh(6, 4, (10, 5, 32))], 1, [10, 5, 34], [0, 0, 1], (1, -1, 0.8), 0),
    PALM: ([box_mesh((190, 150, 40), (0, 0, 20))], 0, [0, 0, 40], [0, 0, 1], (0.4, -1, 0.9), 0),
}  # fmt: skip


def inside(points, parts):
    """How deep each point lies in the nearest of the convex parts, in mm; negative outside."""
    deepest = np.full(len(points), -np.inf)
    for vertices, faces, *_ in parts:
        a, b, c = vertices.astype(float)[faces].transpose(1, 0, 2)
        n = np.cross(b - a, c - a)
        n /= np.linalg.norm(n, axis=1)[:, None]
        deepest = np.maximum(deepest, ((a * n).sum(1) - points @ n.T).min(1))
    return deepest


def everything(s):
    """The results of all parts of the kernel, one after the other, to compare two builds."""
    out, points, faces = {}, *hills()
    s.scene((points, faces), box_mesh((4, 4, 30), (12, 12, 0)))
    s.k.call("part_tree", 0)
    s.k.call("part_tree", 1)
    rays = [(np.array([12, 12, 0]) + 40 * d, -d + 0.2 * e) for d, e in zip(directions(60, 1), directions(60, 2))]
    out["pick"] = np.concatenate([np.append(o if part >= 0 else np.zeros(8), part) for part, o in (s.pick(a, b / np.linalg.norm(b)) for a, b in rays)])
    out["snap"] = np.concatenate([s.snap(0, p, 60)[1] for p, _ in rays])
    s.k.call("space_open", -1, 40.0)

    def air(place):
        s.k.arg(0, place)
        return s.k.call("space_air", -1, 40.0)

    out["air"] = np.array([air(p) for p, _ in rays])
    study_ = study()
    handle, triangles = s.open_study(study_), len(study_["tris"])
    out["peak"] = np.array([s.k.call("fea_stress", handle, *(20 * d)) for d in directions(40, 3)])
    s.k.call("fea_stress", handle, 3.0, -2.0, 5.0)
    out["paint"] = np.concatenate(s.paint(handle, (3.0, -2.0, 5.0), 4.0, 9.0, triangles))
    count, surface, cut = s.cut(handle, (0.6, 0.8, 0.0), 4.2, 9.0, 2 * (triangles + len(study_["tets"])))
    out["cut"] = np.concatenate([[count, surface], *cut])
    out["weakest"] = np.append(s.k.call("fea_weakest", handle), s.k.out(0, 4))
    s.k.call("fea_close", handle)
    for grip, (parts, part, hit, normal, eye, ground) in HOLDS.items():
        s.scene(*parts)
        s.open_hand(80, [-60, -60, 0])
        plan = s.plan(part, grip, eye, ground, hit, normal)
        touch, bones = s.pose(grip, plan["gap"], plan["curl"], 1.0, part if grip == PINCH else -1, plan)
        out[f"grip {grip}"] = np.concatenate([[touch], bones.ravel(), *[np.ravel(plan[key]) for key in ("turn", "side", "out", "offset", "gap", "curl", "end", "cost")]])
    hull = s.k.put("f32", np.array([[x, y, z] for x in (-10, 10) for y in (-8, 8) for z in (-6, 6)]))
    s.k.arg(0, 12.0, [0.0002, 0.00018, 0.00015], [0, 0, 6], 40.0)
    s.k.call("body_open", hull, 8)
    fall = []
    for i in range(90):
        s.k.arg(0, 12.0 if i > 30 else 0.0, 0.6, 0.22, i > 60, [10, 8, 6], [30, 10, 60])
        s.k.call("body_step", 1 / 60)
        fall.append(s.k.out(0, 10))
    out["fall"] = np.concatenate(fall)
    return out


@unittest.skipUnless(shutil.which("node"), "Node is not installed")
class WasmTest(unittest.TestCase):
    """The file of the page, run by Node."""

    @classmethod
    def setUpClass(cls):
        cls.kernel = cls.open()
        cls.addClassCleanup(cls.kernel.close)
        cls.s = Session(cls.kernel)

    @staticmethod
    def open():
        return Wasm()

    def test_a_ray_hits_what_the_formula_says(self):
        points, faces = hills()
        self.s.scene((points, faces))
        dice, hit = np.random.default_rng(4), 0
        rays = []
        for _ in range(400):
            origin = np.array([12, 12, 0]) + 50 * directions(1, dice.integers(1 << 30))[0]
            direction = dice.uniform([0, 0, -4], [24, 24, 4]) - origin
            rays.append((origin, direction / np.linalg.norm(direction)))
        for tree in (False, True):
            if tree:
                self.assertEqual(self.kernel.call("part_tree_next"), 0)
            for origin, direction in rays:
                t, triangle = ray_hits(points, faces, origin, direction)
                part, o = self.s.pick(origin, direction)
                self.assertEqual(part, 0 if triangle >= 0 else -1)
                if triangle >= 0:
                    hit += 1
                    self.assertAlmostEqual(o[0], t, delta=1e-9)
                    self.assertEqual(o[1], 3 * triangle)
                    np.testing.assert_allclose(o[2:5], origin + t * direction, atol=1e-9)
        self.assertGreater(hit, 400)

    def test_stress_for_200_forces(self):
        s = study()
        for packed in (False, True):
            handle, each = self.s.open_study(s, packed), self.kernel.call("reserve", len(s["tets"]) * 4)
            for d in directions(200, 5):
                exact = von_mises(s["q"], 37 * d)
                peak, element = self.kernel.call("fea_stress", handle, *(37 * d)), int(self.kernel.out(0, 1)[0])
                self.assertLess(abs(peak / exact.max() - 1), 5e-4)
                self.assertLess(abs(exact[element] / exact.max() - 1), 5e-4)
                self.kernel.call("fea_each", handle, each)
                # In 16 bits the square is off by up to 1/65534 of the largest, which shows most where there is hardly any stress.
                self.assertLess(abs(self.kernel.get("f32", each, len(exact)) - exact).max(), (5e-3 if packed else 1e-6) * exact.max())

    def test_nothing_is_weaker_than_the_weakest_direction(self):
        for seed in (6, 7, 8):
            s = study(seed)
            worst = self.kernel.call("fea_weakest", self.s.open_study(s))
            *direction, element = self.kernel.out(0, 4)
            top = max(np.linalg.eigvalsh(np.array([[a, d, e], [d, b, f], [e, f, c]]))[-1] for a, b, c, d, e, f in s["q"])
            self.assertLess(abs(worst / np.sqrt(top) - 1), 1e-6)
            self.assertLess(abs(von_mises(s["q"], direction)[int(element)] / worst - 1), 1e-6)
            self.assertGreaterEqual(worst * (1 + 1e-7), max(von_mises(s["q"], d).max() for d in directions(2000, seed)))

    def test_bent_and_cut_surface(self):
        s = study()
        handle, force = self.s.open_study(s), np.array([2.0, -6.0, 3.0])
        peak = self.kernel.call("fea_stress", handle, *force)
        places, normals, colors = self.s.paint(handle, force, 10.0, peak, len(s["tris"]))
        bent = s["nodes"] + 10 * np.einsum("nfa,f->na", s["disp"], force)
        np.testing.assert_allclose(places.reshape(-1, 3, 3), bent[s["tris"]], atol=1e-4)
        np.testing.assert_allclose(np.linalg.norm(normals.reshape(-1, 3), axis=1), 1, atol=1e-5)
        self.assertTrue(((colors >= 0) & (colors <= 1)).all())
        self.kernel.call("fea_stress", handle, 0.0, 0.0, 0.0)
        self.s.paint(handle, (0.0, 0.0, 0.0), 0.0, 1.0, len(s["tris"]))
        count, surface, (places, _, _) = self.s.cut(handle, (1.0, 0.0, 0.0), 2.5, 1.0, 2 * (len(s["tris"]) + len(s["tets"])))
        t = places.reshape(-1, 3, 3)
        area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1) / 2
        self.assertAlmostEqual(area[surface:].sum(), 36, places=3)  # a block of 6 mm, cut open at 2.5 mm
        self.assertAlmostEqual(area[:surface].sum(), 36 + 4 * 6 * 2.5, places=3)
        self.assertGreater(count, surface)

    def test_bones_keep_their_length(self):
        self.s.open_hand(60, [-60, -60, 0])
        worst = max(bone_drift(self.s.pose(grip, gap, curl)[1]) for grip in range(4) for gap in (0.0, 8.0, 21.0) for curl in np.linspace(0, 1, 11))
        self.assertLess(worst, 1e-3)
        self.assertLess(worst, 1e-5, "much better than asked for")

    def test_four_grips_hold_without_cutting_in(self):
        for grip, (parts, part, hit, normal, eye, ground) in HOLDS.items():
            with self.subTest(grip=grip):
                self.s.scene(*parts)
                self.s.open_hand(80, [-60, -60, 0])
                plan = self.s.plan(part, grip, eye, ground, hit, normal)
                self.assertIsNotNone(plan)
                touch, bones = self.s.pose(grip, plan["gap"], plan["curl"], 1.0, part if grip == PINCH else -1, plan)
                points = skin(plan, bones)
                deep = inside(points, parts)
                self.assertLess((deep > 1).mean(), 0.01)
                self.assertGreater(deep.max(), -1.5, "it touches")
                self.assertGreater(points[:, 2].min(), ground)
                self.assertLess(bone_drift(bones), 1e-5)
                if grip in (WRAP, PALM):
                    self.assertGreaterEqual(bin(touch).count("1"), 2)


@unittest.skipUnless((Path.home() / ".cargo/bin/cargo").exists() or shutil.which("cargo"), "needs cargo")
class NativeTest(WasmTest):
    """The same for the library, called from Python."""

    @staticmethod
    def open():
        made = subprocess.run(["bash", str(CRATE / "build.sh"), "--native"], capture_output=True, text=True, timeout=600)
        if made.returncode:
            raise AssertionError(made.stderr)
        return Native(made.stdout.strip())

    def test_agrees_with_the_page(self):
        wasm = Wasm()
        self.addCleanup(wasm.close)
        ours, theirs = everything(self.s), everything(Session(wasm))
        self.assertEqual(ours.keys(), theirs.keys())
        for name, a in ours.items():
            b = theirs[name]
            with self.subTest(name):
                self.assertEqual(a.shape, b.shape)
                self.assertTrue(np.isfinite(a).all())
                self.assertLess((abs(a - b) / np.maximum(1, abs(b))).max(), 1e-6)


# In browsers --------------------------------------------------------------------------------------------

BROWSER = r"""
const pw = require('playwright'), jobs = JSON.parse(require('fs').readFileSync(process.argv[2], 'utf8'));
(async () => {
  const out = {};
  for (const name of ['chromium', 'webkit']) {
    let browser;
    try { browser = await pw[name].launch(); } catch { out[name] = null; continue; }
    out[name] = {};
    for (const { key, url, js } of jobs) {
      const page = await browser.newPage(), errors = [];
      page.on('pageerror', e => errors.push(String(e)));
      await page.goto(url);
      try { out[name][key] = { value: await page.evaluate(js), errors }; } catch (e) { out[name][key] = { failed: String(e).slice(0, 800), errors }; }
      await page.close();
    }
    await browser.close();
  }
  console.log(JSON.stringify(out));
})();
"""


def flat(values, kind):
    return f"new {kind}({json.dumps(np.asarray(values).ravel().tolist())})"


class BrowserTest(unittest.TestCase):
    """Pages from file://, with the kernel inside as in an exported preview."""

    @classmethod
    def setUpClass(cls):
        if not (shutil.which("node") and shutil.which("npm")):
            raise unittest.SkipTest("Node is not installed")
        folder = tempfile.TemporaryDirectory(prefix="o3d_kernel_page_")
        cls.addClassCleanup(folder.cleanup)
        folder = Path(folder.name)
        inline = base64.b64encode(gzip.compress(hands.WASM.read_bytes(), 9)).decode()
        script = f'<script id="t3-kernel-wasm" type="application/octet-stream">{inline}</script><script>{(STUDIO / "kernel.js").read_text("utf-8")}</script>'
        blocked = "<meta http-equiv=\"Content-Security-Policy\" content=\"default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'\">"
        broken = '<script id="t3-kernel-wasm" type="application/octet-stream">AAAA</script>'
        urls = {}
        for name, lang, head, body in (("page", "en", "", script), ("blocked", "en", blocked, script), ("blocked_ja", "ja", blocked, script),
                                       ("broken", "en", "", broken + script.split("</script>", 1)[1])):  # fmt: skip
            (folder / f"{name}.html").write_text(f'<!doctype html><html lang="{lang}"><head><meta charset="utf-8">{head}</head><body><div id="stage"></div>{body}</body></html>', "utf-8")
            urls[name] = (folder / f"{name}.html").as_uri()
        cls.study = s = study(9)
        cls.points, cls.faces = hills()
        data = {"vertices": s["nodes"], "tets": s["tets"], "faces": s["tris"], "faceTet": s["owner"]}
        cls.loads = 25 * directions(20, 10)
        cls.rays = [(np.array([12, 12, 0]) + 40 * d, -d) for d in directions(40, 11)]
        work = f"""(async () => {{
          if (!await T3Kernel.ready) throw new Error(document.getElementById('kernel-error')?.textContent);
          const K = T3Kernel, loads = {json.dumps(cls.loads.tolist())}, out = {{}};
          const s = K.feaOpen({{ nodes: {flat(s["nodes"], "Float32Array")}, tets: {flat(s["tets"], "Uint32Array")}, q: {flat(s["q"], "Float32Array")},
            disp: {flat(s["disp"], "Float32Array")}, tris: {flat(s["tris"], "Uint32Array")}, owner: {flat(s["owner"], "Uint32Array")} }});
          out.peaks = loads.map(f => K.feaEval(s, f).peak);
          out.weakest = K.feaWeakest(s);
          const p = await K.feaLoad({json.dumps(stress.pack_mesh(data))}, {json.dumps(stress.pack_basis(s["q"], s["disp"]))});
          out.packed = loads.map(f => K.feaEval(p, f).peak);
          out.packedWeakest = K.feaWeakest(p);
          out.bent = [s, p].map(x => [...K.feaEval(x, loads[0], {{ bend: 5 }}).pos]);
          const cut = K.feaCutaway(p, [1, 0, 0], 2.5);
          out.cut = [cut.count, cut.surface, cut.pos.length, cut.col.length];
          s.close(); p.close();
          const pages = K.view('u8', 0, 1).buffer.byteLength;
          for (let i = 0; i < 30; i++) (await K.feaLoad({json.dumps(stress.pack_mesh(data))}, {json.dumps(stress.pack_basis(s["q"], s["disp"]))})).close();
          out.grown = K.view('u8', 0, 1).buffer.byteLength - pages;
          K.openScene([{{ v: {flat(cls.points, "Float32Array")}, f: {flat(cls.faces, "Uint32Array")} }}], 20);
          const mat = [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1], pick = () => {json.dumps([[a.tolist(), b.tolist()] for a, b in cls.rays])}.map(([o, d]) => {{ const h = K.bvhPick(o, d, mat, [1]); return h && [h.t, h.tri]; }});
          out.slow = pick(); out.left = K.bvhBuild(); out.fast = pick();
          out.snap = K.bvhSnap(0, [12, 12, 30]);
          out.air = K.room()(12, 12, 40);
          K.freeOpen({{ mass: 10, invI: [.001, .001, .001], com: [0, 0, 5], lift: 50, hull: new Float32Array([-5,-5,-5, 5,5,5, -5,5,-5, 5,-5,5]) }});
          out.fall = K.freeStep(1 / 60);
          out.alert = document.getElementById('kernel-error');
          return out; }})()"""
        told = """T3Kernel.ready.then(ok => { const e = document.getElementById('kernel-error');
          return { ok, text: e?.textContent, role: e?.getAttribute('role'), shown: e ? e.getBoundingClientRect().height > 10 : false }; })"""
        jobs = [{"key": "page", "url": urls["page"], "js": work}] + [{"key": k, "url": urls[k], "js": told} for k in ("blocked", "blocked_ja", "broken")]
        (folder / "jobs.json").write_text(json.dumps(jobs))
        (folder / "run.cjs").write_text(BROWSER)
        root = subprocess.run(["npm", "root", "-g"], capture_output=True, text=True, check=True).stdout.strip()
        ran = subprocess.run(["node", str(folder / "run.cjs"), str(folder / "jobs.json")], capture_output=True, text=True, timeout=180, env={**os.environ, "NODE_PATH": root})
        if ran.returncode:
            raise unittest.SkipTest(f"No Playwright: {ran.stderr[:200]}")
        cls.seen = {name: found for name, found in json.loads(ran.stdout).items() if found}
        if not cls.seen:
            raise unittest.SkipTest("Playwright has no browser")

    def each(self, key):
        for browser, found in self.seen.items():
            with self.subTest(browser=browser):
                self.assertNotIn("failed", found[key], found[key].get("failed"))
                self.assertEqual(found[key]["errors"], [])
                yield found[key]["value"]

    def test_strength(self):
        s = self.study
        exact = np.array([von_mises(s["q"], f).max() for f in self.loads])
        for o in self.each("page"):
            np.testing.assert_allclose(o["peaks"], exact, rtol=5e-4)
            np.testing.assert_allclose(o["packed"], exact, rtol=5e-4)
            self.assertLess(abs(o["packedWeakest"]["mpaPerN"] / o["weakest"]["mpaPerN"] - 1), 5e-4)
            self.assertGreater(abs(np.dot(o["packedWeakest"]["dir"], o["weakest"]["dir"])), 0.9999, "in the axes of the model, not of the packed frame")
            np.testing.assert_allclose(o["bent"][0], o["bent"][1], atol=2e-3)
            count, surface, *lengths = o["cut"]
            self.assertTrue(0 < surface < count and lengths == [count * 9] * 2)
            self.assertEqual(o["grown"], 0, "a closed study gives its memory back")
            self.assertIsNone(o["alert"])

    def test_picking_room_and_fall(self):
        want = [ray_hits(self.points, self.faces, *ray) for ray in self.rays]
        for o in self.each("page"):
            self.assertEqual(o["left"], 0)
            self.assertEqual(o["slow"], o["fast"])
            for (t, triangle), found in zip(want, o["fast"]):
                self.assertEqual(found is None, triangle < 0)
                if found:
                    self.assertEqual(found[1], 3 * triangle)
                    self.assertAlmostEqual(found[0], t, delta=1e-9)
            self.assertAlmostEqual(np.linalg.norm(np.subtract(o["snap"]["at"], [12, 12, 30])), o["snap"]["distance"])
            self.assertTrue(30 < o["air"] < 46)
            self.assertLess(o["fall"]["origin"][2], 50)

    def test_a_page_that_forbids_webassembly_says_so(self):
        for key, words in (("blocked", "security policy (CSP)"), ("blocked_ja", "安全設定（CSP）"), ("broken", "could not start")):
            for o in self.each(key):
                self.assertEqual((o["ok"], o["role"], o["shown"]), (False, "alert", True))
                self.assertIn(words, o["text"])


class StudioTest(hands.HoldCase):
    """Four grips on real pages, as they are drawn."""

    CASE = {"case": (studio.box((90, 60, 30), (0, 0, 15)), studio.part("case", bed=1))}
    MODELS = {
        "wrap": ({"tube_grip": (hands.rod(18, 150, (0, 0, 40), "y"), studio.part("tube_grip", bed=1)),
                  "case": (studio.box((30, 20, 24), (0, 60, 12)), studio.part("case", bed=1)),
                  "foot": (studio.box((30, 20, 24), (0, -60, 12)), studio.part("foot", bed=1))}, "tube_grip", [0, -10, 58], [0, 0, 1]),
        "press": ({**CASE, "start_button": (hands.rod(7, 6, (20, 0, 33)), studio.part("start_button", bed=1))}, "start_button", [20, 0, 36], [0, 0, 1]),
        "palm": ({"case": (studio.box((190, 130, 40), (0, 0, 20)), studio.part("case", bed=1))}, "case", [0, 0, 40], [0, 0, 1]),
        "pinch": (hands.LYING, None, None, None),
    }  # fmt: skip

    def test_the_page_chooses_and_draws_each_grip(self):
        page = self.page
        for grip, (parts, part, hit, normal) in self.MODELS.items():
            with self.subTest(grip):
                self.show(parts)
                page.js("new Promise(done => setTimeout(done, 1500))")  # a loose model comes to rest first
                if part:
                    page.js(f"""(() => {{
                      const part = DATA.parts.find(p => p.id === '{part}'), at = [0, 1, 2], normals = [];
                      for (let tri = 0; tri < part.f.length; tri += 3) {{
                        const near = Math.min(...at.map(k => V3.len(V3.sub([...part.v.subarray(part.f[tri + k] * 3, part.f[tri + k] * 3 + 3)], {hit}))));
                        normals.push([V3.dot(hitNormal({{ part, tri }}), {normal}) * 1000 - near, tri]);
                      }}
                      const want = {{ key: 'held', part, hit: {{ part, tri: normals.sort((a, b) => b[0] - a[0])[0][1], hitCad: {hit} }}, lift: 0, alpha: 1, ms: 200 }};
                      desiredHandTarget = () => want; }})()""")
                else:
                    page.js("(() => { mech.auto = true; DATA.driver.seconds = 1e9; })()")
                page.wait(hands.SETTLED)
                self.assertEqual(page.js("handState.plan.grip"), grip)
                frame = page.js(hands.FRAME)
                shared, low = self.overlaps(frame)
                self.assertGreater(low, 0)
                self.assertLess(sum(shared.values()), 60, shared)
                self.assertLess(bone_drift(np.reshape(frame["bones"], (BONES, 4, 3))), 1e-3)
                if grip in ("wrap", "palm"):
                    self.assertGreaterEqual(sum(page.js("handState.pose.touch")), 2)
            self.doCleanups()

    def test_a_page_without_the_kernel_leaves_the_hand_out(self):
        with hands.mock.patch.object(hands.t3_preview, "HTML_SHELL", re.sub(r'<script id="t3-kernel-wasm".*?</script>', "", hands.t3_preview.HTML_SHELL)), \
             hands.mock.patch.object(hands.t3_preview, "HAND_JS", tuple(name for name in hands.t3_preview.HAND_JS if name != "kernel.js")):  # fmt: skip
            self.show(hands.LYING)
            self.page("click", sel="#try-auto")
            self.page.wait("mech.t > 0")
            self.assertEqual(self.page.js("[handUp, handState.pose]"), [False, None])


if __name__ == "__main__":
    unittest.main(verbosity=2)
