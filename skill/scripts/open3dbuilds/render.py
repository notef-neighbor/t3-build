"""Photorealistic studio rendering (`t3build render`) with Bob / Blender Cycles & Sculta fallback.

Zero core dependency on Blender or Bob (`bpy` is never imported in T3 Build) and zero duplicate
material tables: all optical attributes come directly from `open3dbuilds.materials`. Reads only
the built Scene (`versions/vNNN/files/scene.npz` + `report.json`), so host execution is pure stdlib.
"""

from __future__ import annotations

import ast
import glob
import json
import math
import os
import platform
import re
import shutil
import struct
import subprocess
import tempfile
import time
import zipfile
from pathlib import Path

from . import materials as mat_db
from . import sculta_bridge

SHOTS = ("iso", "front", "rear", "closeup", "exploded", "lineup")
BACKENDS = ("auto", "bob", "blender", "sculta")
BACKGROUNDS = ("studio", "dark", "white")
ANGLES = {
    "iso": (34, 21, 65, 0.80), "front": (0, 7, 70, 0.80), "rear": (180, 9, 70, 0.80),
    "closeup": (26, 16, 85, 0.94), "exploded": (38, 24, 60, 0.82), "lineup": (0, 12, 72, 0.86),
}
STUDIO_LIGHTS = (
    ("Key", 48.0, 38.0, 4.2, 1.35, 2.0, 1.6, (1.00, 0.97, 0.93)),
    ("Rim", -132.0, 28.0, 4.0, 1.15, 1.6, 2.2, (0.88, 0.94, 1.00)),
    ("Fill", -58.0, 18.0, 4.5, 0.42, 2.4, 1.8, (0.94, 0.97, 1.00)),
    ("Top", 8.0, 74.0, 4.2, 0.65, 3.2, 0.8, (1.00, 1.00, 1.00)),
)
BG_COLORS = {"studio": "#c8ced8", "white": "#eff1f5", "dark": "#151922"}
SCULTA_VIEW_MAP = {"iso": "iso", "front": "front", "rear": "back", "closeup": "iso", "exploded": "iso", "lineup": "quad"}
SCULTA_LIMITATIONS = (
    "Sculta raster preview does not simulate physical refraction (IOR), volumetric absorption/tint "
    "(e.g. 8001 clear resin), clearcoat reflections, or procedural surface micro-grain (matte TPU 95A / SLS PA12).",
    "Transparent and frosted materials appear as shaded solid approximations rather than true refractive optics.",
)


# Discovery, OS-specific install advice & status ----------------------------------------------------------


def bob_install_recommendation(system: str | None = None) -> dict:
    sys_name = system or platform.system()
    if sys_name == "Windows":
        return {
            "os": "Windows",
            "command": "irm https://raw.githubusercontent.com/bndrwe/bob/main/tools/install.ps1 | iex",
            "url": "https://github.com/Bndrwe/bob",
            "note": "Install Bob (~1.5 MB single binary, zero dependencies) for fast path-traced studio renders (refraction, clearcoat, AgX).",
        }
    return {
        "os": "macOS" if sys_name == "Darwin" else sys_name,
        "command": "curl -fsSL https://raw.githubusercontent.com/bndrwe/bob/main/tools/install.sh | sh",
        "url": "https://github.com/Bndrwe/bob",
        "note": "Install Bob (~1.5 MB single binary, zero dependencies; Metal ray tracing on Apple Silicon) for fast path-traced studio renders.",
    }


def install_recommendation(system: str | None = None) -> dict:
    sys_name = system or platform.system()
    if sys_name == "Darwin":
        return {
            "os": "macOS",
            "command": "brew install --cask blender",
            "url": "https://www.blender.org/download/",
            "note": "Install Blender 4.x LTS for Cycles Metal GPU studio renders (physical refraction, volume absorption, PBR grain).",
        }
    if sys_name == "Windows":
        return {
            "os": "Windows",
            "command": "winget install BlenderFoundation.Blender",
            "url": "https://www.blender.org/download/",
            "note": "Install Blender 4.x LTS for Cycles OptiX/CUDA/CPU studio renders.",
        }
    return {
        "os": sys_name,
        "command": "sudo snap install blender --classic  # or: sudo apt-get install -y blender",
        "url": "https://www.blender.org/download/",
        "note": "Install Blender 4.x LTS for Cycles CUDA/HIP/CPU studio renders.",
    }


def find_bob() -> str | None:
    env_bin = os.environ.get("T3_BOB_BIN")
    if env_bin is not None:
        return env_bin if env_bin and Path(env_bin).is_file() else None
    found = shutil.which("bob")
    if found:
        return found
    sys_name = platform.system()
    if sys_name == "Windows":
        local = os.environ.get("LOCALAPPDATA", "")
        candidates = [
            str(Path.home() / ".local/bin/bob.exe"),
            *([] if not local else [str(Path(local) / "bob/bob.exe"), str(Path(local) / "Programs/bob/bob.exe")]),
        ]
    else:
        candidates = [
            str(Path.home() / ".local/bin/bob"),
            "/usr/local/bin/bob",
            "/opt/homebrew/bin/bob",
            "/usr/bin/bob",
        ]
    return next((c for c in candidates if Path(c).is_file() and os.access(c, os.X_OK)), None)


def bob_version(binary: str | None = None) -> str | None:
    binary = binary or find_bob()
    if not binary:
        return None
    try:
        proc = subprocess.run([binary, "--version"], capture_output=True, text=True, timeout=15, check=False)
        match = re.search(r"bob[^\s]*\s+(\d+\.\d+(?:\.\d+)?)", proc.stdout)
        return match.group(1) if match else None
    except Exception:
        return None


def find_blender() -> str | None:
    env_bin = os.environ.get("T3_BLENDER_BIN")
    if env_bin is not None:
        return env_bin if env_bin and Path(env_bin).is_file() else None
    found = shutil.which("blender")
    if found:
        return found
    sys_name = platform.system()
    if sys_name == "Darwin":
        candidates = [
            "/Applications/Blender.app/Contents/MacOS/Blender",
            str(Path.home() / "Applications/Blender.app/Contents/MacOS/Blender"),
            "/opt/homebrew/bin/blender",
            "/usr/local/bin/blender",
        ]
    elif sys_name == "Windows":
        candidates = sorted(glob.glob(r"C:\Program Files\Blender Foundation\Blender*\blender.exe"), reverse=True)
    else:
        candidates = ["/usr/bin/blender", "/usr/local/bin/blender", "/snap/bin/blender"]
    return next((c for c in candidates if Path(c).is_file() and os.access(c, os.X_OK)), None)


def blender_version(binary: str | None = None) -> str | None:
    binary = binary or find_blender()
    if not binary:
        return None
    try:
        proc = subprocess.run([binary, "--version"], capture_output=True, text=True, timeout=15, check=False)
        match = re.search(r"Blender\s+(\d+\.\d+(?:\.\d+)?)", proc.stdout)
        return match.group(1) if match else None
    except Exception:
        return None


def status() -> dict:
    bob_bin, b_bin, s_bin = find_bob(), find_blender(), sculta_bridge.find_sculta()
    primary = "bob" if bob_bin else ("blender" if b_bin else ("sculta" if s_bin else None))
    rec = None if (bob_bin or b_bin) else bob_install_recommendation()
    return {
        "ok": bool(bob_bin or b_bin or s_bin),
        "primaryBackend": primary,
        "bob": {"available": bool(bob_bin), "binary": bob_bin, "version": bob_version(bob_bin) if bob_bin else None},
        "blender": {"available": bool(b_bin), "binary": b_bin, "version": blender_version(b_bin) if b_bin else None},
        "sculta": {"available": bool(s_bin), "binary": s_bin},
        **({"installRecommendation": rec, "blenderRecommendation": install_recommendation()} if rec else {}),
    }


# Embedded Blender 4.x Cycles stage (runs strictly inside Blender's bundled Python) -----------------------

_CYCLES_STAGE = r'''
import json, math, sys
from pathlib import Path
import numpy as np, bpy
from mathutils import Vector

job = json.loads(Path(sys.argv[sys.argv.index("--") + 1]).read_text(encoding="utf-8"))

def lin(c): return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4
def rgba_of(hx):
    h = (hx or "#8892a0").lstrip("#")
    return (*(lin(int(h[i:i+2], 16) / 255.0) for i in (0, 2, 4)), 1.0)
def luma(c): return 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "CYCLES"
scene.cycles.samples, scene.cycles.use_adaptive_sampling, scene.cycles.adaptive_threshold = job["samples"], True, 0.025
scene.cycles.use_denoising, scene.cycles.denoising_input_passes = True, "RGB_ALBEDO_NORMAL"
scene.cycles.max_bounces, scene.cycles.diffuse_bounces, scene.cycles.glossy_bounces = 8, 3, 4
scene.cycles.transmission_bounces, scene.cycles.transparent_max_bounces, scene.cycles.volume_bounces = 8, 8, 1
scene.cycles.caustics_reflective = scene.cycles.caustics_refractive = False
scene.cycles.sample_clamp_indirect = 8.0

prefs = bpy.context.preferences.addons["cycles"].preferences
btype, device = "CPU", "CPU"
for cand in (["METAL"] if sys.platform == "darwin" else ["OPTIX", "CUDA", "HIP", "ONEAPI"]):
    try:
        prefs.compute_device_type = cand
        prefs.get_devices()
        gpus = [d for d in prefs.devices if d.type == cand]
        if gpus:
            for d in prefs.devices: d.use = (d.type == cand)
            scene.cycles.device, btype, device = "GPU", cand, gpus[0].name
            break
    except Exception:
        continue
if btype == "CPU": scene.cycles.device = "CPU"

scene.render.resolution_x, scene.render.resolution_y, scene.render.resolution_percentage = job["width"], job["height"], 100
scene.render.film_transparent = bool(job["transparent"])
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_mode = "RGBA" if job["transparent"] else "RGB"
try:
    scene.view_settings.view_transform = "AgX"
    try: scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception: pass
except Exception: pass
scene.view_settings.exposure = 0.0

GRAIN = {"matte_grain": (2800.0, 6.0, 0.09, 0.00025), "sintered": (4200.0, 8.0, 0.11, 0.00018),
         "frosted": (2200.0, 5.0, 0.045, 0.00015), "anodized": (6500.0, 4.0, 0.025, 0.00007),
         "brushed": (4800.0, 4.0, 0.035, 0.00009)}

def make_mat(spec):
    mat = bpy.data.materials.new(name=spec["mat_key"]); mat.use_nodes = True
    nt = mat.node_tree; nt.nodes.clear()
    out, bsdf = nt.nodes.new("ShaderNodeOutputMaterial"), nt.nodes.new("ShaderNodeBsdfPrincipled")
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    c, trans, fin = rgba_of(spec["color"]), float(spec["transmission"]), spec["finish"]
    if spec.get("material_canonical") == "GLASS" and luma(c) < 0.06:
        bsdf.inputs["Base Color"].default_value = (c[0] * 0.4, c[1] * 0.4, c[2] * 0.4, 1.0)
        bsdf.inputs["Roughness"].default_value, bsdf.inputs["Transmission Weight"].default_value = 0.02, 0.08
        bsdf.inputs["IOR"].default_value, bsdf.inputs["Coat Weight"].default_value, bsdf.inputs["Coat Roughness"].default_value = 1.52, 1.0, 0.01
        return mat
    bsdf.inputs["Base Color"].default_value = ((0.55 + 0.45 * c[0], 0.55 + 0.45 * c[1], 0.55 + 0.45 * c[2], 1.0)
                                               if spec.get("explicit_color") else (0.985, 0.992, 1.0, 1.0)) if trans > 0.5 else c
    bsdf.inputs["Metallic"].default_value, bsdf.inputs["Roughness"].default_value = float(spec["metallic"]), float(spec["roughness"])
    bsdf.inputs["Transmission Weight"].default_value = trans
    if spec.get("ior") is not None: bsdf.inputs["IOR"].default_value = float(spec["ior"])
    if float(spec["clearcoat"]) > 0.0:
        bsdf.inputs["Coat Weight"].default_value = float(spec["clearcoat"])
        bsdf.inputs["Coat Roughness"].default_value, bsdf.inputs["Coat IOR"].default_value = (0.02 if fin == "glossy" else 0.16), 1.52
    if fin == "sintered": bsdf.inputs["Subsurface Weight"].default_value, bsdf.inputs["Subsurface Scale"].default_value = 0.06, 0.0015
    elif fin == "matte_grain": bsdf.inputs["Specular IOR Level"].default_value = 0.36
    if spec.get("absorption") and trans > 0.1:
        vol = nt.nodes.new("ShaderNodeVolumeAbsorption")
        ar, ag, ab, dens = spec["absorption"]
        if spec.get("explicit_color"):
            ar, ag, ab = (0.4 * a + 0.6 * min(1.0, ch * 0.7 + 0.3) for a, ch in zip((ar, ag, ab), c[:3]))
        vol.inputs["Color"].default_value, vol.inputs["Density"].default_value = (ar, ag, ab, 1.0), float(dens)
        nt.links.new(vol.outputs["Volume"], out.inputs["Volume"])
    if fin in GRAIN:
        sc, dt, st, di = GRAIN[fin]
        tex, noi, bmp = nt.nodes.new("ShaderNodeTexCoord"), nt.nodes.new("ShaderNodeTexNoise"), nt.nodes.new("ShaderNodeBump")
        noi.inputs["Scale"].default_value, noi.inputs["Detail"].default_value, noi.inputs["Roughness"].default_value = sc, dt, 0.65
        bmp.inputs["Strength"].default_value, bmp.inputs["Distance"].default_value = st, di
        nt.links.new(tex.outputs["Object"], noi.inputs["Vector"]); nt.links.new(noi.outputs["Fac"], bmp.inputs["Height"])
        nt.links.new(bmp.outputs["Normal"], bsdf.inputs["Normal"])
    return mat

with np.load(job["scene_npz"]) as data:
    names = set(data.files)
    own = {k[:-6]: (np.asarray(data[k[:-6] + ".vertices"], np.float64), np.asarray(data[k], np.int32)) for k in data.files if k.endswith(".faces")}
    shared = {k[:-5]: str(data[k]) for k in data.files if k.endswith(".rest")}
    raw = {}
    for pid in (*own, *shared):
        v, f = own[shared.get(pid, pid)]
        if pid + ".place" in names:
            m = np.asarray(data[pid + ".place"], np.float64); v = v @ m[:3, :3].T + m[:3, 3]
        raw[pid] = (v * 0.001, f)

parts, shot = job["parts"], job["shot"]
all_pts = np.vstack([raw[p["id"]][0] for p in parts if p["id"] in raw])
lo0, hi0 = all_pts.min(axis=0), all_pts.max(axis=0)
span0, ctr0 = hi0 - lo0, (lo0 + hi0) / 2.0
has_exp = any(any(abs(x) > 1e-6 for x in p.get("explode", [0, 0, 0])) for p in parts)
exp_map = {}
if shot == "exploded":
    for p in parts:
        if has_exp: exp_map[p["id"]] = np.array(p.get("explode", [0, 0, 0]), np.float64) * 0.001
        else:
            v = raw[p["id"]][0]; d = (v.min(axis=0) + v.max(axis=0)) / 2.0 - ctr0; n = np.linalg.norm(d)
            exp_map[p["id"]] = (d / n * max(np.linalg.norm(span0) * 0.16, 0.015)) if n > 1e-5 else np.zeros(3)

variants = job.get("variants") or []
if shot == "lineup":
    sp = max(span0[0], span0[1]) * (1.32 if variants else 1.36)
    instances = ([{"tag": f"v{i}", "shift": np.array([(-0.5 * (len(variants) - 1) + i) * sp, 0, 0]), "rot_z": 0.0, "ov": v}
                  for i, v in enumerate(variants)] if variants else
                 [{"tag": f"a{i}", "shift": np.array([(i - 1) * sp, 0, 0]), "rot_z": math.radians(deg), "ov": {}}
                  for i, deg in enumerate((0.0, -35.0, 180.0))])
else:
    instances = [{"tag": "m", "shift": np.zeros(3), "rot_z": 0.0, "ov": {}}]

mats, framed_pts, placed_pts = {}, [], []
for inst in instances:
    cz, sz = math.cos(inst["rot_z"]), math.sin(inst["rot_z"])
    rm = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    for p in parts:
        pid = p["id"]
        if pid not in raw: continue
        spec = {**p, **inst["ov"].get(pid, {})}
        mk = json.dumps({k: spec.get(k) for k in ("color", "ior", "roughness", "metallic", "transmission", "clearcoat", "absorption", "finish", "explicit_color", "material_canonical")}, sort_keys=True)
        if mk not in mats: spec["mat_key"] = f"M{len(mats)}"; mats[mk] = make_mat(spec)
        v, f = raw[pid]
        sv = (v - ctr0) @ rm.T + ctr0 + exp_map.get(pid, np.zeros(3)) + inst["shift"]
        me = bpy.data.meshes.new(f"{inst['tag']}_{pid}"); me.from_pydata(sv.tolist(), [], f.tolist())
        me.polygons.foreach_set("use_smooth", [True] * len(me.polygons)); me.update()
        ob = bpy.data.objects.new(me.name, me); bpy.context.collection.objects.link(ob); ob.data.materials.append(mats[mk])
        mod = ob.modifiers.new("EdgeSplit", "EDGE_SPLIT"); mod.use_edge_angle, mod.split_angle = True, math.radians(32.0)
        placed_pts.append(sv)
        if job.get("focus"):
            if pid == job["focus"]: framed_pts.append(sv)
        elif p.get("frame", True):
            framed_pts.append(sv)

all_p = np.vstack(placed_pts); frm = np.vstack(framed_pts) if framed_pts else all_p
z_floor, lo, hi = float(all_p[:, 2].min()), frm.min(axis=0), frm.max(axis=0)
center, half = (lo + hi) / 2.0, (hi - lo) / 2.0
radius = max(float(np.linalg.norm(half)), 0.01)

az_d, el_d, lens, fill = job["angles"][shot]
az, el = math.radians(az_d), math.radians(el_d)
eye = np.array([math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el)])
right = np.array([math.cos(az), math.sin(az), 0.0]); up = np.cross(eye, right)
tan_x = 18.0 / lens; tan_y = tan_x / (job["width"] / job["height"])
corners = np.array([[sx * half[0], sy * half[1], sz * half[2]] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
if shot == "closeup" and not job.get("focus"): corners = corners * 0.65
dist = float(max((np.abs(corners @ right) / (tan_x * fill) + corners @ eye).max(),
                 (np.abs(corners @ up) / (tan_y * fill) + corners @ eye).max(), radius * 1.4))

cd = bpy.data.cameras.new("Cam"); cd.lens, cd.sensor_width = lens, 36.0
cd.clip_start, cd.clip_end = max(radius * 0.005, 0.001), max(radius * 80.0, 20.0)
co = bpy.data.objects.new("Cam", cd); bpy.context.collection.objects.link(co)
co.location = tuple(center + eye * dist)
co.rotation_euler = (Vector(center) - Vector(co.location)).to_track_quat("-Z", "Y").to_euler()
scene.camera = co

bg_mode = job["background"]
world = bpy.data.worlds.new("W"); scene.world = world; world.use_nodes = True
bg = world.node_tree.nodes["Background"]
bg.inputs["Color"].default_value = rgba_of("#cbd5e1" if bg_mode != "dark" else "#1a202c")
bg.inputs["Strength"].default_value = 0.18 if bg_mode != "dark" else 0.14

if not job["transparent"]:
    w, df, db, hw, rc = radius * 16, radius * 7, radius * 5, radius * 9, radius * 2.2
    pts = [(-df, 0.0), (db - rc, 0.0)] + [(db - rc + rc * math.cos(-math.pi / 2 + math.pi / 2 * i / 20),
                                           rc + rc * math.sin(-math.pi / 2 + math.pi / 2 * i / 20)) for i in range(1, 21)] + [(db, hw)]
    cv = [(s * w / 2, y, z) for y, z in pts for s in (-1, 1)]
    cf = [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(pts) - 1)]
    cm = bpy.data.meshes.new("Cyclo"); cm.from_pydata(cv, [], cf); cm.polygons.foreach_set("use_smooth", [True] * len(cf)); cm.update()
    cob = bpy.data.objects.new("Cyclo", cm); bpy.context.collection.objects.link(cob)
    cob.location, cob.rotation_euler = (center[0], center[1], z_floor - 0.00015), (0.0, 0.0, az)
    cmat = bpy.data.materials.new("CycloMat"); cmat.use_nodes = True
    cbs = cmat.node_tree.nodes["Principled BSDF"]
    cbs.inputs["Base Color"].default_value = rgba_of(job["bg_colors"][bg_mode])
    cbs.inputs["Roughness"].default_value, cbs.inputs["Specular IOR Level"].default_value = (0.88 if bg_mode != "dark" else 0.72), 0.12
    cob.data.materials.append(cmat)

for name, daz, delv, mult, irr, sx, sy, col in job["lights"]:
    a, e, d = az + math.radians(daz), math.radians(delv), radius * mult
    ld = bpy.data.lights.new(name, "AREA"); ld.shape, ld.size, ld.size_y = "RECTANGLE", radius * sx, radius * sy
    ld.energy, ld.color = irr * 4.0 * math.pi * d * d, col
    lo_b = bpy.data.objects.new(name, ld); bpy.context.collection.objects.link(lo_b)
    lo_b.location = tuple(center + np.array([math.sin(a) * math.cos(e), -math.cos(a) * math.cos(e), math.sin(e)]) * d)
    lo_b.rotation_euler = (Vector(center) - Vector(lo_b.location)).to_track_quat("-Z", "Y").to_euler()

scene.render.filepath = job["out"]
bpy.ops.render.render(write_still=True)
Path(job["meta_out"]).write_text(json.dumps({
    "blenderVersion": ".".join(map(str, bpy.app.version)), "cyclesBackend": btype, "device": device,
    "partsRendered": len(parts) * len(instances),
}), encoding="utf-8")
'''


# Scene predicates, stdlib scene.npz reader, optical resolution & Sculta fallback -------------------------


def _part_meta(report: dict) -> dict[str, dict]:
    return (report.get("robot") or report).get("partMeta") or {}


def _is_keepout(part: dict) -> bool:
    try:
        from .scene import is_keepout
        return is_keepout(part)
    except ImportError:
        return bool(part.get("keepout"))


def _is_locked_ref(part: dict) -> bool:
    try:
        from .scene import is_locked_ref
        return is_locked_ref(part)
    except ImportError:
        return bool(part.get("locked"))


def _read_npy(raw: bytes):
    major = raw[6]
    off0 = 10 if major == 1 else 12
    hlen = struct.unpack_from("<H" if major == 1 else "<I", raw, 8)[0]
    hdr = ast.literal_eval(raw[off0 : off0 + hlen].decode("latin1"))
    descr, shape, buf = hdr["descr"], hdr["shape"], memoryview(raw)[off0 + hlen :]
    if descr.startswith("<U"):
        return buf.tobytes().decode("utf-32-le").rstrip("\x00")
    fmt = {"<f4": "f", "<f8": "d", "<u4": "I", "<i4": "i"}[descr]
    return struct.unpack(f"<{math.prod(shape)}{fmt}", buf), shape


def _read_npz_stdlib(npz_path: Path) -> dict[str, tuple[list[tuple[float, float, float]], list[tuple[int, int, int]]]]:
    """Pure-stdlib reader for scene.npz (zero numpy/trimesh dependency on host)."""
    with zipfile.ZipFile(npz_path) as zf:
        names = set(zf.namelist())
        own, shared = {}, {}
        for name in names:
            if name.endswith(".faces.npy"):
                pid = name[: -len(".faces.npy")]
                v_flat, _ = _read_npy(zf.read(f"{pid}.vertices.npy"))
                f_flat, _ = _read_npy(zf.read(name))
                own[pid] = ([v_flat[i : i + 3] for i in range(0, len(v_flat), 3)],
                            [f_flat[i : i + 3] for i in range(0, len(f_flat), 3)])
            elif name.endswith(".rest.npy"):
                shared[name[: -len(".rest.npy")]] = _read_npy(zf.read(name))
        out = {}
        for pid in (*own, *shared):
            verts, faces = own[shared.get(pid, pid)]
            place_key = f"{pid}.place.npy"
            if place_key in names:
                m, _ = _read_npy(zf.read(place_key))
                verts = [(m[0] * x + m[1] * y + m[2] * z + m[3],
                          m[4] * x + m[5] * y + m[6] * z + m[7],
                          m[8] * x + m[9] * y + m[10] * z + m[11]) for x, y, z in verts]
            out[pid] = (verts, faces)
        return out


def _parse_material_overrides(entries: list[str] | None):
    single, multi = {}, {}
    for item in entries or ():
        pid, sep, rhs = item.partition("=")
        if not sep or not pid.strip() or not rhs.strip():
            raise ValueError(f"Use PART=MATERIAL[:#RRGGBB], not {item!r}")
        opts = []
        for token in rhs.split(","):
            m_name, _, hx = token.strip().partition(":")
            hx = hx.strip() or None
            if hx and not re.fullmatch(r"#[\da-fA-F]{6}", hx):
                raise ValueError(f"Invalid hex color {hx!r} in {item!r}")
            opts.append((m_name.strip(), hx))
        if len(opts) > 1:
            multi[pid.strip()] = opts
        else:
            single[pid.strip()] = opts[0]
    if not multi:
        return single, []
    count = max(len(v) for v in multi.values())
    return single, [{**single, **{p: o[min(i, len(o) - 1)] for p, o in multi.items()}} for i in range(count)]


def _resolve_optical(part: dict, override: tuple[str, str | None] | None = None) -> dict:
    mat_name = override[0] if override else (part.get("material") or "")
    mat = mat_db.find(mat_name) if mat_name else None
    if override and mat is None:
        raise ValueError(f"Unknown material {mat_name!r} in --material. Known materials: {', '.join(mat_db.TABLE)}")
    base = mat or mat_db.TABLE["PLA"]
    explicit_color = bool(override and override[1])
    color = (override[1] if explicit_color else part.get("color")) or "#8892a0"
    pm, pr = part.get("metallic"), part.get("roughness")
    default_part = (pm is None or abs(pm - 0.06) < 1e-6) and (pr is None or abs(pr - 0.44) < 1e-6)
    default_ref = _is_locked_ref(part) and (pm is None or abs(pm - 0.08) < 1e-6) and (pr is None or abs(pr - 0.48) < 1e-6)
    use_mat = bool(override) or default_part or (default_ref and mat is not None)
    return {
        "id": part["id"], "process": part.get("process", "print"), "explode": part.get("explode", [0, 0, 0]),
        "frame": part.get("process", "print") != "reference" or _is_locked_ref(part),
        "color": color, "explicit_color": explicit_color, "material": mat_name,
        "material_canonical": mat.name if mat else None, "material_assumed": mat is None,
        "ior": base.ior, "roughness": base.roughness if use_mat else float(pr),
        "metallic": base.metallic if use_mat else float(pm),
        "transmission": base.transmission, "clearcoat": base.clearcoat,
        "absorption": list(base.absorption) if base.absorption else None, "finish": base.finish,
    }


def _atomic_write(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    staged = dst.with_name(f".{dst.name}.{os.getpid()}.tmp")
    try:
        shutil.copyfile(src, staged)
        os.replace(staged, dst)
    finally:
        staged.unlink(missing_ok=True)


# Bob path-tracer backend (1.4 MB single binary, pure-stdlib host, smooth OBJ + shared optical table) ----


def _v_sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def _v_add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def _v_scale(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def _v_dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def _v_cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def _v_norm(a): return math.sqrt(_v_dot(a, a))


def _write_smooth_obj(path: Path, verts: list[tuple[float, float, float]], faces: list[tuple[int, int, int]],
                      crease_deg: float = 32.0) -> None:
    """Write a Wavefront OBJ with crease-angle split smooth normals (pure Python stdlib)."""
    cos_thr = math.cos(math.radians(crease_deg))
    fn: list[tuple[float, float, float]] = []
    adj: list[list[int]] = [[] for _ in range(len(verts))]
    for fi, (a, b, c) in enumerate(faces):
        n = _v_cross(_v_sub(verts[b], verts[a]), _v_sub(verts[c], verts[a]))
        ln = _v_norm(n)
        fn.append(_v_scale(n, 1.0 / ln) if ln > 1e-12 else (0.0, 0.0, 1.0))
        adj[a].append(fi); adj[b].append(fi); adj[c].append(fi)
    out_v = [f"v {x:.6f} {y:.6f} {z:.6f}" for x, y, z in verts]
    out_vn: list[str] = []
    out_f: list[str] = []
    vn_idx = 0
    for fi, (a, b, c) in enumerate(faces):
        n0 = fn[fi]
        tri_vn = []
        for vi in (a, b, c):
            ax = ay = az = 0.0
            for nfi in adj[vi]:
                nf = fn[nfi]
                if n0[0] * nf[0] + n0[1] * nf[1] + n0[2] * nf[2] >= cos_thr:
                    ax += nf[0]; ay += nf[1]; az += nf[2]
            ln = math.sqrt(ax * ax + ay * ay + az * az)
            nv = (ax / ln, ay / ln, az / ln) if ln > 1e-12 else n0
            vn_idx += 1
            out_vn.append(f"vn {nv[0]:.5f} {nv[1]:.5f} {nv[2]:.5f}")
            tri_vn.append(vn_idx)
        out_f.append(f"f {a + 1}//{tri_vn[0]} {b + 1}//{tri_vn[1]} {c + 1}//{tri_vn[2]}")
    path.write_text("\n".join(out_v + out_vn + out_f) + "\n", encoding="utf-8")


def _write_cyclorama_obj(path: Path, center: tuple[float, float, float], z_floor: float, radius: float, az: float) -> None:
    """Write the same 20-segment curved studio cyclorama used by Blender Cycles."""
    w, df, db, hw, rc = radius * 16, radius * 7, radius * 5, radius * 9, radius * 2.2
    pts = [(-df, 0.0), (db - rc, 0.0)] + [
        (db - rc + rc * math.cos(-math.pi / 2 + math.pi / 2 * i / 20),
         rc + rc * math.sin(-math.pi / 2 + math.pi / 2 * i / 20))
        for i in range(1, 21)
    ] + [(db, hw)]
    cz, sz = math.cos(az), math.sin(az)
    cx, cy, z0 = center[0], center[1], z_floor - 0.00015
    verts = []
    for y, z in pts:
        for s in (-1.0, 1.0):
            lx = s * w * 0.5
            verts.append((cx + lx * cz - y * sz, cy + lx * sz + y * cz, z0 + z))
    faces = []
    for i in range(len(pts) - 1):
        a, b, c, d = 2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2
        faces.append((a, b, c))
        faces.append((a, c, d))
    _write_smooth_obj(path, verts, faces, crease_deg=85.0)


def _bob_mat_expr(tag: str, spec: dict) -> str:
    """Map T3 Build's single optical spec (from materials.py) to a Bob Principled BSDF expression."""
    hx = (spec.get("color") or "#8892a0").lstrip("#")
    r_c, g_c, b_c = (int(hx[i : i + 2], 16) / 255.0 for i in (0, 2, 4))
    luma = 0.2126 * r_c + 0.7152 * g_c + 0.0722 * b_c
    trans = float(spec["transmission"])
    rough = float(spec["roughness"])
    metal = float(spec["metallic"])
    coat = float(spec["clearcoat"])
    ior = spec.get("ior")
    fin = spec["finish"]
    if spec.get("material_canonical") == "GLASS" and luma < 0.12:
        return (f'mat("{tag}", color=({r_c * 0.4:.3f},{g_c * 0.4:.3f},{b_c * 0.4:.3f}), '
                f'metallic=0, roughness=0.02, transmission=0.08, ior=1.52, clearcoat=1.0, wear=0)')
    args = [f'"{tag}"']
    if trans > 0.5:
        if spec.get("absorption"):
            ar, ag, ab, dens = spec["absorption"]
            if spec.get("explicit_color"):
                ar, ag, ab = (0.4 * a + 0.6 * min(1.0, ch * 0.7 + 0.3) for a, ch in zip((ar, ag, ab), (r_c, g_c, b_c)))
            args.append(f"color=({ar:.3f},{ag:.3f},{ab:.3f})")
            args.append(f"depth={max(0.005, 1.0 / max(float(dens), 1e-3)):.4f}")
        else:
            args.append(f'color="#{hx}"')
    else:
        args.append(f'color="#{hx}"')
    args.extend([f"metallic={metal:.3f}", f"roughness={rough:.3f}"])
    if trans > 0.0:
        args.append(f"transmission={trans:.3f}")
    if ior is not None:
        args.append(f"ior={float(ior):.3f}")
    if coat > 0.0:
        args.append(f"clearcoat={coat:.3f}")
    if fin == "matte_grain":
        args.append("rough_var=0.18")
    elif fin == "sintered":
        args.extend(["rough_var=0.22", "subsurface=0.06"])
    elif fin in ("anodized", "brushed"):
        args.append("aniso=0.35")
    args.append("wear=0")
    return f"mat({', '.join(args)})"


def _bob_render(
    bob_bin: str,
    scene_npz: Path,
    version_name: str,
    parts_resolved: list[dict],
    variants_resolved: list[dict[str, dict]],
    out_path: Path,
    *,
    shot: str,
    width: int,
    height: int,
    samples: int,
    focus: str | None,
    background: str,
    transparent: bool,
    t0: float,
) -> dict:
    raw_mm = _read_npz_stdlib(scene_npz)
    raw = {pid: ([_v_scale(v, 0.001) for v in verts], faces) for pid, (verts, faces) in raw_mm.items()}
    present = [p for p in parts_resolved if p["id"] in raw]
    if not present:
        raise ValueError("No renderable meshes found in scene.npz")

    all_v0 = [v for p in present for v in raw[p["id"]][0]]
    lo0 = tuple(min(v[i] for v in all_v0) for i in range(3))
    hi0 = tuple(max(v[i] for v in all_v0) for i in range(3))
    span0 = _v_sub(hi0, lo0)
    ctr0 = _v_scale(_v_add(lo0, hi0), 0.5)

    has_exp = any(any(abs(x) > 1e-6 for x in p.get("explode", [0, 0, 0])) for p in present)
    exp_map: dict[str, tuple[float, float, float]] = {}
    if shot == "exploded":
        for p in present:
            if has_exp:
                exp_map[p["id"]] = _v_scale(tuple(float(x) for x in p.get("explode", [0, 0, 0])), 0.001)
            else:
                vs = raw[p["id"]][0]
                plo = tuple(min(v[i] for v in vs) for i in range(3))
                phi = tuple(max(v[i] for v in vs) for i in range(3))
                dv = _v_sub(_v_scale(_v_add(plo, phi), 0.5), ctr0)
                n = _v_norm(dv)
                exp_map[p["id"]] = _v_scale(dv, max(_v_norm(span0) * 0.16, 0.015) / n) if n > 1e-5 else (0.0, 0.0, 0.0)

    if shot == "lineup":
        sp = max(span0[0], span0[1]) * (1.32 if variants_resolved else 1.36)
        instances = (
            [{"tag": f"v{i}", "shift": ((-0.5 * (len(variants_resolved) - 1) + i) * sp, 0.0, 0.0), "rot_z": 0.0, "ov": v}
             for i, v in enumerate(variants_resolved)]
            if variants_resolved
            else [{"tag": f"a{i}", "shift": ((i - 1) * sp, 0.0, 0.0), "rot_z": math.radians(deg), "ov": {}}
                  for i, deg in enumerate((0.0, -35.0, 180.0))]
        )
    else:
        instances = [{"tag": "m", "shift": (0.0, 0.0, 0.0), "rot_z": 0.0, "ov": {}}]

    placed_items: list[tuple[str, dict, list[tuple[float, float, float]], list[tuple[int, int, int]]]] = []
    placed_pts: list[tuple[float, float, float]] = []
    framed_pts: list[tuple[float, float, float]] = []
    for inst in instances:
        cz, sz = math.cos(inst["rot_z"]), math.sin(inst["rot_z"])
        sh = inst["shift"]
        for p in present:
            pid = p["id"]
            spec = {**p, **inst["ov"].get(pid, {})}
            verts, faces = raw[pid]
            ex = exp_map.get(pid, (0.0, 0.0, 0.0))
            sv = []
            for x, y, z in verts:
                dx, dy, dz = x - ctr0[0], y - ctr0[1], z - ctr0[2]
                rx, ry = dx * cz - dy * sz, dx * sz + dy * cz
                sv.append((rx + ctr0[0] + ex[0] + sh[0], ry + ctr0[1] + ex[1] + sh[1], dz + ctr0[2] + ex[2] + sh[2]))
            tag = f"{inst['tag']}_{pid}"
            placed_items.append((tag, spec, sv, faces))
            placed_pts.extend(sv)
            if focus:
                if pid == focus:
                    framed_pts.extend(sv)
            elif p.get("frame", True):
                framed_pts.extend(sv)

    frm = framed_pts or placed_pts
    z_floor = min(v[2] for v in placed_pts)
    lo = tuple(min(v[i] for v in frm) for i in range(3))
    hi = tuple(max(v[i] for v in frm) for i in range(3))
    center = _v_scale(_v_add(lo, hi), 0.5)
    half = _v_scale(_v_sub(hi, lo), 0.5)
    radius = max(_v_norm(half), 0.01)

    az_d, el_d, lens, fill = ANGLES[shot]
    az, el = math.radians(az_d), math.radians(el_d)
    eye = (math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el))
    right = (math.cos(az), math.sin(az), 0.0)
    up = _v_cross(eye, right)
    tan_x = 18.0 / lens
    tan_y = tan_x / (width / height)
    corners = [(sx * half[0], sy * half[1], sz * half[2]) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    if shot == "closeup" and not focus:
        corners = [_v_scale(c, 0.65) for c in corners]
    dist = max(
        max(abs(_v_dot(c, right)) / (tan_x * fill) + _v_dot(c, eye) for c in corners),
        max(abs(_v_dot(c, up)) / (tan_y * fill) + _v_dot(c, eye) for c in corners),
        radius * 1.4,
    )
    cam_pos = _v_add(center, _v_scale(eye, dist))
    vfov = 2.0 * math.degrees(math.atan(tan_y))

    with tempfile.TemporaryDirectory(prefix="t3render-bob-") as tmp_s:
        tmp = Path(tmp_s)
        lines = []
        for idx, (tag, spec, sv, faces) in enumerate(placed_items):
            obj_name = f"p_{idx}.obj"
            _write_smooth_obj(tmp / obj_name, sv, faces)
            lines.append(f'p_{idx} = load("{obj_name}") | {_bob_mat_expr(tag, spec)}')
        if not transparent:
            cyclo_name = "cyclo.obj"
            _write_cyclorama_obj(tmp / cyclo_name, center, z_floor, radius, az)
            rough_bg = 0.88 if background != "dark" else 0.72
            lines.append(f'cyclo = load("{cyclo_name}") | mat("cyclo", color="{BG_COLORS[background]}", metallic=0, roughness={rough_bg}, wear=0)')
        for _, daz, delv, mult, irr, sx, sy, col in STUDIO_LIGHTS:
            a, e, d_m = az + math.radians(daz), math.radians(delv), radius * mult
            ldir = (math.sin(a) * math.cos(e), -math.cos(a) * math.cos(e), math.sin(e))
            lpos = _v_add(center, _v_scale(ldir, d_m))
            power = irr * 4.0 * math.pi * d_m * d_m
            lines.append(
                f'light("area", at=({lpos[0]:.5f},{lpos[1]:.5f},{lpos[2]:.5f}), '
                f'look=({center[0]:.5f},{center[1]:.5f},{center[2]:.5f}), '
                f'color=({col[0]:.2f},{col[1]:.2f},{col[2]:.2f}), power={power:.4f}, '
                f'size=({radius * sx:.5f},{radius * sy:.5f}))'
            )
        lines.append(
            f"camera(({cam_pos[0]:.5f},{cam_pos[1]:.5f},{cam_pos[2]:.5f}), "
            f"({center[0]:.5f},{center[1]:.5f},{center[2]:.5f}), fov={vfov:.2f})"
        )
        has_trans = any(float(p["transmission"]) > 0.05 for p in present)
        bounces = 12 if has_trans else 8
        lines.append(
            f'render(size=({int(width)},{int(height)}), spp={int(samples)}, bounces={bounces}, '
            f'denoise=true, tonemap="agx", ground=false, '
            f'transparent={"true" if transparent else "false"}, '
            f'studio={"false" if background == "dark" else "true"}, bloom=0, round=0)'
        )
        pipe_file, tmp_png = tmp / "scene.pipe", tmp / "render.png"
        pipe_file.write_text("\n".join(lines) + "\n", encoding="utf-8")
        try:
            proc = subprocess.run(
                [bob_bin, "render", "--out", str(tmp_png), str(pipe_file)],
                cwd=str(tmp), capture_output=True, text=True, timeout=300, check=False,
            )
        except subprocess.TimeoutExpired as exc:
            raise ValueError("Bob render timed out after 300 s") from exc
        if proc.returncode != 0 or not tmp_png.is_file() or tmp_png.stat().st_size == 0:
            detail = (proc.stderr or proc.stdout).strip()[-800:] or "missing output image"
            raise ValueError(f"Bob render failed (exit {proc.returncode}): {detail}")
        _atomic_write(tmp_png, out_path)

    m_be = re.search(r"\bbackend=(\w+)", proc.stdout)
    m_dev = re.search(r'\bdevice="([^"]+)"', proc.stdout)
    return {
        "ok": True, "backend": "bob", "bobVersion": bob_version(bob_bin),
        "bobBackend": m_be.group(1) if m_be else "cpu",
        "device": m_dev.group(1) if m_dev else "CPU",
        "png": str(out_path), "version": version_name, "shot": shot,
        "width": int(width), "height": int(height), "samples": int(samples),
        "partsRendered": len(placed_items), "elapsedS": round(time.time() - t0, 2),
        "materialsUsed": {p["id"]: p["material_canonical"] or p["material"] or "unspecified" for p in parts_resolved},
    }


def _sculta_fallback(files: Path, report: dict, parts_resolved: list[dict], out: Path, shot: str,
                     size: int, fallback_reason: str, has_locked: bool, ignored: list[str], t0: float) -> dict:
    if not sculta_bridge.find_sculta():
        raise ValueError(
            f"No render backend found (Bob, Blender, or Sculta). "
            f"Install Bob (`{bob_install_recommendation()['command']}`) or Blender (`{install_recommendation()['command']}`)."
        )
    view = SCULTA_VIEW_MAP[shot]
    with tempfile.TemporaryDirectory(prefix="t3render-sculta-") as tmp_s:
        tmp = Path(tmp_s)
        if has_locked or not (files / "model.glb").is_file():
            meshes = _read_npz_stdlib(files / "scene.npz")
            lines = ['units("mm")']
            for idx, spec in enumerate(parts_resolved):
                if spec["id"] not in meshes:
                    continue
                stl_name = f"p_{idx}.stl"
                sculta_bridge._write_stl(tmp / stl_name, *meshes[spec["id"]])
                r, g, b = (int(spec["color"].lstrip("#")[i : i + 2], 16) / 255.0 for i in (0, 2, 4))
                lines.append(f'p_{idx} = load("{stl_name}") | mat("m_{idx}", color=({r:.4f},{g:.4f},{b:.4f}), '
                             f'metallic={spec["metallic"]:.3f}, roughness={spec["roughness"]:.3f})')
            script = "\n".join(lines) + "\n"
        else:
            patched = {**report, "parts": [{**p, **{k: r[k] for k in ("color", "metallic", "roughness")}}
                                           for p in report["parts"] for r in parts_resolved if r["id"] == p["id"]]}
            sculta_bridge._assembly(files, patched, tmp)
            script = 'units("mm")\nload_scene("model.glb")\n'
        view_png = tmp / "view.png"
        sculta_bridge._run(["render", "--no-strict", "--scene", "--render", str(view_png),
                            "--view", view, "--size", str(size), "--aa", "-"], tmp, script)
        if not view_png.is_file() or view_png.stat().st_size == 0:
            raise ValueError("Sculta fallback render produced no output image")
        _atomic_write(view_png, out)
    limitations = [*SCULTA_LIMITATIONS, *(f"Ignored in Sculta fallback: {flag}" for flag in ignored)]
    return {
        "ok": True, "backend": "sculta", "fallbackReason": fallback_reason, "png": str(out),
        "version": files.parent.name, "shot": shot, "scultaView": view, "size": size,
        "partsRendered": len(parts_resolved), "elapsedS": round(time.time() - t0, 2),
        "ignored": ignored, "limitations": limitations,
        "installRecommendation": bob_install_recommendation(),
        "blenderRecommendation": install_recommendation(),
    }


def render(
    project: Path,
    *,
    shot: str = "iso",
    backend: str = "auto",
    fast: bool = False,
    out: Path | None = None,
    width: int = 1280,
    height: int = 960,
    samples: int = 48,
    materials: list[str] | None = None,
    focus: str | None = None,
    background: str = "studio",
    transparent: bool = False,
) -> dict:
    """Render a photorealistic studio PNG of the latest built version (Bob / Blender Cycles / Sculta fallback)."""
    if shot not in SHOTS:
        raise ValueError(f"shot must be one of {', '.join(SHOTS)}")
    if backend not in BACKENDS:
        raise ValueError(f"backend must be one of {', '.join(BACKENDS)}")
    if background not in BACKGROUNDS:
        raise ValueError(f"background must be one of {', '.join(BACKGROUNDS)}")

    t0 = time.time()
    project, files, report = sculta_bridge._latest(project)
    scene_npz = files / "scene.npz"
    if not scene_npz.is_file():
        raise ValueError(f"Missing {scene_npz}. Run `t3build build` to generate scene.npz.")

    meta = _part_meta(report)
    merged_parts = [{**p, **meta.get(p["id"], {})} for p in report["parts"]]
    visible_parts = [p for p in merged_parts if not _is_keepout(p)]
    if not visible_parts:
        raise ValueError("No renderable parts found in this version")
    by_id = {p["id"]: p for p in visible_parts}
    known_ids = ", ".join(by_id)
    has_locked = any(_is_locked_ref(p) for p in visible_parts)

    if focus is not None and focus not in by_id:
        raise ValueError(f"Unknown --focus part {focus!r}. Known parts: {known_ids}")

    single_ov, variant_ovs = _parse_material_overrides(materials)
    for pid in (*single_ov, *(k for vmap in variant_ovs for k in vmap)):
        if pid not in by_id:
            raise ValueError(f"Unknown part {pid!r} in --material. Known parts: {known_ids}")
    for ov in (*single_ov.values(), *(ov for vmap in variant_ovs for ov in vmap.values())):
        if mat_db.find(ov[0]) is None:
            raise ValueError(f"Unknown material {ov[0]!r} in --material. Known materials: {', '.join(mat_db.TABLE)}")

    parts_resolved = [_resolve_optical(p, single_ov.get(p["id"])) for p in visible_parts]
    out_path = Path(out).expanduser().resolve() if out else (project / f"render_{shot}.png")
    bob_bin, blender_bin = find_bob(), find_blender()

    if fast or backend == "sculta" or (backend == "auto" and not bob_bin and not blender_bin):
        reason = "requested_fast" if fast else ("requested_sculta" if backend == "sculta" else "raytracer_not_found")
        ignored = []
        if shot == "exploded":
            ignored.append("--shot exploded (Sculta renders assembled pose)")
        if shot == "closeup":
            ignored.append("--shot closeup (Sculta uses standard iso framing)")
        if focus is not None:
            ignored.append(f"--focus {focus} (Sculta frames the full assembly)")
        if variant_ovs:
            ignored.append("--material lineup variants (Sculta renders a single material set)")
        if transparent:
            ignored.append("--transparent (Sculta outputs opaque background)")
        if background != "studio":
            ignored.append(f"--background {background} (Sculta uses fixed preview backdrop)")
        return _sculta_fallback(files, report, parts_resolved, out_path, shot, max(width, height), reason, has_locked, ignored, t0)

    variants_resolved = [{pid: _resolve_optical(by_id[pid], ov) for pid, ov in vmap.items()} for vmap in variant_ovs]
    if backend == "bob" or (backend == "auto" and bob_bin):
        if not bob_bin:
            raise ValueError(f"Bob was requested (`--backend bob`) but not found. Install with `{bob_install_recommendation()['command']}`.")
        return _bob_render(
            bob_bin, scene_npz, files.parent.name, parts_resolved, variants_resolved, out_path,
            shot=shot, width=width, height=height, samples=samples,
            focus=focus, background=background, transparent=transparent, t0=t0,
        )

    if not blender_bin:
        raise ValueError(f"Blender was requested (`--backend blender`) but not found. Install with `{install_recommendation()['command']}`.")

    with tempfile.TemporaryDirectory(prefix="t3render-cycles-") as tmp_s:
        tmp = Path(tmp_s)
        worker, job_file, meta_file, tmp_png = tmp / "stage.py", tmp / "job.json", tmp / "meta.json", tmp / "render.png"
        worker.write_text(_CYCLES_STAGE, encoding="utf-8")
        job_file.write_text(json.dumps({
            "scene_npz": str(scene_npz), "out": str(tmp_png), "meta_out": str(meta_file),
            "width": int(width), "height": int(height), "samples": int(samples), "shot": shot,
            "focus": focus, "background": background, "transparent": bool(transparent),
            "parts": parts_resolved, "variants": variants_resolved,
            "angles": ANGLES, "lights": STUDIO_LIGHTS, "bg_colors": BG_COLORS,
        }), encoding="utf-8")
        try:
            proc = subprocess.run(
                [blender_bin, "-b", "--factory-startup", "--python-exit-code", "1", "--python", str(worker), "--", str(job_file)],
                capture_output=True, text=True, timeout=300, check=False,
            )
        except subprocess.TimeoutExpired as exc:
            raise ValueError("Blender Cycles render timed out after 300 s") from exc
        info = None
        if meta_file.is_file():
            try:
                parsed = json.loads(meta_file.read_text(encoding="utf-8"))
                info = parsed if isinstance(parsed, dict) else None
            except (OSError, ValueError):
                info = None
        if proc.returncode != 0 or not tmp_png.is_file() or tmp_png.stat().st_size == 0 or info is None:
            detail = (proc.stderr or proc.stdout).strip()[-800:] or "missing output or metadata"
            raise ValueError(f"Blender Cycles render failed (exit {proc.returncode}): {detail}")
        _atomic_write(tmp_png, out_path)

    return {
        "ok": True, "backend": "blender", "blenderVersion": info.get("blenderVersion") or blender_version(blender_bin),
        "cyclesBackend": info.get("cyclesBackend", "CPU"), "device": info.get("device", "CPU"),
        "png": str(out_path), "version": files.parent.name, "shot": shot,
        "width": int(width), "height": int(height), "samples": int(samples),
        "partsRendered": info.get("partsRendered", len(parts_resolved)), "elapsedS": round(time.time() - t0, 2),
        "materialsUsed": {p["id"]: p["material_canonical"] or p["material"] or "unspecified" for p in parts_resolved},
    }
