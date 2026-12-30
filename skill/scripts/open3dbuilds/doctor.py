"""Diagnostics (`t3build doctor`) and safe dependency updater (`t3build update`) for T3 Build."""

from __future__ import annotations

import json
import os
import platform
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path

from . import circuit, easyeda, environment, pcb_gen, sculta_bridge


def _engine_python() -> Path | None:
    try:
        py = Path(environment.wait(None, False))
        return py if py.is_file() else None
    except Exception:
        return None


def _probe_engine_packages(py: Path | None) -> dict:
    if not py:
        return {"ok": False, "packages": {}}
    code = (
        "import importlib, json\n"
        "mods = ['cadquery', 'manifold3d', 'trimesh', 'gmsh', 'skfem', 'mujoco', 'websockets']\n"
        "out = {}\n"
        "for m in mods:\n"
        "    try:\n"
        "        mod = importlib.import_module(m)\n"
        "        out[m] = getattr(mod, '__version__', 'installed')\n"
        "    except Exception:\n"
        "        out[m] = None\n"
        "print(json.dumps(out))\n"
    )
    try:
        proc = subprocess.run([str(py), "-c", code], capture_output=True, text=True, timeout=15, check=False)
        if proc.returncode == 0 and proc.stdout.strip():
            return {"ok": True, "python": str(py), "packages": json.loads(proc.stdout.strip())}
    except Exception:
        pass
    return {"ok": False, "python": str(py), "packages": {}}


def _find_rustc() -> str | None:
    found = shutil.which("rustc")
    if found:
        return found
    for cand in (
        Path.home() / ".cargo" / "bin" / "rustc",
        Path("/opt/homebrew/bin/rustc"),
        Path("/usr/local/bin/rustc"),
    ):
        if cand.is_file():
            return str(cand)
    return None


def doctor() -> dict:
    """Return a complete health report of T3 Build and all companion engines."""
    py = _engine_python()
    eng = _probe_engine_packages(py)
    pkgs = eng.get("packages") or {}
    sc = sculta_bridge.status()
    sp = circuit.status()
    ee = easyeda.status()
    pg = pcb_gen.status()

    t3_bin = shutil.which("t3build") or (str(Path.home() / ".local/bin/t3build") if (Path.home() / ".local/bin/t3build").is_file() else None)
    uv_bin = shutil.which("uv")

    rustc_bin = _find_rustc()
    c_bin = shutil.which("clang") or shutil.which("gcc")
    checks = {
        "cli": {"ok": bool(t3_bin), "path": t3_bin, "inPath": bool(shutil.which("t3build"))},
        "uv": {"ok": bool(uv_bin), "path": uv_bin},
        "cad": {"ok": bool(pkgs.get("cadquery") and pkgs.get("manifold3d")), "cadquery": pkgs.get("cadquery"), "manifold3d": pkgs.get("manifold3d"), "trimesh": pkgs.get("trimesh")},
        "fea": {"ok": bool(pkgs.get("gmsh") and pkgs.get("skfem")), "gmsh": pkgs.get("gmsh"), "scikit_fem": pkgs.get("skfem")},
        "physics": {"ok": bool(pkgs.get("mujoco")), "mujoco": pkgs.get("mujoco"), "websockets": pkgs.get("websockets")},
        "circuit": {"ok": bool(sp.get("available")), "engine": sp.get("engine"), "binary": sp.get("binary")},
        "pcb_gen": {"ok": bool(pg.get("available")), "engine": pg["engine"], "binary": pg["binary"], "version": pg["version"], "templates": len(pg.get("templates") or [])},
        "firmware": {
            "ok": bool(c_bin or rustc_bin),
            "compiler": c_bin,
            "rust": rustc_bin,
        },
        "sculta": {"ok": bool(sc.get("available")), "version": sc.get("version"), "binary": sc.get("path") or sc.get("binary")},
        "easyeda": {"ok": True, "state": ee.get("state"), "bridge": ee.get("bridge"), "note": "Optional — offline KiCad/EasyEDA/STEP import always works"},
    }

    missing = [k for k in ("cad", "fea", "physics", "circuit", "pcb_gen", "sculta") if not checks[k]["ok"]]
    core_missing = [k for k in ("cad", "fea", "physics") if not checks[k]["ok"]]
    optional_missing = [k for k in ("circuit", "pcb_gen", "sculta") if not checks[k]["ok"]]
    hint_parts = []
    if core_missing:
        hint_parts.append("Run `t3build setup --studies` and `t3build update mujoco`.")
    if "circuit" in optional_missing:
        if platform.system() == "Linux":
            hint_parts.append("For SPICE circuit sim on Linux: `sudo apt-get update && sudo apt-get install -y ngspice`.")
        else:
            hint_parts.append("For SPICE circuit sim: `t3build update ngspice` (or `brew install ngspice`).")
    if "pcb_gen" in optional_missing:
        hint_parts.append("For Pure-Rust PCB generation: install Rust (`https://rustup.rs`) then run `t3build update pcb`.")
    if "sculta" in optional_missing:
        hint_parts.append("For Sculta renders/blueprints: re-run `install.sh` or install from `https://github.com/wrong-nebula/sculta/releases`.")
    return {
        "ok": len(missing) == 0,
        "coreReady": len(core_missing) == 0,
        "electronicsReady": len(optional_missing) == 0,
        "platform": f"{platform.system()} {platform.machine()}",
        "enginePython": str(py) if py else None,
        "missing": missing,
        "coreMissing": core_missing,
        "optionalMissing": optional_missing,
        "checks": checks,
        "installHint": " ".join(hint_parts) if hint_parts else "All engines ready!",
    }


def _install_mujoco(py: Path) -> dict:
    uv = shutil.which("uv")
    cmd = [uv, "pip", "install", "--python", str(py), "--upgrade", "mujoco>=4.2.0", "websockets"] if uv else [str(py), "-m", "pip", "install", "--upgrade", "mujoco>=4.2.0", "websockets"]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=180, check=False)
    return {"ok": proc.returncode == 0, "summary": (proc.stdout or proc.stderr).strip().splitlines()[-1:] or ["done"]}


def _install_ngspice() -> dict:
    if circuit.find_ngspice():
        return {"ok": True, "status": "already installed", "engine": circuit.ngspice_version()}
    sys_name = platform.system()
    if sys_name == "Darwin":
        brew = "/opt/homebrew/bin/brew" if Path("/opt/homebrew/bin/brew").is_file() else shutil.which("brew")
        if brew:
            env = {**os.environ, "HOMEBREW_NO_AUTO_UPDATE": "1"}
            proc = subprocess.run([brew, "install", "ngspice"], input="y\n", capture_output=True, text=True, env=env, timeout=240, check=False)
            return {"ok": circuit.find_ngspice() is not None, "engine": circuit.ngspice_version(), "code": proc.returncode}
        return {"ok": False, "hint": "Install Homebrew (https://brew.sh) then run: brew install ngspice"}
    if sys_name == "Linux" and shutil.which("apt-get"):
        return {"ok": False, "hint": "Run: sudo apt-get update && sudo apt-get install -y ngspice"}
    return {"ok": False, "hint": "Install ngspice from https://ngspice.sourceforge.io/download.html"}


def _update_easyeda_skill() -> dict:
    skill_dir = Path.home() / ".agents" / "skills" / "easyeda-api"
    if (skill_dir / ".git").is_dir():
        proc = subprocess.run(["git", "-C", str(skill_dir), "pull", "--ff-only"], capture_output=True, text=True, timeout=60, check=False)
        return {"ok": proc.returncode == 0, "path": str(skill_dir), "action": "git pull"}
    if skill_dir.exists():
        return {"ok": True, "path": str(skill_dir), "action": "present"}
    if not shutil.which("git"):
        return {"ok": False, "hint": "git not found"}
    skill_dir.parent.mkdir(parents=True, exist_ok=True)
    proc = subprocess.run(
        ["git", "clone", "--depth", "1", "https://github.com/easyeda/easyeda-api-skill.git", str(skill_dir)],
        capture_output=True, text=True, timeout=90, check=False,
    )
    return {"ok": proc.returncode == 0, "path": str(skill_dir), "action": "cloned"}


def _install_pcb_gen() -> dict:
    try:
        binary = pcb_gen.ensure_t3_pcb(rebuild=True)
    except ValueError as exc:
        return {"ok": False, "hint": str(exc)}
    return {"ok": True, "binary": str(binary), "version": pcb_gen.VERSION}


def update(components: list[str] | None = None) -> dict:
    """Safely install or update companion engines (mujoco, ngspice, easyeda-skill, pcb)."""
    wanted = set(components or ["mujoco", "ngspice", "easyeda", "pcb"])
    results: dict = {}
    py = _engine_python()
    if "mujoco" in wanted:
        results["mujoco"] = _install_mujoco(py) if py else {"ok": False, "hint": "Run `t3build setup --studies` first"}
    if "ngspice" in wanted:
        results["ngspice"] = _install_ngspice()
    if "easyeda" in wanted:
        results["easyeda"] = _update_easyeda_skill()
    if "pcb" in wanted:
        results["pcb"] = _install_pcb_gen()
    return {"ok": all(v.get("ok") for v in results.values()), "updated": results, "doctor": doctor()}
