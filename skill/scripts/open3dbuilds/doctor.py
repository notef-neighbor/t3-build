"""Diagnostics (`t3build doctor`) and safe dependency updater (`t3build update`) for T3 Build."""

from __future__ import annotations

import json
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

from . import __version__, environment

UPDATE_REPO = os.environ.get("T3_BUILD_REPO") or "https://github.com/notef-neighbor/t3-build.git"
UPDATE_VERSION_URL = os.environ.get("T3_BUILD_VERSION_URL") or (
    "https://raw.githubusercontent.com/notef-neighbor/t3-build/main/VERSION"
)
UPDATE_TTL_SECONDS = 12 * 3600


def _parse_version(text: str) -> tuple[int, ...]:
    nums = [int(n) for n in re.findall(r"\d+", str(text or ""))]
    return tuple(nums) if nums else (0,)


def _update_cache_path() -> Path:
    base = Path(os.environ.get("OPEN3DBUILDS_CACHE") or (Path.home() / ".cache" / "open3dbuilds"))
    return base / "update_check.json"


def check_update(*, force: bool = False) -> dict:
    """Non-blocking, 12h-cached check against the published VERSION file. Never raises."""
    current = __version__
    base = {"available": False, "current": current, "latest": current, "command": "t3build update skill"}
    if os.environ.get("T3_BUILD_NO_UPDATE_CHECK") in ("1", "true", "TRUE"):
        return {**base, "skipped": True}
    cache_path = _update_cache_path()
    now = time.time()
    if not force:
        try:
            cached = json.loads(cache_path.read_text(encoding="utf-8"))
            if (
                isinstance(cached, dict)
                and cached.get("checkedAt", 0) + UPDATE_TTL_SECONDS > now
                and isinstance(cached.get("latest"), str)
            ):
                latest = cached["latest"].strip()
                avail = _parse_version(latest) > _parse_version(current)
                return {**base, "available": avail, "latest": latest or current, "cached": True}
        except Exception:
            pass
    try:
        req = urllib.request.Request(UPDATE_VERSION_URL, headers={"User-Agent": f"t3-build/{current}"})
        with urllib.request.urlopen(req, timeout=1.5) as resp:
            latest = resp.read(64).decode("utf-8", errors="ignore").strip().splitlines()[0].strip()
        if not re.fullmatch(r"v?\d+(?:\.\d+){1,3}", latest):
            return base
        latest = latest.lstrip("v")
        try:
            cache_path.parent.mkdir(parents=True, exist_ok=True)
            cache_path.write_text(json.dumps({"checkedAt": now, "latest": latest}), encoding="utf-8")
        except OSError:
            pass
        return {**base, "available": _parse_version(latest) > _parse_version(current), "latest": latest}
    except Exception:
        return base


def _engine_python(install: bool = True) -> Path | None:
    try:
        py = Path(environment.wait() if install else environment.ready() or "")
        return py if py.is_file() else None
    except Exception:
        return None


def _plain(name: str) -> str:
    """One spelling per package, as the index compares them."""
    return re.sub(r"[-_.]+", "-", name).lower()


def _pinned() -> dict[str, str]:
    """The versions that the engine is made of, from the locked requirements."""
    pins = {}
    for file in (environment.CORE, environment.PHYSICS, environment.STUDIES):
        found = re.findall(r"^([A-Za-z0-9_.-]+)==([^\s;\\]+)", file.read_text(encoding="utf-8"), re.M)
        pins.update((_plain(name), version) for name, version in found)
    return pins


def _drift(installed: dict[str, str]) -> list[dict]:
    """Packages that something replaced after the setup. What is not installed is no drift."""
    return [{"package": name, "installed": installed[name], "pinned": version}
            for name, version in _pinned().items() if installed.get(name, version) != version]


def _probe_engine_packages(py: Path | None) -> dict:
    if not py:
        return {"ok": False, "packages": {}, "drift": []}
    code = (
        "import json\n"
        "from importlib.metadata import distributions\n"
        "print(json.dumps([[d.metadata['Name'], d.version] for d in distributions() if d.metadata['Name']]))\n"
    )
    try:
        proc = subprocess.run([str(py), "-c", code], capture_output=True, text=True, timeout=15, check=False)
        if proc.returncode == 0 and proc.stdout.strip():
            installed = {_plain(name): version for name, version in reversed(json.loads(proc.stdout))}  # the first one is imported
            names = ("cadquery", "manifold3d", "trimesh", "gmsh", "scikit-fem", "mujoco", "websockets")
            packages = {"skfem" if name == "scikit-fem" else name: installed.get(name) for name in names}
            return {"ok": True, "python": str(py), "packages": packages, "drift": _drift(installed)}
    except Exception:
        pass
    return {"ok": False, "python": str(py), "packages": {}, "drift": []}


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


def doctor(*, offline: bool = False) -> dict:
    """Return a complete health report of T3 Build and all companion engines.

    offline: neither install a missing CAD engine nor look for updates.
    """
    from concurrent.futures import ThreadPoolExecutor

    py = _engine_python(install=not offline)
    # Let the engine interpreter start while loading the independent CLI probes.
    with ThreadPoolExecutor(max_workers=5) as pool:
        packages = pool.submit(_probe_engine_packages, py)
        from . import circuit, easyeda, pcb_gen, render, sculta_bridge

        sculta = pool.submit(sculta_bridge.status)
        spice = pool.submit(circuit.status)
        pcb = pool.submit(pcb_gen.status)
        rend = pool.submit(render.status)
        ee = easyeda.status()
        eng, sc, sp, pg, rd = packages.result(), sculta.result(), spice.result(), pcb.result(), rend.result()
    pkgs, drift = eng.get("packages") or {}, eng.get("drift") or []

    t3_bin = shutil.which("t3build") or (str(Path.home() / ".local/bin/t3build") if (Path.home() / ".local/bin/t3build").is_file() else None)
    uv_bin = shutil.which("uv")

    rustc_bin = _find_rustc()
    c_bin = shutil.which("clang") or shutil.which("gcc")
    warnings = [f"{d['package']} {d['installed']} is installed, but this release is locked to {d['pinned']}. "
                "Something replaced it after the setup, and packages that depend on it may fail." for d in drift]
    checks = {
        "pins": {"ok": bool(eng.get("ok")) and not drift, "drift": drift},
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
        "render": {
            "ok": bool(rd.get("ok")),
            "primaryBackend": rd.get("primaryBackend"),
            "bob": rd["bob"]["binary"],
            "bobVersion": rd["bob"]["version"],
            "blender": rd["blender"]["binary"],
            "blenderVersion": rd["blender"]["version"],
            "fallback": "sculta",
            **({"installRecommendation": rd["installRecommendation"]} if rd.get("installRecommendation") else {}),
            **({"blenderRecommendation": rd["blenderRecommendation"]} if rd.get("blenderRecommendation") else {}),
        },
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
    if rd.get("installRecommendation"):
        hint_parts.append(f"For photorealistic path-traced studio renders: `{rd['installRecommendation']['command']}`.")
    if drift:
        hint_parts.append("To restore the locked engine packages: `t3build update mujoco`.")
    return {
        "ok": len(missing) == 0,
        "version": __version__,
        "coreReady": len(core_missing) == 0,
        "electronicsReady": len(optional_missing) == 0,
        "platform": f"{platform.system()} {platform.machine()}",
        "enginePython": str(py) if py else None,
        "missing": missing,
        "coreMissing": core_missing,
        "optionalMissing": optional_missing,
        "checks": checks,
        "warnings": warnings,
        "update": None if offline else check_update(),
        "installHint": " ".join(hint_parts) if hint_parts else "All engines ready!",
    }


def _install_mujoco(py: Path) -> dict:
    """The locked physics packages, and the locked core (plus studies if installed) again. An `--upgrade` here would also replace NumPy and break numba."""
    uv = shutil.which("uv")
    cmd = [uv, "pip", "install", "--python", str(py)] if uv else [str(py), "-m", "pip", "install"]
    cmd += ["--require-hashes", "-r", str(environment.CORE), "-r", str(environment.PHYSICS)]
    if environment.ready(studies=True):
        cmd += ["-r", str(environment.STUDIES)]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=600, check=False)
    return {"ok": proc.returncode == 0, "summary": (proc.stdout or proc.stderr).strip().splitlines()[-1:] or ["done"]}


def _install_ngspice() -> dict:
    from . import circuit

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
        result = {"ok": proc.returncode == 0, "path": str(skill_dir), "action": "git pull"}
        if proc.returncode:
            result["stderr"] = proc.stderr.strip()[-800:] or f"git pull exited with {proc.returncode}"
            result["hint"] = (
                "Run git status in easyeda-api. Save local changes and check for divergent commits "
                "before retrying t3build update easyeda."
            )
        return result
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


def _sync_skill_links(target: Path) -> None:
    """Point Claude/Codex/Gemini skill dirs and CLI shims to ~/.agents/skills/t3-build and clean old T3-Build symlinks."""
    home = Path.home()
    for rel in (".claude/skills", ".codex/skills", ".gemini/config/skills"):
        pdir = home / rel
        pdir.mkdir(parents=True, exist_ok=True)
        dest = pdir / "t3-build"
        if dest.is_symlink() or dest.exists():
            if dest.is_symlink():
                dest.unlink()
            elif (dest / "scripts" / "open3dbuilds" / "t3_preview.py").is_file():
                shutil.rmtree(dest)
        try:
            dest.symlink_to(target)
        except OSError:
            pass
        legacy = pdir / "open3dbuilds"
        if legacy.is_symlink():
            legacy.unlink()
    bin_dir = home / ".local" / "bin"
    bin_dir.mkdir(parents=True, exist_ok=True)
    if os.name == "nt":
        py_cmd = "python" if shutil.which("python") else "py -3"
        for shim in ("t3build", "open3dbuilds"):
            (bin_dir / f"{shim}.cmd").write_text(
                f'@echo off\r\n{py_cmd} "%USERPROFILE%\\.agents\\skills\\t3-build\\scripts\\cli.py" %*\r\n',
                encoding="ascii",
            )
    else:
        script = '#!/usr/bin/env bash\nexec python3 "$HOME/.agents/skills/t3-build/scripts/cli.py" "$@"\n'
        for shim in ("t3build", "open3dbuilds"):
            path = bin_dir / shim
            path.write_text(script, encoding="utf-8")
            path.chmod(0o755)


def _update_t3_skill() -> dict:
    """Fetch latest T3 Build from GitHub, replace installed skill atomically, and rebuild t3-pcb if Rust is present."""
    if not shutil.which("git"):
        return {"ok": False, "hint": "git is required to update T3 Build skill"}
    install_root = Path.home() / ".local" / "share" / "t3-build"
    skill_home = Path.home() / ".agents" / "skills"
    target = skill_home / "t3-build"
    install_root.parent.mkdir(parents=True, exist_ok=True)
    skill_home.mkdir(parents=True, exist_ok=True)

    fetched = False
    if (install_root / ".git").is_dir():
        p1 = subprocess.run(["git", "-C", str(install_root), "fetch", "--depth", "1", "origin", "main"], capture_output=True, text=True, timeout=60, check=False)
        p2 = subprocess.run(["git", "-C", str(install_root), "reset", "--hard", "FETCH_HEAD"], capture_output=True, text=True, timeout=30, check=False) if p1.returncode == 0 else p1
        fetched = p1.returncode == 0 and p2.returncode == 0
    if not fetched:
        if install_root.exists():
            shutil.rmtree(install_root, ignore_errors=True)
        proc = subprocess.run(["git", "clone", "--depth", "1", UPDATE_REPO, str(install_root)], capture_output=True, text=True, timeout=90, check=False)
        if proc.returncode != 0:
            return {"ok": False, "stderr": proc.stderr.strip()[-400:], "hint": "Check network access to GitHub and retry."}

    src_skill = install_root / "skill"
    if not (src_skill / "scripts" / "cli.py").is_file():
        return {"ok": False, "hint": "Downloaded repository does not contain skill/scripts/cli.py"}

    stage = Path(tempfile.mkdtemp(prefix=".t3-build.", dir=str(skill_home)))
    try:
        shutil.copytree(src_skill, stage / "skill")
        if target.is_symlink():
            target.unlink()
        elif target.exists():
            shutil.rmtree(target)
        (stage / "skill").rename(target)
    finally:
        shutil.rmtree(stage, ignore_errors=True)
    legacy_dir = skill_home / "open3dbuilds"
    if legacy_dir.is_symlink():
        legacy_dir.unlink()
    elif legacy_dir.exists() and (legacy_dir / "scripts" / "open3dbuilds" / "t3_preview.py").is_file():
        shutil.rmtree(legacy_dir, ignore_errors=True)
    _sync_skill_links(target)

    new_ver = (install_root / "VERSION").read_text(encoding="utf-8").strip() if (install_root / "VERSION").is_file() else __version__
    try:
        _update_cache_path().parent.mkdir(parents=True, exist_ok=True)
        _update_cache_path().write_text(json.dumps({"checkedAt": time.time(), "latest": new_ver}), encoding="utf-8")
    except OSError:
        pass
    out = {"ok": True, "version": new_ver, "path": str(target)}
    if _find_rustc() or shutil.which("cargo"):
        out["pcb"] = _install_pcb_gen()
    return out


def _install_pcb_gen() -> dict:
    from . import pcb_gen

    try:
        binary = pcb_gen.ensure_t3_pcb(rebuild=True)
    except ValueError as exc:
        return {"ok": False, "hint": str(exc)}
    return {"ok": True, "binary": str(binary), "version": pcb_gen.VERSION}


def update(components: list[str] | None = None) -> dict:
    """Safely install or update T3 Build skill and companion engines (skill, mujoco, ngspice, easyeda, pcb)."""
    wanted = set(components or ["mujoco", "ngspice", "easyeda", "pcb"])
    results: dict = {}
    if "skill" in wanted:
        results["skill"] = _update_t3_skill()
    py = _engine_python()
    if "mujoco" in wanted:
        results["mujoco"] = _install_mujoco(py) if py else {"ok": False, "hint": "Run `t3build setup --studies` first"}
    if "ngspice" in wanted:
        results["ngspice"] = _install_ngspice()
    if "easyeda" in wanted:
        results["easyeda"] = _update_easyeda_skill()
    if "pcb" in wanted and "skill" not in wanted:
        results["pcb"] = _install_pcb_gen()
    diag = None
    if "skill" in wanted and results.get("skill", {}).get("ok") and results["skill"].get("path"):
        fresh_cli = Path(results["skill"]["path"]) / "scripts" / "cli.py"
        if fresh_cli.is_file():
            env = {**os.environ, "T3_BUILD_NO_UPDATE_CHECK": "1"}
            proc = subprocess.run([sys.executable, str(fresh_cli), "doctor"], capture_output=True, text=True, timeout=30, env=env, check=False)
            if proc.returncode == 0:
                try:
                    diag = json.loads(proc.stdout)
                except ValueError:
                    diag = None
    return {"ok": all(v.get("ok") for v in results.values()), "updated": results, "doctor": diag if isinstance(diag, dict) else doctor()}
