#!/usr/bin/env bash
# T3 Build — 1-Command Installer for T3 Code (macOS & Linux)
# Installs:
#   - T3 Build skill + `t3build` / `open3dbuilds` CLI shims
#   - Python 3.12 CAD + FEA + MuJoCo 4.2 engine (via uv)
#   - Sculta native binary + sculta-mcp (from wrong-nebula/sculta releases)
#   - ngspice SPICE circuit simulator (via Homebrew on macOS / apt hint on Linux)
#   - Offline t3-pcb engine (Rust standard library, zero Node.js)
#   - EasyEDA Pro API skill (from easyeda/easyeda-api-skill)
#   - Symlinks for Claude, Codex, Gemini/Antigravity inside T3 Code

set -euo pipefail

REPO_URL="${T3_BUILD_REPO:-https://github.com/notef-neighbor/t3-build.git}"
SKILL_HOME="${HOME}/.agents/skills"
BIN_DIR="${HOME}/.local/bin"
INSTALL_ROOT="${HOME}/.local/share/t3-build"
SKIP_NATIVE="${T3_BUILD_SKIP_NATIVE:-0}"
DRY_RUN="0"

usage() {
  cat <<'EOF'
T3 Build Installer — Design it · Try it · Build it (for T3 Code)

Usage:
  install.sh [OPTIONS]

Options:
  --help, -h       Show this help message and exit without modifying files
  --dry-run        Print planned actions and platform checks without modifying files
  --skip-native    Skip optional native tools (Sculta, ngspice, EasyEDA skill, t3-pcb)

Environment variables:
  T3_BUILD_REPO         Override git repository URL
  T3_BUILD_SKIP_NATIVE  Set to 1 to skip optional native tools
  T3_PCB_BIN            Point to a prebuilt t3-pcb executable
EOF
}

for arg in "$@"; do
  case "$arg" in
    --help|-h)
      usage
      exit 0
      ;;
    --dry-run)
      DRY_RUN="1"
      ;;
    --skip-native)
      SKIP_NATIVE="1"
      ;;
    *)
      printf "Unknown option: %s\nRun with --help for usage.\n" "$arg" >&2
      exit 2
      ;;
  esac
done

bold() { printf "\033[1m%s\033[0m\n" "$*"; }
ok()   { printf "\033[32m✓\033[0m %s\n" "$*"; }
warn() { printf "\033[33m!\033[0m %s\n" "$*"; }
err()  { printf "\033[31m✗\033[0m %s\n" "$*" >&2; }
step() { printf "\n\033[38;5;173m==>\033[0m \033[1m%s\033[0m\n" "$*"; }

safe_link() {
  local target="$1"
  local dest="$2"
  mkdir -p "$(dirname "$dest")"
  if [[ -d "$dest" && ! -L "$dest" ]]; then
    local backup="${dest}.bak-$(date +%Y%m%d-%H%M%S)"
    if [[ -e "$backup" || -L "$backup" ]]; then
      backup="${backup}-$$"
    fi
    mv "$dest" "$backup"
    ok "Backed up existing directory to $backup"
  fi
  ln -sfn "$target" "$dest"
}

OS="$(uname -s)"
ARCH="$(uname -m)"
if [[ "$OS" == "Darwin" && "$(sysctl -n hw.optional.arm64 2>/dev/null || echo 0)" == "1" ]]; then
  ARCH="arm64"
fi

bold "T3 Build Installer — Design it · Try it · Build it (for T3 Code)"
printf "Platform: %s (%s)\n" "$OS" "$ARCH"

# Prerequisite check
MISSING_PREREQS=()
for tool in python3 git curl tar; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    MISSING_PREREQS+=("$tool")
  fi
done
if [[ ${#MISSING_PREREQS[@]} -gt 0 ]]; then
  err "Missing required prerequisite(s): ${MISSING_PREREQS[*]}"
  err "Install them first and re-run this installer."
  exit 1
fi

if [[ "$OS" == "Darwin" && "$ARCH" == "x86_64" ]]; then
  warn "Intel macOS (x86_64) detected: pinned CadQuery dependency nlopt==2.11.0 currently publishes arm64 macOS wheels only."
  warn "Apple Silicon Macs, Linux (x86_64/arm64), and Windows (x64) are supported out of the box."
fi

if [[ "$DRY_RUN" == "1" ]]; then
  ok "Dry-run mode — no files will be modified."
  printf "  Skill target: %s/t3-build\n" "$SKILL_HOME"
  printf "  CLI shims:    %s/{t3build,open3dbuilds}\n" "$BIN_DIR"
  printf "  Skip native:  %s\n" "$SKIP_NATIVE"
  exit 0
fi

mkdir -p "$SKILL_HOME" "$BIN_DIR"

# 1. Fetch or locate local T3 Build source
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" 2>/dev/null && pwd || true)"
if [[ -n "$SCRIPT_DIR" && -d "$SCRIPT_DIR/skill/scripts" ]]; then
  SRC_DIR="$SCRIPT_DIR"
  ok "Using local repository at $SRC_DIR"
else
  step "Fetching latest T3 Build repository"
  if [[ -d "$INSTALL_ROOT/.git" ]]; then
    if ! (git -C "$INSTALL_ROOT" fetch --depth 1 origin main && git -C "$INSTALL_ROOT" reset --hard FETCH_HEAD); then
      rm -rf "$INSTALL_ROOT"
      git clone --depth 1 "$REPO_URL" "$INSTALL_ROOT"
    fi
  else
    rm -rf "$INSTALL_ROOT"
    git clone --depth 1 "$REPO_URL" "$INSTALL_ROOT"
  fi
  SRC_DIR="$INSTALL_ROOT"
  ok "Repository ready at $SRC_DIR"
fi

# 2. Install T3 Build skill + symlinks across all T3 Code agent providers
step "Installing T3 Build skill & CLI shims"
TARGET_SKILL="$SKILL_HOME/t3-build"
STAGE="$(mktemp -d "$SKILL_HOME/.t3-build.XXXXXX")"
trap 'rm -rf "$STAGE"' EXIT
cp -R "$SRC_DIR/skill" "$STAGE/skill"
if [[ -L "$TARGET_SKILL" ]]; then
  unlink "$TARGET_SKILL"
elif [[ -e "$TARGET_SKILL" ]]; then
  if [[ -f "$TARGET_SKILL/scripts/open3dbuilds/t3_preview.py" ]]; then
    # Previous T3 Build install: replace cleanly without accumulating timestamped backups
    rm -rf "$TARGET_SKILL"
  else
    BACKUP="$TARGET_SKILL.bak-$(date +%Y%m%d-%H%M%S)"
    if [[ -e "$BACKUP" || -L "$BACKUP" ]]; then
      BACKUP="$BACKUP-$$"
    fi
    mv "$TARGET_SKILL" "$BACKUP"
    ok "Backed up existing non-T3-Build skill to $BACKUP"
  fi
fi
mv "$STAGE/skill" "$TARGET_SKILL"
rmdir "$STAGE"
trap - EXIT

# Migrate any previous T3 Build install from ~/.agents/skills/open3dbuilds cleanly
LEGACY_SKILL="$SKILL_HOME/open3dbuilds"
if [[ -L "$LEGACY_SKILL" ]]; then
  unlink "$LEGACY_SKILL"
elif [[ -d "$LEGACY_SKILL" && -f "$LEGACY_SKILL/scripts/open3dbuilds/t3_preview.py" ]]; then
  rm -rf "$LEGACY_SKILL"
fi

for provider_dir in \
  "${HOME}/.claude/skills" \
  "${HOME}/.codex/skills" \
  "${HOME}/.gemini/config/skills"; do
  safe_link "$TARGET_SKILL" "$provider_dir/t3-build"
  if [[ -L "$provider_dir/open3dbuilds" ]]; then
    unlink "$provider_dir/open3dbuilds"
  fi
done
ok "Linked skill to ~/.agents, ~/.claude, ~/.codex, and ~/.gemini (t3-build)"

for shim in t3build open3dbuilds; do
  cat > "$BIN_DIR/$shim" <<'EOF'
#!/usr/bin/env bash
exec python3 "$HOME/.agents/skills/t3-build/scripts/cli.py" "$@"
EOF
  chmod +x "$BIN_DIR/$shim"
done
export PATH="$BIN_DIR:$HOME/.cargo/bin:$PATH"
ok "Installed CLI commands: t3build, open3dbuilds ($BIN_DIR)"

# 3. Ensure uv is available for isolated Python 3.12 CAD/FEA/MuJoCo engine
step "Setting up Python 3.12 CAD + FEA + MuJoCo 4.2 engine"
if ! command -v uv >/dev/null 2>&1; then
  UV_NO_MODIFY_PATH=1 curl -LsSf https://astral.sh/uv/install.sh | UV_NO_MODIFY_PATH=1 sh
  export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
fi
ok "uv ready ($(uv --version))"

"$BIN_DIR/t3build" setup --studies >/dev/null
# doctor returns 1 while optional engines are still pending. Keep its JSON.
if ! INITIAL_REPORT="$("$BIN_DIR/t3build" doctor)"; then
  warn "Initial diagnostics are incomplete. Checking again after optional engines."
fi
ENGINE_PY="$(python3 -c 'import sys,json; print(json.load(sys.stdin).get("enginePython") or "")' <<< "$INITIAL_REPORT" 2>/dev/null || true)"
if [[ -n "$ENGINE_PY" && -x "$ENGINE_PY" ]]; then
  uv pip install --python "$ENGINE_PY" --quiet "mujoco>=4.2.0" "websockets>=14.0"
  ok "Installed CadQuery + Manifold3D + gmsh + scikit-fem + MuJoCo 4.2"
else
  warn "Could not detect engine venv path; run 't3build setup --studies' manually."
fi

if [[ "$SKIP_NATIVE" != "1" ]]; then
  # 4. Install Sculta native binary + sculta-mcp (latest GitHub release)
  step "Installing Sculta (3D DSL, 4-View Studio Render, 2D Blueprints, 20-Format Converter)"
  if command -v sculta >/dev/null 2>&1; then
    ok "sculta already installed ($(sculta --version 2>&1 | head -n 1))"
  else
    SCULTA_TAG="$(curl -fsSL https://api.github.com/repos/wrong-nebula/sculta/releases/latest | python3 -c 'import sys,json; print(json.load(sys.stdin).get("tag_name",""))' 2>/dev/null || true)"
    ASSET_PATTERN=""
    case "${OS}-${ARCH}" in
      Darwin-arm64)   ASSET_PATTERN='^sculta-(macos|darwin).*(aarch64|arm64)\.(tar\.gz|tgz|zip)$|aarch64-apple-darwin' ;;
      Darwin-x86_64)  ASSET_PATTERN='^sculta-(macos|darwin).*x86_64.*\.(tar\.gz|tgz|zip)$|x86_64-apple-darwin' ;;
      Linux-x86_64)   ASSET_PATTERN='^sculta-linux.*x86_64.*\.(tar\.gz|tgz|zip)$|x86_64-unknown-linux' ;;
      Linux-aarch64)  ASSET_PATTERN='^sculta-linux.*(aarch64|arm64).*\.(tar\.gz|tgz|zip)$|aarch64-unknown-linux' ;;
    esac
    if [[ -n "$SCULTA_TAG" && -n "$ASSET_PATTERN" ]]; then
      TMP_SC="$(mktemp -d)"
      URLS="$(curl -fsSL "https://api.github.com/repos/wrong-nebula/sculta/releases/tags/${SCULTA_TAG}" | python3 -c "
import sys, json, re
pat = re.compile(r'${ASSET_PATTERN}', re.I)
for a in json.load(sys.stdin).get('assets', []):
    name = a.get('name', '')
    if any(skip in name.lower() for skip in ('server', 'sandbox', 'wasm')):
        continue
    if pat.search(name) and name.endswith(('.tar.gz', '.tgz', '.zip')):
        print(a['browser_download_url'])
" || true)"
      if [[ -z "$URLS" ]]; then
        warn "No matching Sculta release archive found for ${OS}-${ARCH} (${SCULTA_TAG}). Install manually from https://github.com/wrong-nebula/sculta/releases"
      else
        for url in $URLS; do
          fname="$TMP_SC/$(basename "$url")"
          curl -fsSL "$url" -o "$fname"
          case "$fname" in
            *.tar.gz|*.tgz) tar -xzf "$fname" -C "$TMP_SC" ;;
            *.zip)
              if command -v unzip >/dev/null 2>&1; then
                unzip -qo "$fname" -d "$TMP_SC"
              else
                python3 -m zipfile -e "$fname" "$TMP_SC"
              fi
              ;;
          esac
        done
        INSTALLED_SCULTA=0
        for bin in sculta sculta-mcp; do
          found="$(find "$TMP_SC" -type f -name "$bin" | head -n 1 || true)"
          if [[ -n "$found" ]]; then
            cp "$found" "$BIN_DIR/$bin"
            chmod +x "$BIN_DIR/$bin"
            ok "Installed $bin ($SCULTA_TAG)"
            [[ "$bin" == "sculta" ]] && INSTALLED_SCULTA=1
          fi
        done
        if [[ "$INSTALLED_SCULTA" != "1" ]]; then
          warn "Sculta archive extracted, but 'sculta' binary was not found. Install manually from https://github.com/wrong-nebula/sculta/releases"
        fi
      fi
      rm -rf "$TMP_SC"
    else
      warn "Could not resolve Sculta release binary for ${OS}-${ARCH}. Install manually from https://github.com/wrong-nebula/sculta/releases"
    fi
  fi

  # 5. Install ngspice (SPICE Electronic Circuit Simulator)
  step "Installing ngspice (Electronic Circuit & Motor Driver Co-Simulation)"
  if command -v ngspice >/dev/null 2>&1 || [[ -x /opt/homebrew/bin/ngspice ]] || [[ -x /usr/local/bin/ngspice ]]; then
    ok "ngspice already installed"
  elif [[ "$OS" == "Darwin" ]]; then
    BREW_BIN=""
    [[ -x /opt/homebrew/bin/brew ]] && BREW_BIN="/opt/homebrew/bin/brew"
    [[ -z "$BREW_BIN" && -x /usr/local/bin/brew ]] && BREW_BIN="/usr/local/bin/brew"
    [[ -z "$BREW_BIN" ]] && BREW_BIN="$(command -v brew || true)"
    if [[ -n "$BREW_BIN" ]]; then
      if HOMEBREW_NO_AUTO_UPDATE=1 "$BREW_BIN" install ngspice; then
        ok "ngspice installed via Homebrew"
      else
        warn "brew install ngspice failed. Retry with 'brew install ngspice'."
      fi
    else
      warn "Homebrew not found. Optional for circuit sim: brew install ngspice"
    fi
  elif [[ "$OS" == "Linux" ]]; then
    warn "Optional for SPICE circuit sim on Linux: sudo apt-get update && sudo apt-get install -y ngspice"
  fi

  # 6. Install EasyEDA Pro API skill
  step "Installing EasyEDA Pro API skill (ECAD <-> MCAD bridge)"
  EE_DIR="$SKILL_HOME/easyeda-api"
  if [[ -d "$EE_DIR/.git" ]]; then
    git -C "$EE_DIR" pull --ff-only >/dev/null 2>&1 || true
    ok "Updated easyeda-api skill"
  elif [[ ! -d "$EE_DIR" ]]; then
    git clone --depth 1 https://github.com/easyeda/easyeda-api-skill.git "$EE_DIR" >/dev/null 2>&1 && ok "Installed easyeda-api skill" || warn "Could not clone easyeda-api-skill (offline?)"
  fi
  if [[ -d "$EE_DIR" ]]; then
    for provider_dir in "${HOME}/.claude/skills" "${HOME}/.codex/skills" "${HOME}/.gemini/config/skills"; do
      safe_link "$EE_DIR" "$provider_dir/easyeda-api"
    done
  fi

  # 7. Use the same offline build and fallback paths as first-run PCB generation.
  step "Building the native t3-pcb engine for JLCPCB and KiCad"
  export PATH="$PATH:$HOME/.cargo/bin:/opt/homebrew/bin:/usr/local/bin"
  if PCB_REPORT="$("$BIN_DIR/t3build" update pcb)"; then
    ok "$(python3 -c 'import json,sys; p=json.load(sys.stdin)["updated"]["pcb"]; print(p["version"], p["binary"])' <<< "$PCB_REPORT")"
  else
    warn "Optional t3-pcb engine not built (Rust toolchain not found). Everyday 3D CAD/FEA/Physics still works! Install Rust (https://rustup.rs) then run 't3build update pcb' for PCB generation."
  fi
fi

# 8. Run health check
step "Running T3 Build diagnostics (t3build doctor)"
if FINAL_REPORT="$("$BIN_DIR/t3build" doctor)"; then
  printf '%s\n' "$FINAL_REPORT"
  ok "All T3 Build engines are ready!"
else
  printf '%s\n' "$FINAL_REPORT" >&2
  CORE_OK="$(python3 -c 'import json,sys; print("1" if json.load(sys.stdin).get("coreReady") else "0")' <<< "$FINAL_REPORT" 2>/dev/null || echo "0")"
  MISSING="$(python3 -c 'import json,sys; print(", ".join(json.load(sys.stdin).get("missing", [])))' <<< "$FINAL_REPORT" 2>/dev/null || true)"
  HINT="$(python3 -c 'import json,sys; print(json.load(sys.stdin).get("installHint", ""))' <<< "$FINAL_REPORT" 2>/dev/null || true)"
  if [[ "$CORE_OK" == "1" ]]; then
    ok "Core 3D CAD + FEA + MuJoCo 4.2 engines are ready for everyday Vibe Builds!"
    [[ -n "$MISSING" ]] && warn "Optional electronics/pro engines not yet installed: $MISSING"
    [[ -n "$HINT" ]] && warn "$HINT"
  elif [[ -n "$MISSING" ]]; then
    warn "t3build doctor detected missing engines ($MISSING). $HINT" >&2
  else
    warn "t3build doctor failed. Check the diagnostic output above before using T3 Build." >&2
    exit 1
  fi
fi

cat <<'EOF'

========================================================================
T3 Build CLI is installed. See diagnostics above for engine availability.

Optional — Register the MCP server in T3 Code (paste into any T3 Code chat):
  "Add MCP server `t3-build` running `python3 ~/.agents/skills/t3-build/scripts/mcp_server.py`
   and `sculta` running `~/.local/bin/sculta-mcp`."

Quick start:
  t3build doctor
  t3build init ./my-gearbox --example gears
  t3build build ./my-gearbox
  t3build studio ./my-gearbox

Make sure ~/.local/bin is in your PATH:
  export PATH="$HOME/.local/bin:$PATH"
========================================================================
EOF
