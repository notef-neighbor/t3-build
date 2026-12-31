# T3 Build - 1-Command Installer for T3 Code (Windows PowerShell)
$ErrorActionPreference = "Stop"

$RepoUrl = if ($env:T3_BUILD_REPO) { $env:T3_BUILD_REPO } else { "https://github.com/notef-neighbor/t3-build.git" }
$SkillHome = Join-Path $HOME ".agents\skills"
$BinDir = Join-Path $HOME ".local\bin"
$InstallRoot = Join-Path $HOME ".local\share\t3-build"

Write-Host "T3 Build Installer - Design it | Try it | Build it (Windows)" -ForegroundColor Cyan
New-Item -ItemType Directory -Force -Path $SkillHome, $BinDir | Out-Null

$ScriptDir = $PSScriptRoot
if ($ScriptDir -and (Test-Path (Join-Path $ScriptDir "skill\scripts"))) {
    $SrcDir = $ScriptDir
} else {
    if (Test-Path (Join-Path $InstallRoot ".git")) {
        try {
            git -C $InstallRoot fetch --depth 1 origin main
            if ($LASTEXITCODE -ne 0) { throw "fetch failed" }
            git -C $InstallRoot reset --hard FETCH_HEAD
            if ($LASTEXITCODE -ne 0) { throw "reset failed" }
        } catch {
            Remove-Item -Recurse -Force $InstallRoot
            git clone --depth 1 $RepoUrl $InstallRoot
        }
    } else {
        if (Test-Path $InstallRoot) { Remove-Item -Recurse -Force $InstallRoot }
        git clone --depth 1 $RepoUrl $InstallRoot
    }
    $SrcDir = $InstallRoot
}

$TargetSkill = Join-Path $SkillHome "t3-build"
if (Test-Path $TargetSkill) {
    if (Test-Path (Join-Path $TargetSkill "scripts\open3dbuilds\t3_preview.py")) {
        Remove-Item -Recurse -Force $TargetSkill
    } else {
        $Backup = "$TargetSkill.bak-$(Get-Date -Format 'yyyyMMdd-HHmmss')"
        Move-Item -Force $TargetSkill $Backup
        Write-Host "Backed up existing non-T3-Build skill to $Backup" -ForegroundColor Yellow
    }
}
Copy-Item -Recurse -Force (Join-Path $SrcDir "skill") $TargetSkill

$LegacySkill = Join-Path $SkillHome "open3dbuilds"
if ((Test-Path $LegacySkill) -and (Test-Path (Join-Path $LegacySkill "scripts\open3dbuilds\t3_preview.py"))) {
    Remove-Item -Recurse -Force $LegacySkill
}

foreach ($provider in @(".claude\skills", ".codex\skills", ".gemini\config\skills")) {
    $pDir = Join-Path $HOME $provider
    New-Item -ItemType Directory -Force -Path $pDir | Out-Null
    $dest = Join-Path $pDir "t3-build"
    if (Test-Path $dest) {
        if ((Get-Item $dest).Attributes -band [IO.FileAttributes]::ReparsePoint) {
            Remove-Item -Force $dest
        } elseif (Test-Path (Join-Path $dest "scripts\open3dbuilds\t3_preview.py")) {
            Remove-Item -Recurse -Force $dest
        } else {
            $Backup = "$dest.bak-$(Get-Date -Format 'yyyyMMdd-HHmmss')"
            Move-Item -Force $dest $Backup
        }
    }
    try {
        New-Item -ItemType Junction -Path $dest -Target $TargetSkill | Out-Null
    } catch {
        Copy-Item -Recurse -Force $TargetSkill $dest
    }
    $legacyLink = Join-Path $pDir "open3dbuilds"
    if ((Test-Path $legacyLink) -and ((Get-Item $legacyLink).Attributes -band [IO.FileAttributes]::ReparsePoint)) {
        Remove-Item -Force $legacyLink
    }
}

if (Get-Command python -ErrorAction SilentlyContinue) {
    $PyCmd = "python"
} elseif (Get-Command py -ErrorAction SilentlyContinue) {
    $PyCmd = "py -3"
} else {
    Write-Error "Python 3 is required to run T3 Build. Install it first (e.g. 'winget install Python.Python.3.12' or https://www.python.org/downloads/) and re-run this installer."
    exit 1
}
foreach ($shim in @("t3build", "open3dbuilds")) {
    $cmdPath = Join-Path $BinDir "$shim.cmd"
    "@echo off`r`n$PyCmd `"%USERPROFILE%\.agents\skills\t3-build\scripts\cli.py`" %*`r`n" | Set-Content -Encoding ASCII $cmdPath
}

if (-not (Get-Command uv -ErrorAction SilentlyContinue)) {
    irm https://astral.sh/uv/install.ps1 | iex
}

$env:PATH = "$BinDir;$HOME\.cargo\bin;$env:PATH"
& (Join-Path $BinDir "t3build.cmd") setup --studies

$docJson = & (Join-Path $BinDir "t3build.cmd") doctor | ConvertFrom-Json
if ($docJson.enginePython) {
    uv pip install --python $docJson.enginePython "mujoco>=4.2.0" "websockets>=14.0"
}

if ((Get-Command rustc -ErrorAction SilentlyContinue) -or (Get-Command cargo -ErrorAction SilentlyContinue)) {
    & (Join-Path $BinDir "t3build.cmd") update pcb
} else {
    Write-Host "Optional: install Rust (https://rustup.rs) then run 't3build update pcb' for Pure-Rust PCB generation." -ForegroundColor Yellow
}

Write-Host "`nDone! Add $BinDir to your PATH and run: t3build doctor" -ForegroundColor Green
Write-Host "Optional: install ngspice (winget install ngspice) and Sculta (https://github.com/wrong-nebula/sculta/releases)."
