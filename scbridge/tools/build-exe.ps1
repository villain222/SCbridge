# Build a stand-alone SCProfile executable for the CURRENT operating system.
#
# PyInstaller cannot cross-compile: run this on Windows for the .exe, on macOS
# for the .app, on Linux for the ELF binary. The same command works on all three
# provided Python 3.10+ and Tk are installed.
#
#   .\build-exe.ps1                 # Windows PowerShell
#   pwsh ./build-exe.ps1            # macOS / Linux (PowerShell 7)
#
# Output: ..\dist\SCProfile(.exe)  plus a ready-to-copy "SCProfile portable"
# folder containing the executable, the base firmware and profiles/.

[CmdletBinding()]
param(
    [string]$Python = "",
    [switch]$KeepBuild
)

$ErrorActionPreference = "Stop"
$tools = Split-Path -Parent $MyInvocation.MyCommand.Path
$root = Split-Path -Parent $tools
$dist = Join-Path $root "dist"
$build = Join-Path $root "build\pyi"

if (-not $Python) {
    $Python = if (Get-Command python -ErrorAction SilentlyContinue) { "python" } else { "python3" }
}

& $Python -c "import sys, tkinter; print(sys.version)"
if ($LASTEXITCODE -ne 0) {
    throw "Python with tkinter is required (macOS/Linux: install python3-tk)."
}

& $Python -m pip install --upgrade --quiet pyinstaller
if ($LASTEXITCODE -ne 0) { throw "could not install PyInstaller" }

New-Item -ItemType Directory -Force -Path $dist | Out-Null
# PyInstaller needs the package importable, so run from tools/.
Push-Location $tools
try {
    & $Python -m PyInstaller --noconfirm --onefile --windowed `
        --name SCProfile `
        --distpath $dist `
        --workpath $build `
        --specpath $build `
        "scprofile_gui.py"
    if ($LASTEXITCODE -ne 0) { throw "PyInstaller failed" }
} finally {
    Pop-Location
}

$name = "SCProfile.exe"
if (-not (Test-Path (Join-Path $dist $name))) { $name = "SCProfile" }
$exe = Join-Path $dist $name
if (-not (Test-Path $exe)) { throw "no executable produced in $dist" }

# Portable folder: exe + firmware + profiles, laid out as the frozen build
# expects (REPO_ROOT is the executable's own directory).
$portable = Join-Path $dist "SCProfile portable"
if (Test-Path $portable) { Remove-Item $portable -Recurse -Force }
New-Item -ItemType Directory -Path $portable | Out-Null
Copy-Item $exe $portable

$firmwareDir = Join-Path $portable "firmware"
$profilesDir = Join-Path $portable "profiles"
New-Item -ItemType Directory -Path $firmwareDir, $profilesDir | Out-Null

# Base firmware: prefer an explicit firmware\bridge_x360.uf2, otherwise use the
# freshly built production image.
$candidates = @(
    (Join-Path $root "firmware\bridge_x360.uf2"),
    (Join-Path $root "build\bridge\bridge.uf2")
)
$firmware = $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if ($firmware) {
    Copy-Item $firmware (Join-Path $firmwareDir "bridge_x360.uf2")
} else {
    Write-Host "note: no base firmware found; build it first (ninja -C build bridge)"
    Write-Host "      or copy bridge_x360.uf2 into firmware\ by hand"
}

if (Test-Path (Join-Path $tools "PORTABLE-README.txt")) {
    Copy-Item (Join-Path $tools "PORTABLE-README.txt") (Join-Path $portable "INSTALL.txt")
}

if (Test-Path (Join-Path $root "profiles")) {
    Get-ChildItem (Join-Path $root "profiles") -File |
        Where-Object { $_.Extension -in ".json", ".md" } |
        Copy-Item -Destination $profilesDir
}

if (-not $KeepBuild) { Remove-Item $build -Recurse -Force -ErrorAction SilentlyContinue }

Write-Host ""
Write-Host "built: $exe"
Write-Host "portable folder: $portable"
exit 0
