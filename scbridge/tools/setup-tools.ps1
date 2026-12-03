# setup-tools.ps1 - one-shot extraction of the downloaded toolchain into .tools/
# Run AFTER the downloads in .tools\dl have completed.
# Idempotent: skips anything that already exists.

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot   # repo root (parent of tools/)
$dl   = Join-Path $root ".tools\dl"
$tools = Join-Path $root ".tools"

function Show([string]$m) { Write-Output ("[setup-tools] " + $m) }

# 1) arm-gcc (xpack zip -> top-level xpack-arm-none-eabi-gcc-<ver>/)
$gcc = Join-Path $tools "armgcc"
if (Test-Path (Join-Path $gcc "bin\arm-none-eabi-gcc.exe")) {
  Show "armgcc: already present, skipping"
} else {
  $src = Join-Path $dl "armgcc.zip"
  if (-not (Test-Path $src)) { throw "missing $src - download first" }
  Show "extracting armgcc (this takes ~30-60 s)..."
  Expand-Archive -Path $src -DestinationPath $gcc -Force
  # xpack zip has a single top-level folder; flatten into armgcc/
  $inner = Get-ChildItem $gcc -Directory | Select-Object -First 1
  if ($inner) {
    Move-Item (Join-Path $inner.FullName "*") $gcc
    Remove-Item $inner.FullName -Recurse -Force
  }
  if (-not (Test-Path (Join-Path $gcc "bin\arm-none-eabi-gcc.exe"))) { throw "armgcc extraction failed" }
  Show "armgcc: OK"
}

# 2) CMake (zip -> cmake-3.28.6-windows-x86_64/)
$cm = Join-Path $tools "cmake"
if (Test-Path (Join-Path $cm "bin\cmake.exe")) {
  Show "cmake: already present, skipping"
} else {
  $src = Join-Path $dl "cmake.zip"
  if (-not (Test-Path $src)) { throw "missing $src - download first" }
  Show "extracting cmake..."
  Expand-Archive -Path $src -DestinationPath $cm -Force
  $inner = Get-ChildItem $cm -Directory | Where-Object Name -like "cmake-*" | Select-Object -First 1
  if ($inner) {
    Move-Item (Join-Path $inner.FullName "*") $cm
    Remove-Item $inner.FullName -Recurse -Force
  }
  if (-not (Test-Path (Join-Path $cm "bin\cmake.exe"))) { throw "cmake extraction failed" }
  Show "cmake: OK"
}

# 3) Ninja (zip -> single ninja.exe)
$nj = Join-Path $tools "ninja"
if (-not (Test-Path (Join-Path $nj "ninja.exe"))) {
  $src = Join-Path $dl "ninja.zip"
  if (-not (Test-Path $src)) { throw "missing $src - download first" }
  Show "extracting ninja..."
  Expand-Archive -Path $src -DestinationPath $nj -Force
  if (-not (Test-Path (Join-Path $nj "ninja.exe"))) { throw "ninja extraction failed" }
  Show "ninja: OK"
} else { Show "ninja: already present, skipping" }

# 4) Git (MinGit zip; the PortableGit 7z SFX stub self-extract is broken in
#    this environment - it exits 0 but writes nothing). MinGit is flat in the zip.
$gi = Join-Path $tools "git"
if (Test-Path (Join-Path $gi "cmd\git.exe")) {
  Show "git: already present, skipping"
} else {
  $src = Join-Path $dl "mingit.zip"
  if (-not (Test-Path $src)) { throw "missing $src - download first" }
  Show "extracting MinGit..."
  python (Join-Path $PSScriptRoot "extract_mingit.py")
  if (-not (Test-Path (Join-Path $gi "cmd\git.exe"))) { throw "git extraction failed" }
  Show "git: OK"
}

# 4b) Host C/C++ toolchain (WinLibs MinGW-w64, x64 ucrt zip). Needed because the
#     Pico SDK builds host tools (pioasm, picotool) as nested CMake projects and
#     this machine has no other host compiler. The .7z needs BCJ2 which py7zr
#     cannot do, and the 7-Zip SFX requires elevation - so we use the .zip.
$hg = Join-Path $tools "hostgcc"
if (Test-Path (Join-Path $hg "mingw64\bin\gcc.exe")) {
  Show "hostgcc: already present, skipping"
} else {
  $src = Join-Path $dl "winlibs-x64.zip"
  if (-not (Test-Path $src)) { throw "missing $src - download first" }
  Show "extracting WinLibs (large, ~1 min)..."
  New-Item -ItemType Directory -Force -Path $hg | Out-Null
  Expand-Archive -Path $src -DestinationPath $hg -Force
  if (-not (Test-Path (Join-Path $hg "mingw64\bin\gcc.exe"))) { throw "hostgcc extraction failed" }
  Show "hostgcc: OK"
}
# WinLibs' gcc spec injects default-manifest.o into every link via
#   %{!shared:%:if-exists(default-manifest.o%s)}
# The gcc driver passes that path to ld as a shell string, so a space in the
# install path (ours is D:\AI stuff\...) splits it and ld fails with
#   "cannot find D:/AI ... cannot find stuff\...\default-manifest.o".
# The manifest is irrelevant for our CLI host tools (pioasm, picotool), so we
# rename the file away to make the if-exists check fail. Idempotent.
$manifest = Join-Path $hg "mingw64\x86_64-w64-mingw32\lib\default-manifest.o"
if ((Test-Path $manifest) -and -not (Test-Path "$manifest.disabled")) {
  Rename-Item $manifest "default-manifest.o.disabled"
  Show "hostgcc: disabled default-manifest.o (space-in-path link workaround)"
}

# 5) Waveshare demo (reference source)
$ws = Join-Path $root "third_party\RP2350-USB-A"
if (-not (Test-Path $ws)) {
  $src = Join-Path $root "third_party\RP2350-USB-A.zip"
  if (-not (Test-Path $src)) { throw "missing $src - download first" }
  Show "extracting Waveshare demo..."
  Expand-Archive -Path $src -DestinationPath (Join-Path $root "third_party") -Force
  if (-not (Test-Path $ws)) { throw "waveshare extraction failed" }
  Show "waveshare demo: OK"
} else { Show "waveshare demo: already present, skipping" }

# ---- sanity check ----
Show "=== sanity check ==="
& (Join-Path $gcc "bin\arm-none-eabi-gcc.exe") --version | Select-Object -First 1
& (Join-Path $cm  "bin\cmake.exe") --version | Select-Object -First 1
& (Join-Path $nj  "ninja.exe") --version
& (Join-Path $gi  "cmd\git.exe") --version | Select-Object -First 1
& (Join-Path $hg  "mingw64\bin\gcc.exe") --version | Select-Object -First 1
Show "SETUP_COMPLETE"
