# build-env.ps1 — dot-source this in a PowerShell session to put the
# portable toolchain on PATH. Example:
#   . .\tools\build-env.ps1
#   cmake -B build -G Ninja ...
#
# It also exports $ENV:CC / CXX for CMake if they are not already set.

$root = Split-Path -Parent $PSScriptRoot
$tools = Join-Path $root ".tools"

# NOTE on order: each path is PREPENDED, so the LAST entry ends up FIRST on
# PATH. hostgcc is listed FIRST so it stays LAST - it ships its own cmake.exe
# and we want our pinned .tools\cmake\bin to win.
$paths = @(
  (Join-Path $tools "hostgcc\mingw64\bin"),
  (Join-Path $tools "armgcc\bin"),
  (Join-Path $tools "cmake\bin"),
  (Join-Path $tools "ninja"),
  (Join-Path $tools "git\cmd"),
  (Join-Path $tools "git\mingw64\bin")
)
foreach ($p in $paths) {
  if ((Test-Path $p) -and ($env:PATH -notlike "*$p*")) {
    $env:PATH = "$p;" + $env:PATH
  }
}

# NOTE: do NOT set CC/CXX env vars here. Pico SDK's own toolchain file
# (cmake/preload/toolchains) picks arm-none-eabi-gcc from PATH and sets
# CMAKE_SYSTEM_NAME=PICO. CC/CXX in the environment leak into host tool
# sub-builds (e.g. picotool) and break them on a Windows host.

# Quick self-check
$ok = $true
foreach ($t in @("arm-none-eabi-gcc","cmake","ninja","git")) {
  $g = Get-Command $t -ErrorAction SilentlyContinue
  if (-not $g) { $ok = $false; Write-Warning "build-env: $t NOT on PATH (run setup-tools.ps1 first)" }
}
if ($ok) { Write-Host "build-env: toolchain ready" }
