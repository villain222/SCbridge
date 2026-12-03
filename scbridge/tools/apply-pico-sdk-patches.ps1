# Applies the two pico_sdk compatibility patches (see patches/).
# Idempotent: safe to run after a fresh clone or after the patches are in.
#
#   .tools\git\cmd\git.exe  -C <repo> apply [--check] [--reverse] <patch>
#
# Patch 1 (pioasm <cstdint>)     -> applied in the main pico_sdk repo
# Patch 2 (hcd_pio_usb workrd)   -> applied in the lib/tinyusb submodule
#
# Run:  powershell -ExecutionPolicy Bypass -File tools\apply-pico-sdk-patches.ps1
$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$sdk  = Join-Path $root "third_party\pico_sdk"
$tusb = Join-Path $sdk  "lib\tinyusb"
$git  = Join-Path $root ".tools\git\cmd\git.exe"

if (-not (Test-Path $git)) { throw "git not found at $git (run setup-tools.ps1)" }
if (-not (Test-Path (Join-Path $sdk "CMakeLists.txt"))) { throw "pico_sdk not found at $sdk (clone it first)" }

function Apply-Patch([string]$repo, [string]$patchPath, [string]$label) {
    if (-not (Test-Path $patchPath)) { throw "missing patch file: $patchPath" }
    # already applied?
    & $git -C $repo apply --check --reverse $patchPath 2>$null
    if ($LASTEXITCODE -eq 0) { Write-Output "  [skip] $label - already applied"; return }
    # applicable?
    & $git -C $repo apply --check $patchPath 2>$null
    if ($LASTEXITCODE -ne 0) {
        throw "  [FAIL] $label - patch does not apply cleanly (SDK version mismatch?).`n         patch: $patchPath`n         repo : $repo"
    }
    & $git -C $repo apply $patchPath
    Write-Output "  [ok]   $label"
}

Write-Output "Applying pico_sdk patches:"
Apply-Patch $sdk  (Join-Path $root "patches\pico_sdk-gcc16-cstdint.patch")        "pioasm <cstdint> (GCC 16)"
Apply-Patch $tusb (Join-Path $root "patches\pico_sdk-hcd-pio-usb.patch")         "hcd_pio_usb abort/frame workaround + attach/detach counters"
Write-Output "PATCHES_OK"
