<#
.SYNOPSIS
  XInput rumble sender - tests the SteamController bridge's OUT-report path
  (X360 rumble -> Steam Controller motors) end-to-end.

.DESCRIPTION
  Sends XInputSetState vibration to the first X360-class device (index 0-3)
  in a repeating pattern: big motor, small motor, both, rest.
  Uses XInput1_4.dll (ships with Windows 10/11) - zero install.

  The Steam Controller must be plugged into the dongle's Type-A port and the
  dongle into the PC, or SetState will succeed on the host side but nothing
  will buzz.

.EXAMPLE
  powershell -NoProfile -ExecutionPolicy Bypass -File host-tools\XinputRumbleTest.ps1

.EXAMPLE
  # specific controller index, slower pattern
  powershell -NoProfile -ExecutionPolicy Bypass -File host-tools\XinputRumbleTest.ps1 -Index 0 -Ms 500

.NOTES
  Stop with Ctrl+C.
  Big motor  = XINPUT_VIBRATION.wLeftMotor  = OUT report byte[3] in the bridge
  Small motor = XINPUT_VIBRATION.wRightMotor = OUT report byte[4] in the bridge
#>
param(
    [int]$Index = -1,  # -1 = auto-detect first responsive index (0..3)
    [int]$Ms    = 300  # hold time per pattern step
)

# --- Pick an available XInput implementation -------------------------------
$dll = $null
foreach ($c in @("XInput1_4.dll", "XInput9_1_0.dll")) {
    if (Test-Path (Join-Path $env:SystemRoot "System32\$c")) { $dll = $c; break }
}
if (-not $dll) {
    throw "No XInput DLL found (XInput1_4.dll / XInput9_1_0.dll). Install Windows 'Xbox' optional features."
}
Write-Host "Using $dll" -ForegroundColor DarkGray

# --- P/Invoke ----------------------------------------------------------------
$cs = @"
using System;
using System.Runtime.InteropServices;

[StructLayout(LayoutKind.Sequential)]
public struct XINPUT_VIBRATION {
    public ushort wLeftMotor;   // big motor
    public ushort wRightMotor;  // small motor
}

[StructLayout(LayoutKind.Sequential)]
public struct XINPUT_STATE {
    public uint dwPacketNumber;
    public XINPUT_VIBRATION Vibration;
}

public static class XInputApi {
    [DllImport("$dll", SetLastError = true)]
    public static extern uint XInputGetState(uint dwUserIndex, out XINPUT_STATE pState);

    [DllImport("$dll", SetLastError = true)]
    public static extern uint XInputSetState(uint dwUserIndex, ref XINPUT_STATE pState);
}
"@
Add-Type -TypeDefinition $cs

# --- Find the device ----------------------------------------------------------
function Find-Index {
    if ($Index -ge 0) { return [uint32]$Index }
    for ($i = 0; $i -le 3; $i++) {
        $s = New-Object XINPUT_STATE
        if ([XInputApi]::XInputGetState([uint32]$i, [ref]$s) -eq 0) {
            Write-Host "Found XInput device at index $i"
            return [uint32]$i
        }
    }
    throw "No XInput device on indices 0-3. Is the dongle plugged in and enumerated as 0x045E:0x028E?"
}

$idx = Find-Index
Write-Host "Sending rumble to index $idx every ${Ms} ms. Ctrl+C to stop."
Write-Host "  Pattern: BIG only -> SMALL only -> BOTH -> rest" -ForegroundColor DarkGray

$sentOnce = $false
$patterns = @(
    @{ L = 0xFFFF; R = 0 },        # big motor only
    @{ L = 0;      R = 0xFFFF },   # small motor only
    @{ L = 0xFFFF; R = 0xFFFF },   # both
    @{ L = 0;      R = 0 }         # rest
)

while ($true) {
    foreach ($p in $patterns) {
        $s = New-Object XINPUT_STATE
        $s.Vibration.wLeftMotor  = [System.UInt16]$p.L
        $s.Vibration.wRightMotor = [System.UInt16]$p.R
        $hr = [XInputApi]::XInputSetState($idx, [ref]$s)
        if ($hr -ne 0) {
            Write-Warning "XInputSetState failed: 0x$($hr.ToString('X8')) - is the device still connected?"
        } elseif (-not $sentOnce) {
            Write-Host "First XInputSetState accepted (hr=0x0). The SC should buzz in the pattern."
            $sentOnce = $true
        }
        Start-Sleep -Milliseconds $Ms
    }
}
