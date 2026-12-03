<#
.SYNOPSIS
    Fire an XInput rumble effect, exactly like a game does.

.DESCRIPTION
    Browser testers are unreliable for vibration: they need the page to use the
    Gamepad API's vibrationActuator, and browser support for that is patchy. This
    calls XInputSetState, the same entry point games use, so a success here means
    Windows accepted the effect.

    If the call returns 0 but nothing buzzes, Windows accepted the state but the
    dongle/controller path did not act on it - that is the interesting failure,
    and it is worth reporting the printed result.

.PARAMETER Slot
    XInput slot 0-3. Omit to auto-detect the first connected pad.

.PARAMETER Left
    Left (low-frequency) motor, 0-255. Default 200.

.PARAMETER Right
    Right (high-frequency) motor, 0-255. Default 200.

.PARAMETER Ms
    Pulse length in milliseconds. Default 800.

.PARAMETER Ramp
    Sweep both motors 0 -> 255 -> 0 over about four seconds instead of one pulse.

.EXAMPLE
    .\xinput_rumble.ps1

.EXAMPLE
    .\xinput_rumble.ps1 -Left 255 -Right 0 -Ms 1000
#>
[CmdletBinding()]
param(
    [int]$Slot = -1,
    [int]$Left = 200,
    [int]$Right = 200,
    [int]$Ms = 800,
    [switch]$Ramp
)

if (-not ("XInputRumble" -as [type])) {
    Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;

public static class XInputRumble
{
    [StructLayout(LayoutKind.Sequential)]
    public struct XINPUT_STATE
    {
        public uint dwPacketNumber;
        public ushort wButtons;
        public byte bLeftTrigger;
        public byte bRightTrigger;
        public short sThumbLX;
        public short sThumbLY;
        public short sThumbRX;
        public short sThumbRY;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct XINPUT_VIBRATION
    {
        public ushort wLeftMotorSpeed;
        public ushort wRightMotorSpeed;
    }

    [DllImport("xinput1_4.dll", EntryPoint = "XInputGetState")]
    private static extern uint Get14(uint idx, out XINPUT_STATE st);

    [DllImport("xinput9_1_0.dll", EntryPoint = "XInputGetState")]
    private static extern uint Get910(uint idx, out XINPUT_STATE st);

    [DllImport("xinput1_4.dll", EntryPoint = "XInputSetState")]
    private static extern uint Set14(uint idx, ref XINPUT_VIBRATION vib);

    [DllImport("xinput9_1_0.dll", EntryPoint = "XInputSetState")]
    private static extern uint Set910(uint idx, ref XINPUT_VIBRATION vib);

    public static bool Connected(uint idx)
    {
        XINPUT_STATE st;
        try { return Get14(idx, out st) == 0; }
        catch (DllNotFoundException) { return Get910(idx, out st) == 0; }
    }

    public static uint Set(uint idx, ushort left, ushort right)
    {
        XINPUT_VIBRATION v;
        v.wLeftMotorSpeed = left;
        v.wRightMotorSpeed = right;
        try { return Set14(idx, ref v); }
        catch (DllNotFoundException) { return Set910(idx, ref v); }
    }
}
'@
}

if ($Slot -lt 0) {
    for ($i = 0; $i -lt 4; $i++) {
        if ([XInputRumble]::Connected([uint32]$i)) { $Slot = $i; break }
    }
}
if ($Slot -lt 0) {
    Write-Host "No XInput device found. Flash bridge_x360.uf2 (not the diag build)."
    return
}
if (-not [XInputRumble]::Connected([uint32]$Slot)) {
    Write-Host "Slot $Slot is not connected."
    return
}

Write-Host "Using XInput slot $Slot."

if ($Ramp) {
    Write-Host "Ramping both motors 0 -> 255 -> 0 over ~4 s..."
    for ($p = 0; $p -le 100; $p++) {
        $v = [int](2.55 * $p)
        [void][XInputRumble]::Set([uint32]$Slot, [uint16]$v, [uint16]$v)
        Start-Sleep -Milliseconds 20
    }
    for ($p = 100; $p -ge 0; $p--) {
        $v = [int](2.55 * $p)
        [void][XInputRumble]::Set([uint32]$Slot, [uint16]$v, [uint16]$v)
        Start-Sleep -Milliseconds 20
    }
    $hr = [XInputRumble]::Set([uint32]$Slot, 0, 0)
} else {
    $l = [Math]::Max(0, [Math]::Min(255, $Left))
    $r = [Math]::Max(0, [Math]::Min(255, $Right))
    $lw = [uint16]($l * 257)
    $rw = [uint16]($r * 257)
    Write-Host ("Pulsing left={0} right={1} for {2} ms..." -f $l, $r, $Ms)
    $hr = [XInputRumble]::Set([uint32]$Slot, $lw, $rw)
    if ($hr -ne 0) {
        Write-Host ("XInputSetState FAILED, hr=0x{0:X8}" -f $hr) -ForegroundColor Red
        return
    }
    Start-Sleep -Milliseconds $Ms
}

[void][XInputRumble]::Set([uint32]$Slot, 0, 0)

if ($hr -eq 0) {
    Write-Host "XInputSetState returned 0 (success): Windows accepted the effect."
    Write-Host "If the controller did not buzz, the effect was accepted but never"
    Write-Host "reached the Steam Controller - report this result."
} else {
    Write-Host ("Last call returned hr=0x{0:X8}" -f $hr) -ForegroundColor Yellow
}
