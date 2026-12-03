<#
.SYNOPSIS
    Watch what the dongle actually reports to Windows as an XInput pad.

.DESCRIPTION
    joy.cpl (DirectInput) does not list every XInput device, and a virtual
    controller such as "vmultia" can sit in that list and confuse things. This
    talks to XInput directly, which is the same API games use, so whatever it
    prints is what a game sees.

    Any single-poll fall of 100 counts or more starts an event. If the value
    comes back within -ReturnMs it is reported as GLITCH (red and logged); if it
    stays down it is a release and is only counted, but both are written to the
    CSV so a session can be reviewed afterwards. A real dropout is a step that
    returns in one or two samples; a finger release ramps over several, which is
    why the default window is only 30 ms.

.PARAMETER Slot
    XInput slot 0-3. Omit to auto-detect the first connected pad.

.PARAMETER Seconds
    How long to watch. Default 60.

.PARAMETER Diagnose
    Print the PnP device, the driver bound to it, and which slots are live.

.PARAMETER Quiet
    Only print glitches, not the live bar. Use while playing.

.PARAMETER ReturnMs
    A fall that recovers within this many milliseconds is a glitch. Slower means
    a release or a tap. Default 30: a finger can release and re-press a trigger
    in 30-80 ms, so a wider window turns ordinary rapid fire into false alarms.
    A real dropout is a step that comes back in one or two samples.
.PARAMETER LogPath
    CSV to write events to. Default: %TEMP%\xinput_probe_<timestamp>.csv

.EXAMPLE
    .\xinput_probe.ps1 -Diagnose

.EXAMPLE
    .\xinput_probe.ps1 -Seconds 900 -Quiet
#>
[CmdletBinding()]
param(
    [int]$Slot = -1,
    [int]$Seconds = 60,
    [switch]$Diagnose,
    [switch]$Quiet,
    [int]$ReturnMs = 30,
    [string]$LogPath = ""
)

if (-not ("XInputProbe" -as [type])) {
    Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;

public static class XInputProbe
{
    [StructLayout(LayoutKind.Sequential)]
    public struct XINPUT_GAMEPAD
    {
        public ushort wButtons;
        public byte bLeftTrigger;
        public byte bRightTrigger;
        public short sThumbLX;
        public short sThumbLY;
        public short sThumbRX;
        public short sThumbRY;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct XINPUT_STATE
    {
        public uint dwPacketNumber;
        public XINPUT_GAMEPAD Gamepad;
    }

    [DllImport("xinput1_4.dll", EntryPoint = "XInputGetState")]
    private static extern uint XInputGetState14(uint dwUserIndex, out XINPUT_STATE pState);

    [DllImport("xinput9_1_0.dll", EntryPoint = "XInputGetState")]
    private static extern uint XInputGetState910(uint dwUserIndex, out XINPUT_STATE pState);

    public static bool TryGet(uint slot, out XINPUT_STATE state)
    {
        try
        {
            return XInputGetState14(slot, out state) == 0;
        }
        catch (DllNotFoundException)
        {
            return XInputGetState910(slot, out state) == 0;
        }
    }
}
'@
}

function Get-ConnectedSlots {
    $found = @()
    for ($i = 0; $i -lt 4; $i++) {
        $st = New-Object XInputProbe+XINPUT_STATE
        if ([XInputProbe]::TryGet([uint32]$i, [ref]$st)) { $found += $i }
    }
    return $found
}

if ($Diagnose) {
    Write-Host "== PnP: Xbox 360 (045E:028E) =="
    $pnp = Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
        Where-Object { $_.InstanceId -match 'VID_045E&PID_028E' }
    if ($pnp) {
        $pnp | ForEach-Object {
            $drv = (Get-PnpDeviceProperty -InstanceId $_.InstanceId `
                        -KeyName 'DEVPKEY_Device_DriverInfPath' `
                        -ErrorAction SilentlyContinue).Data
            "{0}  [{1}]  driver={2}" -f $_.FriendlyName, $_.Status, $drv
        }
    } else {
        Write-Host "  not present"
    }

    Write-Host "`n== XInput slots =="
    $slots = Get-ConnectedSlots
    if ($slots.Count -eq 0) {
        Write-Host "  none connected"
    } else {
        foreach ($s in $slots) {
            $st = New-Object XInputProbe+XINPUT_STATE
            [void][XInputProbe]::TryGet([uint32]$s, [ref]$st)
            "  slot {0}: buttons=0x{1:X4} LT={2,3} RT={3,3} L=({4},{5}) R=({6},{7})" -f `
                $s, $st.Gamepad.wButtons, $st.Gamepad.bLeftTrigger, $st.Gamepad.bRightTrigger, `
                $st.Gamepad.sThumbLX, $st.Gamepad.sThumbLY, `
                $st.Gamepad.sThumbRX, $st.Gamepad.sThumbRY
        }
    }

    Write-Host "`n== DirectInput / joy.cpl style names =="
    Get-PnpDevice -PresentOnly -Class 'HIDClass','MEDIA' -ErrorAction SilentlyContinue |
        Where-Object { $_.FriendlyName -match 'game|controller|joystick|pad' } |
        ForEach-Object { "  {0}  [{1}]" -f $_.FriendlyName, $_.InstanceId }
    return
}

$slots = Get-ConnectedSlots
if ($Slot -ge 0) {
    if ($slots -notcontains $Slot) {
        Write-Host "Slot $Slot is not connected. Live slots: $($slots -join ', ')"
        return
    }
} else {
    if ($slots.Count -eq 0) {
        Write-Host "No XInput device found. Flash bridge_x360.uf2 (not the diag build)"
        Write-Host "and check .\xinput_probe.ps1 -Diagnose"
        return
    }
    $Slot = $slots[0]
}

if (-not $LogPath) {
    $LogPath = Join-Path $env:TEMP ("xinput_probe_{0}.csv" -f (Get-Date -Format 'yyyyMMdd_HHmmss'))
}
"time,elapsed_ms,event,from,low,recovered_to,duration_ms,lt,buttons,lx,ly,rx,ry,pkt_delta,samples" |
    Set-Content -Path $LogPath -Encoding ASCII

Write-Host "Live XInput slots: $($slots -join ', ')  (use -Slot N to pick another)"
Write-Host "Watching slot $Slot for $Seconds s."
Write-Host "Tracking big falls AND any dip at the top of the pull (>=240)."
Write-Host "A fall that recovers within $ReturnMs ms is reported as GLITCH. Events go to:"
Write-Host "  $LogPath`n"

$state   = New-Object XInputProbe+XINPUT_STATE
$prevRT  = -1
$prevPkt = 0
$falls   = 0
$glitches = 0
$event   = $null
$start   = Get-Date
$deadline = $start.AddSeconds($Seconds)

while ((Get-Date) -lt $deadline) {
    if (-not [XInputProbe]::TryGet([uint32]$Slot, [ref]$state)) {
        Write-Host "`nslot $Slot went away (device disconnected or re-enumerated)" -ForegroundColor Yellow
        break
    }

    $g   = $state.Gamepad
    $rt  = $g.bRightTrigger
    $lt  = $g.bLeftTrigger
    $now = Get-Date
    $pkt = [int]$state.dwPacketNumber

    if ($null -ne $event) {
        if ($rt -lt $event.low) { $event.low = $rt }
        if ($event.samples.Count -lt 40) { [void]$event.samples.Add($rt) }
        $age = ($now - $event.t).TotalMilliseconds
        $recovered = ($rt -ge $event.recoverAt)

        if ($recovered -and $age -le $ReturnMs) {
            $event.result = 'GLITCH'
        } elseif ($age -gt $ReturnMs) {
            $event.result = if ($recovered) { 'RETURNED' } else { 'RELEASE' }
        }

        if ($event.result) {
            $glitches += if ($event.result -eq 'GLITCH') { 1 } else { 0 }
            $row = '{0},{1},{2},{3},{4},{5},{6},{7},0x{8:X4},{9},{10},{11},{12},{13},{14}' -f `
                $now.ToString('HH:mm:ss.fff'), [int]($now - $start).TotalMilliseconds,
                $event.result, $event.from, $event.low, $rt, [int]$age,
                $event.lt, $event.btn, $event.lx, $event.ly, $event.rx, $event.ry,
                ($pkt - $event.pkt), ($event.samples -join ';')
            Add-Content -Path $LogPath -Value $row -Encoding ASCII

            if ($event.result -eq 'GLITCH') {
                Write-Host ("GLITCH  RT {0} -> {1} -> {2} in {3} ms  LT={4,3}  btn=0x{5:X4}  pkt +{6}" -f `
                    $event.from, $event.low, $rt, [int]$age, $lt, $g.wButtons, ($pkt - $event.pkt)) `
                    -ForegroundColor Red
            }
            $event = $null
        }
    } else {
        # Two ways an event starts:
        #   - a big single-poll fall (100+), which is a release or a dropout;
        #   - any fall of 12+ counts while sitting at the TOP of the pull.
        # The second one exists because a full pull is pinned at 255 by the
        # latch and the click clamp, so even a small dip there is suspicious,
        # and mid-pull analog noise cannot trip it.
        $bigStep = ($prevRT -ge 0) -and (($prevRT - $rt) -ge 100)
        $topStep = ($prevRT -ge 240) -and (($prevRT - $rt) -ge 12)
        if ($bigStep -or $topStep) {
            $falls++
            $recoverAt = $prevRT - 40
            if ($topStep) { $recoverAt = 245 }
            $event = @{
                from      = $prevRT
                low       = $rt
                t         = $now
                lt        = $lt
                btn       = $g.wButtons
                lx        = $g.sThumbLX
                ly        = $g.sThumbLY
                rx        = $g.sThumbRX
                ry        = $g.sThumbRY
                pkt       = $pkt
                result    = $null
                recoverAt = $recoverAt
                samples   = New-Object System.Collections.ArrayList
            }
            [void]$event.samples.Add($prevRT)
            [void]$event.samples.Add($rt)
        }
    }

    if (-not $Quiet) {
        $barLen = [int]([math]::Round($rt / 8.0))
        $bar = ('#' * $barLen).PadRight(32, '.')
        Write-Host ("`rRT [{0}] {1,3}  LT {2,3}  btn 0x{3:X4}  pkt {4,-9}" -f `
            $bar, $rt, $lt, $g.wButtons, $pkt) -NoNewline
    }

    $prevRT  = $rt
    $prevPkt = $pkt
    Start-Sleep -Milliseconds 10
}

# Close an event that was still open when time ran out.
if ($null -ne $event) {
    $row = '{0},{1},OPEN,{2},{3},{4},{5},{6},0x{7:X4},{8},{9},{10},{11},{12},{13}' -f `
        (Get-Date).ToString('HH:mm:ss.fff'), [int]((Get-Date) - $start).TotalMilliseconds,
        $event.from, $event.low, $prevRT, 0, $event.lt, $event.btn,
        $event.lx, $event.ly, $event.rx, $event.ry, 0,
        ($event.samples -join ';')
    Add-Content -Path $LogPath -Value $row -Encoding ASCII
}

if (-not $Quiet) { Write-Host "" }
Write-Host ("`nDone: {0} fall(s), {1} GLITCH(es)." -f $falls, $glitches)
if ($glitches -gt 0) {
    Write-Host "Red lines above are the bug. The CSV has the sample sequence:" -ForegroundColor Red
    Write-Host "  $LogPath"
} else {
    Write-Host "No glitches: every fall stayed down and was a release."
    Write-Host "Events logged to: $LogPath"
}
