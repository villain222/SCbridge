<#
.SYNOPSIS
    Show the HID capabilities Windows assigned to the dongle's game controller.

.DESCRIPTION
    xusb creates a HID child for an Xbox 360 pad ("IG_00"). Force feedback needs
    that child to expose an OUTPUT report. If OutputReportByteLength is 0, or
    NumberOutputValueCaps is 0, Windows has nowhere to put a rumble effect and
    XInputSetState will succeed while doing nothing - whatever the device does.

    Reads only: it opens each HID game controller, asks for its capabilities, and
    closes it. Run it with the dongle plugged in.

.EXAMPLE
    .\ffb_caps.ps1
#>
[CmdletBinding()]
param()

if (-not ("HidCaps" -as [type])) {
    Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
using System.Text;

public static class HidCaps
{
    [StructLayout(LayoutKind.Sequential)]
    public struct SP_DEVICE_INTERFACE_DATA
    {
        public uint cbSize;
        public Guid InterfaceClassGuid;
        public uint Flags;
        public IntPtr Reserved;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct HIDP_CAPS
    {
        public ushort Usage;
        public ushort UsagePage;
        public ushort InputReportByteLength;
        public ushort OutputReportByteLength;
        public ushort FeatureReportByteLength;
        [MarshalAs(UnmanagedType.ByValArray, SizeConst = 17)] public ushort[] Reserved;
        public ushort NumberLinkCollectionNodes;
        public ushort NumberInputButtonCaps;
        public ushort NumberInputValueCaps;
        public ushort NumberInputDataIndices;
        public ushort NumberOutputButtonCaps;
        public ushort NumberOutputValueCaps;
        public ushort NumberOutputDataIndices;
        public ushort NumberFeatureButtonCaps;
        public ushort NumberFeatureValueCaps;
        public ushort NumberFeatureDataIndices;
    }

    [DllImport("hid.dll")] public static extern void HidD_GetHidGuid(out Guid guid);
    [DllImport("hid.dll")] public static extern bool HidD_GetPreparsedData(IntPtr h, out IntPtr pp);
    [DllImport("hid.dll")] public static extern bool HidD_FreePreparsedData(IntPtr pp);
    [DllImport("hid.dll")] public static extern bool HidD_GetProductString(IntPtr h, StringBuilder buf, uint len);
    [DllImport("hid.dll")] public static extern int HidP_GetCaps(IntPtr pp, ref HIDP_CAPS caps);

    [DllImport("setupapi.dll", CharSet = CharSet.Auto, SetLastError = true)]
    public static extern IntPtr SetupDiGetClassDevs(ref Guid g, IntPtr enumerator, IntPtr parent, uint flags);

    [DllImport("setupapi.dll", CharSet = CharSet.Auto, SetLastError = true)]
    public static extern bool SetupDiEnumDeviceInterfaces(IntPtr set, IntPtr info, ref Guid g, uint index, ref SP_DEVICE_INTERFACE_DATA data);

    [DllImport("setupapi.dll", CharSet = CharSet.Auto, SetLastError = true)]
    public static extern bool SetupDiGetDeviceInterfaceDetail(IntPtr set, ref SP_DEVICE_INTERFACE_DATA data, IntPtr detail, uint size, out uint required, IntPtr info);

    [DllImport("setupapi.dll")] public static extern bool SetupDiDestroyDeviceInfoList(IntPtr set);

    [DllImport("kernel32.dll", CharSet = CharSet.Auto, SetLastError = true)]
    public static extern IntPtr CreateFile(string path, uint access, uint share, IntPtr sec, uint disp, uint flags, IntPtr tmpl);

    [DllImport("kernel32.dll")] public static extern bool CloseHandle(IntPtr h);

    public const uint DIGCF_PRESENT = 0x02;
    public const uint DIGCF_DEVICEINTERFACE = 0x10;
    public const uint GENERIC_READ = 0x80000000;
    public const uint GENERIC_WRITE = 0x40000000;
    public const uint FILE_SHARE_READ = 0x01;
    public const uint FILE_SHARE_WRITE = 0x02;
    public const uint OPEN_EXISTING = 3;

    public static string[] Paths()
    {
        Guid guid;
        HidD_GetHidGuid(out guid);
        IntPtr set = SetupDiGetClassDevs(ref guid, IntPtr.Zero, IntPtr.Zero, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
        if (set == IntPtr.Zero || set == new IntPtr(-1)) return new string[0];

        var list = new System.Collections.Generic.List<string>();
        var did = new SP_DEVICE_INTERFACE_DATA();
        did.cbSize = (uint)Marshal.SizeOf(did);

        for (uint i = 0; SetupDiEnumDeviceInterfaces(set, IntPtr.Zero, ref guid, i, ref did); i++)
        {
            uint need;
            SetupDiGetDeviceInterfaceDetail(set, ref did, IntPtr.Zero, 0, out need, IntPtr.Zero);
            if (need == 0) continue;

            IntPtr buf = Marshal.AllocHGlobal((int)need);
            try
            {
                // cbSize of SP_DEVICE_INTERFACE_DETAIL_DATA: 8 on x64, 6 on x86.
                Marshal.WriteInt32(buf, (IntPtr.Size == 8) ? 8 : 4 + Marshal.SystemDefaultCharSize);
                uint got;
                if (SetupDiGetDeviceInterfaceDetail(set, ref did, buf, need, out got, IntPtr.Zero))
                {
                    list.Add(Marshal.PtrToStringAuto(new IntPtr(buf.ToInt64() + 4)));
                }
            }
            finally
            {
                Marshal.FreeHGlobal(buf);
            }
        }
        SetupDiDestroyDeviceInfoList(set);
        return list.ToArray();
    }

    public static bool TryOpen(string path, out IntPtr handle)
    {
        handle = CreateFile(path, 0, FILE_SHARE_READ | FILE_SHARE_WRITE, IntPtr.Zero, OPEN_EXISTING, 0, IntPtr.Zero);
        return handle != IntPtr.Zero && handle != new IntPtr(-1);
    }

    public static HIDP_CAPS GetCaps(IntPtr handle)
    {
        HIDP_CAPS caps = new HIDP_CAPS();
        caps.Reserved = new ushort[17];
        IntPtr pp;
        if (HidD_GetPreparsedData(handle, out pp))
        {
            HidP_GetCaps(pp, ref caps);
            HidD_FreePreparsedData(pp);
        }
        return caps;
    }

    public static string Product(IntPtr handle)
    {
        var sb = new StringBuilder(256);
        if (HidD_GetProductString(handle, sb, 256)) return sb.ToString();
        return "";
    }
}
'@
}

$paths = [HidCaps]::Paths()
if ($paths.Count -eq 0) { Write-Host "No HID interfaces found."; return }

Write-Host ("{0,-42} {1,5} {2,5} {3,5}  outCaps  prod" -f "path", "in", "out", "feat")
foreach ($p in $paths) {
    $h = [IntPtr]::Zero
    if (-not [HidCaps]::TryOpen($p, [ref]$h)) { continue }
    try {
        $c = [HidCaps]::GetCaps($h)
        $prod = [HidCaps]::Product($h)
        $short = $p
        $m = [regex]::Match($p, 'hid#vid_([0-9a-f]{4})&pid_([0-9a-f]{4})[^#]*')
        if ($m.Success) { $short = "$($m.Groups[1].Value):$($m.Groups[2].Value)" }
        $mark = ""
        if ($m.Success -and $m.Groups[1].Value -eq "045e" -and $m.Groups[2].Value -eq "028e") { $mark = "  <== dongle" }
        Write-Host ("{0,-42} {1,5} {2,5} {3,5}  {4,7}  {5}{6}" -f `
            $short, $c.InputReportByteLength, $c.OutputReportByteLength, `
            $c.FeatureReportByteLength, $c.NumberOutputValueCaps, $prod, $mark)
    } finally {
        [void][HidCaps]::CloseHandle($h)
    }
}
