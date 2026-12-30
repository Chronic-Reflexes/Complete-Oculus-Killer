# de-oculus step 5: read-only. List EVERY display target the GPU knows about,
# including ones hidden from the desktop (VR headsets), via Windows.Devices.Display.Core.
# Run in Windows PowerShell (not pwsh 7) WHILE 03-wake-v2.py is running with the headset on:
#   powershell -ExecutionPolicy Bypass -File ".\scripts\05-list-displays.ps1"
$ErrorActionPreference = 'Continue'
$out = Join-Path (Split-Path $PSScriptRoot) 'logs\displays-output.txt'
$L = New-Object System.Collections.Generic.List[string]
function Say($s) { $L.Add([string]$s); Write-Host $s }

Say ("Time: " + (Get-Date -Format 'HH:mm:ss'))
Say '===== Display targets (Windows.Devices.Display.Core) ====='
try {
    $null = [Windows.Devices.Display.Core.DisplayManager, Windows.Devices.Display.Core, ContentType = WindowsRuntime]
    $null = [Windows.Devices.Display.DisplayMonitor, Windows.Devices.Display, ContentType = WindowsRuntime]
    $mgr = [Windows.Devices.Display.Core.DisplayManager]::Create([Windows.Devices.Display.Core.DisplayManagerOptions]::None)
    foreach ($t in $mgr.GetCurrentTargets()) {
        $mon = $null; try { $mon = $t.TryGetMonitor() } catch {}
        $name = if ($mon) { $mon.DisplayName } else { '(no monitor info)' }
        $kind = if ($mon) { $mon.UsageKind } else { $t.UsageKind }
        $res = if ($mon) { "{0}x{1}" -f $mon.NativeResolutionInRawPixels.Width, $mon.NativeResolutionInRawPixels.Height } else { '' }
        Say ("connected={0} stale={1} usage={2} | {3} {4} | stableId={5}" -f $t.IsConnected, $t.IsStale, $kind, $name, $res, $t.StableMonitorId)
        Say ("    path: " + $t.DeviceInterfacePath)
    }
    $mgr.Dispose()
} catch { Say ("Display.Core ERROR: " + $_.Exception.Message) }

Say ''
Say '===== Monitors via EnumDisplayDevices (includes inactive) ====='
Add-Type -TypeDefinition @"
using System; using System.Runtime.InteropServices;
public static class DD {
  [StructLayout(LayoutKind.Sequential, CharSet=CharSet.Unicode)]
  public struct DISPLAY_DEVICE { public int cb;
    [MarshalAs(UnmanagedType.ByValTStr, SizeConst=32)] public string DeviceName;
    [MarshalAs(UnmanagedType.ByValTStr, SizeConst=128)] public string DeviceString;
    public int StateFlags;
    [MarshalAs(UnmanagedType.ByValTStr, SizeConst=128)] public string DeviceID;
    [MarshalAs(UnmanagedType.ByValTStr, SizeConst=128)] public string DeviceKey; }
  [DllImport("user32.dll", CharSet=CharSet.Unicode)]
  public static extern bool EnumDisplayDevices(string dev, int i, ref DISPLAY_DEVICE dd, int flags);
}
"@
for ($a = 0; $a -lt 16; $a++) {
    $ad = New-Object DD+DISPLAY_DEVICE; $ad.cb = [Runtime.InteropServices.Marshal]::SizeOf($ad)
    if (-not [DD]::EnumDisplayDevices($null, $a, [ref]$ad, 0)) { break }
    for ($m = 0; $m -lt 8; $m++) {
        $md = New-Object DD+DISPLAY_DEVICE; $md.cb = [Runtime.InteropServices.Marshal]::SizeOf($md)
        if (-not [DD]::EnumDisplayDevices($ad.DeviceName, $m, [ref]$md, 0)) { break }
        Say ("{0} -> {1} | flags=0x{2:X} | {3}" -f $ad.DeviceName, $md.DeviceString, $md.StateFlags, $md.DeviceID)
    }
}

Say ''
Say '===== The failing "Unknown USB Device" (is it the headset?) ====='
Get-PnpDevice -PresentOnly | Where-Object InstanceId -match 'VID_0000' | ForEach-Object {
    $loc = (Get-PnpDeviceProperty -InstanceId $_.InstanceId -KeyName 'DEVPKEY_Device_LocationInfo' -ErrorAction SilentlyContinue).Data
    $par = (Get-PnpDeviceProperty -InstanceId $_.InstanceId -KeyName 'DEVPKEY_Device_Parent' -ErrorAction SilentlyContinue).Data
    $ctl = (Get-PnpDeviceProperty -InstanceId $par -KeyName 'DEVPKEY_Device_Parent' -ErrorAction SilentlyContinue).Data
    $ctlName = (Get-PnpDevice -InstanceId $ctl -ErrorAction SilentlyContinue).FriendlyName
    Say ("[{0}] {1} | {2} | root hub {3} | controller: {4} ({5})" -f $_.Status, $_.FriendlyName, $loc, $par, $ctlName, $ctl)
}
$L | Set-Content -Path $out -Encoding UTF8
Write-Host "Done. Wrote $out"
