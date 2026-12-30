# de-oculus step 1: read-only diagnostics. Changes nothing on the system.
# Run from PowerShell:  powershell -ExecutionPolicy Bypass -File ".\scripts\01-diagnose.ps1"
$ErrorActionPreference = 'Continue'
$out = Join-Path (Split-Path $PSScriptRoot) 'logs\diag-output.txt'
$lines = New-Object System.Collections.Generic.List[string]
function Say($s) { $lines.Add([string]$s) }
function Section($name, [scriptblock]$body) {
    Say ''; Say ("===== " + $name + " =====")
    try { & $body } catch { Say ("ERROR: " + $_.Exception.Message) }
}

Section 'Windows' {
    $os = Get-CimInstance Win32_OperatingSystem
    $cv = Get-ItemProperty 'HKLM:\SOFTWARE\Microsoft\Windows NT\CurrentVersion'
    Say ("{0} | build {1}.{2} | DisplayVersion {3}" -f $os.Caption, $cv.CurrentBuild, $cv.UBR, $cv.DisplayVersion)
}

Section 'GPU' {
    Get-CimInstance Win32_VideoController | ForEach-Object { Say ("{0} | driver {1} | {2}" -f $_.Name, $_.DriverVersion, $_.PNPDeviceID) }
}

Section 'Rift S / Oculus USB devices (VID_2833)' {
    $devs = Get-PnpDevice | Where-Object { $_.InstanceId -match 'VID_2833' }
    if (-not $devs) { Say 'none found (is the headset plugged in?)' }
    foreach ($d in $devs) {
        $svc = (Get-PnpDeviceProperty -InstanceId $d.InstanceId -KeyName 'DEVPKEY_Device_Service' -ErrorAction SilentlyContinue).Data
        $inf = (Get-PnpDeviceProperty -InstanceId $d.InstanceId -KeyName 'DEVPKEY_Device_DriverInfPath' -ErrorAction SilentlyContinue).Data
        Say ("[{0}] {1} | class={2} | service={3} | inf={4}" -f $d.Status, $d.FriendlyName, $d.Class, $svc, $inf)
        Say ("    " + $d.InstanceId)
    }
}

Section 'Monitors (all, including hidden/disconnected) with EDID' {
    $root = 'HKLM:\SYSTEM\CurrentControlSet\Enum\DISPLAY'
    foreach ($model in Get-ChildItem $root) {
        foreach ($inst in Get-ChildItem $model.PSPath) {
            $p = Join-Path $inst.PSPath 'Device Parameters'
            $edid = (Get-ItemProperty $p -Name EDID -ErrorAction SilentlyContinue).EDID
            $pnp = Get-PnpDevice -InstanceId ("DISPLAY\" + $model.PSChildName + "\" + $inst.PSChildName) -ErrorAction SilentlyContinue
            $status = if ($pnp) { $pnp.Status } else { 'unknown' }
            Say ("{0}\{1} [{2}]" -f $model.PSChildName, $inst.PSChildName, $status)
            if ($edid) { Say ("    EDID: " + (($edid | ForEach-Object { $_.ToString('X2') }) -join '')) }
        }
    }
}

Section 'Oculus / Meta services and processes' {
    Get-Service | Where-Object { $_.Name -match 'OVR|Oculus|Meta' } | ForEach-Object { Say ("service {0} ({1}): {2}, start={3}" -f $_.Name, $_.DisplayName, $_.Status, $_.StartType) }
    Get-Process | Where-Object { $_.Name -match 'OVR|Oculus|Meta' } | ForEach-Object { Say ("process {0} pid={1} ws={2}MB" -f $_.Name, $_.Id, [int]($_.WorkingSet64/1MB)) }
}

Section 'OpenVR / SteamVR paths' {
    $vrpath = Join-Path $env:LOCALAPPDATA 'openvr\openvrpaths.vrpath'
    if (Test-Path $vrpath) { Get-Content $vrpath | ForEach-Object { Say $_ } } else { Say 'openvrpaths.vrpath not found' }
}

Section 'OpenXR active runtime' {
    $k = 'HKLM:\SOFTWARE\Khronos\OpenXR\1'
    if (Test-Path $k) { Say ("ActiveRuntime: " + (Get-ItemProperty $k).ActiveRuntime) } else { Say 'no OpenXR key' }
}

Section 'Build tools' {
    foreach ($t in 'git','cmake','ninja','python') {
        $c = Get-Command $t -ErrorAction SilentlyContinue
        Say ("{0}: {1}" -f $t, $(if ($c) { $c.Source } else { 'missing' }))
    }
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
    if (Test-Path $vswhere) {
        & $vswhere -all -products * -format text -property displayName | ForEach-Object { Say ("VS: " + $_) }
        & $vswhere -all -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath | ForEach-Object { Say ("VS with C++ tools: " + $_) }
    } else { Say 'Visual Studio installer not found' }
    if ($env:VCPKG_ROOT) { Say ("VCPKG_ROOT: " + $env:VCPKG_ROOT) } else { Say 'VCPKG_ROOT not set' }
}

$lines | Set-Content -Path $out -Encoding UTF8
Write-Host ("Done. Wrote " + $out)
