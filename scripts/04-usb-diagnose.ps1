# de-oculus step 4: read-only. Why does the Rift S USB3 side / display never appear?
# Run this WHILE 03-wake-v2.py is running with the headset on.
#   powershell -ExecutionPolicy Bypass -File ".\scripts\04-usb-diagnose.ps1"
$ErrorActionPreference = 'Continue'
$out = Join-Path (Split-Path $PSScriptRoot) 'logs\usb-diag-output.txt'
$L = New-Object System.Collections.Generic.List[string]
function Say($s) { $L.Add([string]$s) }
function Section($n, [scriptblock]$b) { Say ''; Say "===== $n ====="; try { & $b } catch { Say ("ERROR: " + $_.Exception.Message) } }

Section 'Present devices that are NOT OK (failed enumeration shows up here)' {
    Get-PnpDevice -PresentOnly | Where-Object { $_.Status -ne 'OK' } | ForEach-Object {
        $pc = (Get-PnpDeviceProperty -InstanceId $_.InstanceId -KeyName 'DEVPKEY_Device_ProblemCode' -ErrorAction SilentlyContinue).Data
        Say ("[{0}] problem={1} {2} | {3} | {4}" -f $_.Status, $pc, $_.Class, $_.FriendlyName, $_.InstanceId)
    }
}

Section 'All present USB devices under the Rift S (by parent chain)' {
    $all = Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match '^USB\\' }
    foreach ($d in $all) {
        $parent = (Get-PnpDeviceProperty -InstanceId $d.InstanceId -KeyName 'DEVPKEY_Device_Parent' -ErrorAction SilentlyContinue).Data
        if ($d.InstanceId -match 'VID_2833' -or $parent -match 'VID_2833' -or $d.InstanceId -match 'VID_0000') {
            Say ("[{0}] {1} | {2}`n    parent: {3}" -f $d.Status, $d.FriendlyName, $d.InstanceId, $parent)
        }
    }
}

Section 'Which USB controller/port the headset is on' {
    $hub = Get-PnpDevice -PresentOnly | Where-Object InstanceId -match 'VID_2833&PID_2052' | Select-Object -First 1
    if ($hub) {
        $id = $hub.InstanceId
        for ($i = 0; $i -lt 6 -and $id; $i++) {
            $d = Get-PnpDevice -InstanceId $id -ErrorAction SilentlyContinue
            $loc = (Get-PnpDeviceProperty -InstanceId $id -KeyName 'DEVPKEY_Device_LocationInfo' -ErrorAction SilentlyContinue).Data
            Say ("{0} | {1} | {2}" -f $d.FriendlyName, $loc, $id)
            $id = (Get-PnpDeviceProperty -InstanceId $id -KeyName 'DEVPKEY_Device_Parent' -ErrorAction SilentlyContinue).Data
        }
    } else { Say 'Rift S USB2 hub (PID 2052) not present' }
}

Section 'Leftover Oculus/Meta driver packages' {
    $txt = pnputil /enum-drivers | Out-String
    $blocks = $txt -split "(\r?\n){2,}"
    foreach ($b in $blocks) { if ($b -match 'Oculus|Meta Platforms|Facebook|OVR|Rift') { Say $b.Trim(); Say '' } }
}

Section 'Oculus/Meta kernel drivers / services still registered' {
    Get-CimInstance Win32_SystemDriver | Where-Object { $_.PathName -match 'oculus|ovr|rift' -or $_.Name -match 'oculus|ovr|rift' } |
        ForEach-Object { Say ("{0} | state={1} start={2} | {3}" -f $_.Name, $_.State, $_.StartMode, $_.PathName) }
}

Section 'Class filter drivers (USB, Monitor, Display, HID, Camera)' {
    $classes = @{
        'USB'     = '{36fc9e60-c465-11cf-8056-444553540000}'
        'Monitor' = '{4d36e96e-e325-11ce-bfc1-08002be10318}'
        'Display' = '{4d36e968-e325-11ce-bfc1-08002be10318}'
        'HID'     = '{745a17a0-74d3-11d0-b6fe-00a0c90f57da}'
        'Image'   = '{6bdd1fc6-810f-11d0-bec7-08002be2092f}'
        'Camera'  = '{ca3e7ab9-b4c3-4ae6-8251-579ef933890f}'
    }
    foreach ($k in $classes.Keys) {
        $p = Get-ItemProperty ("HKLM:\SYSTEM\CurrentControlSet\Control\Class\" + $classes[$k]) -ErrorAction SilentlyContinue
        Say ("{0}: UpperFilters={1} | LowerFilters={2}" -f $k, ($p.UpperFilters -join ','), ($p.LowerFilters -join ','))
    }
}

Section 'USB / PnP errors in the System log (last 90 min)' {
    Get-WinEvent -FilterHashtable @{ LogName = 'System'; StartTime = (Get-Date).AddMinutes(-90) } -ErrorAction SilentlyContinue |
        Where-Object { $_.ProviderName -match 'USB|PnP|Kernel-PnP|usbhub|Display|amdkmdag|dxgkrnl' } |
        Select-Object -First 60 | ForEach-Object { Say ("{0:HH:mm:ss} {1} id={2} {3}" -f $_.TimeCreated, $_.ProviderName, $_.Id, ($_.Message -replace '\s+', ' ').Substring(0, [Math]::Min(300, ($_.Message -replace '\s+',' ').Length))) }
}

Section 'Kernel-PnP device events mentioning the Rift S / VID_0000 (last 90 min)' {
    Get-WinEvent -FilterHashtable @{ LogName = 'Microsoft-Windows-Kernel-PnP/Configuration'; StartTime = (Get-Date).AddMinutes(-90) } -ErrorAction SilentlyContinue |
        Where-Object { $_.Message -match '2833|VID_0000|OVR' } | Select-Object -First 60 |
        ForEach-Object { Say ("{0:HH:mm:ss} id={1} {2}" -f $_.TimeCreated, $_.Id, ($_.Message -replace '\s+', ' ')) }
}

$L | Set-Content -Path $out -Encoding UTF8
Write-Host "Done. Wrote $out"
