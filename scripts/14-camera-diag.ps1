# de-oculus: read-only check of how Windows registers the Rift S camera (VID_2833 PID_4051).
# Run while SteamVR + de-oculus are running.   powershell -ExecutionPolicy Bypass -File ".\scripts\14-camera-diag.ps1"
$out = Join-Path (Split-Path $PSScriptRoot) 'logs\camera-diag-output.txt'
$L = New-Object System.Collections.Generic.List[string]
function Say($s) { $L.Add([string]$s) }

Say "== Present Rift S camera devices"
Get-PnpDevice -PresentOnly | Where-Object InstanceId -match 'VID_2833&PID_4051' | ForEach-Object {
    $inf = (Get-PnpDeviceProperty -InstanceId $_.InstanceId -KeyName 'DEVPKEY_Device_DriverInfPath' -ErrorAction SilentlyContinue).Data
    $svc = (Get-PnpDeviceProperty -InstanceId $_.InstanceId -KeyName 'DEVPKEY_Device_Service' -ErrorAction SilentlyContinue).Data
    $sec = (Get-PnpDeviceProperty -InstanceId $_.InstanceId -KeyName 'DEVPKEY_Device_DriverInfSection' -ErrorAction SilentlyContinue).Data
    $pc = (Get-PnpDeviceProperty -InstanceId $_.InstanceId -KeyName 'DEVPKEY_Device_ProblemCode' -ErrorAction SilentlyContinue).Data
    Say ("[{0}] {1} | class={2} | inf={3} [{4}] | service={5} | problem={6}" -f $_.Status, $_.FriendlyName, $_.Class, $inf, $sec, $svc, $pc)
    Say ("    " + $_.InstanceId)
}

Say ""
Say "== Device interfaces registered for it (which kinds of app can see it)"
$cats = @{
  '{65E8773D-8F56-11D0-A3B9-00A0C9223196}' = 'KSCATEGORY_CAPTURE'
  '{6994AD05-93EF-11D0-A3CC-00A0C9223196}' = 'KSCATEGORY_VIDEO'
  '{E5323777-F976-4F5B-9B55-B94699C46E44}' = 'KSCATEGORY_VIDEO_CAMERA (Media Foundation cameras)'
  '{24E552D7-6523-47F7-A647-D3465BF1F5CA}' = 'KSCATEGORY_SENSOR_CAMERA (hidden "sensor" cameras)'
  '{BBA45E7F-A93E-4E2E-8D2C-7A4C6B43E8E6}' = 'KSCATEGORY_SENSOR_GROUP'
}
foreach ($g in $cats.Keys) {
    $k = "HKLM:\SYSTEM\CurrentControlSet\Control\DeviceClasses\$g"
    if (-not (Test-Path $k)) { continue }
    Get-ChildItem $k | Where-Object { $_.PSChildName -match 'vid_2833&pid_4051' } | ForEach-Object {
        $linked = $null
        Get-ChildItem $_.PSPath | ForEach-Object { $c = Join-Path $_.PSPath 'Control'; if (Test-Path $c) { $linked = (Get-ItemProperty $c -ErrorAction SilentlyContinue).Linked } }
        Say ("{0}: linked={1}  {2}" -f $cats[$g], $linked, $_.PSChildName)
    }
}

Say ""
Say "== Meta camera INF (riftssensor) - category/interface lines"
$infname = (Get-PnpDevice -PresentOnly | Where-Object InstanceId -match 'VID_2833&PID_4051&MI_00' | Select-Object -First 1 |
    ForEach-Object { (Get-PnpDeviceProperty -InstanceId $_.InstanceId -KeyName 'DEVPKEY_Device_DriverInfPath').Data })
if ($infname) {
    $p = Join-Path $env:windir "INF\$infname"
    Say "file: $p"
    Get-Content $p | Where-Object { $_ -match 'KSCATEGORY|AddInterface|SensorCamera|Sensor|FSSensor|Include|Needs|DeviceType|Hidden|Interface|Camera' } | ForEach-Object { Say ("  " + $_) }
}
$L | Set-Content -Path $out -Encoding UTF8
Write-Host "Done. Wrote $out"
