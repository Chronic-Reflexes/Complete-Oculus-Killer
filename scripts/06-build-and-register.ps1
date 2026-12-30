# de-oculus step 6: build the SteamVR screen-test driver and register it with SteamVR.
# Run from the project folder (close SteamVR first):
#   powershell -ExecutionPolicy Bypass -File ".\scripts\06-build-and-register.ps1"
# To undo registration later:
#   & "C:\Program Files (x86)\Steam\steamapps\common\SteamVR\bin\win64\vrpathreg.exe" removedriver "<this folder>\driver\deoculus"
$ErrorActionPreference = 'Continue'
$root = (Split-Path $PSScriptRoot)
$src = Join-Path $root 'driver-src'
$bld = Join-Path $src 'build'
$drv = Join-Path $root 'driver\deoculus'

Write-Host "== Configuring (Visual Studio 2022, x64)"
cmake -S $src -B $bld -G "Visual Studio 17 2022" -A x64
if ($LASTEXITCODE) { throw "cmake configure failed" }
Write-Host "== Building"
cmake --build $bld --config Release 2>&1 | Tee-Object -FilePath (Join-Path (Split-Path $PSScriptRoot) 'logs\driver-build-log.txt')
if ($LASTEXITCODE) { throw "build failed" }

$dll = Join-Path $drv 'bin\win64\driver_deoculus.dll'
if (-not (Test-Path $dll)) { throw "DLL not found at $dll" }
Write-Host "== Built $dll"

$vrpathreg = 'C:\Program Files (x86)\Steam\steamapps\common\SteamVR\bin\win64\vrpathreg.exe'
Write-Host "== Registering driver folder with SteamVR"
& $vrpathreg adddriver $drv
& $vrpathreg show | Tee-Object -FilePath (Join-Path $root 'logs\vrpathreg-output.txt')
Write-Host "Done."
