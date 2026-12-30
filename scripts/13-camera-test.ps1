# de-oculus phase 1: build and run the Rift S camera capture test.
# Run with SteamVR + the de-oculus driver running (that is what switches the cameras on).
#   powershell -ExecutionPolicy Bypass -File ".\scripts\13-camera-test.ps1"
$ErrorActionPreference = 'Stop'
$src = Join-Path (Split-Path $PSScriptRoot) 'camera-src'
$bld = Join-Path $src 'build'
cmake -S $src -B $bld -G "Visual Studio 17 2022" -A x64
if ($LASTEXITCODE) { throw "cmake configure failed" }
cmake --build $bld --config Release
if ($LASTEXITCODE) { throw "build failed" }
Push-Location (Join-Path (Split-Path $PSScriptRoot) 'camera')
try { & .\rifts_camera.exe 5 2>&1 | Tee-Object -FilePath (Join-Path (Split-Path $PSScriptRoot) 'camera\camera-log.txt') } finally { Pop-Location }
