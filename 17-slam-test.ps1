# de-oculus: test basalt.dll outside SteamVR (shows Basalt's own error messages).
#   powershell -ExecutionPolicy Bypass -File ".\17-slam-test.ps1"
$ErrorActionPreference = 'Continue'
$src = Join-Path $PSScriptRoot 'slam-test-src'
$bld = Join-Path $src 'build'
cmake -S $src -B $bld -G "Visual Studio 17 2022" -A x64
if ($LASTEXITCODE) { throw "cmake configure failed" }
cmake --build $bld --config Release 2>&1 | Tee-Object -FilePath (Join-Path $PSScriptRoot 'slam-test-build-log.txt')
if ($LASTEXITCODE) { throw "build failed" }
$root = Join-Path $PSScriptRoot 'driver\deoculus'
$log = Join-Path $PSScriptRoot 'slam-test-log.txt'
& (Join-Path $src 'out\slam_test.exe') $root 2 *>&1 | Tee-Object -FilePath $log
Write-Host "exit code: $LASTEXITCODE  (log: $log)"
