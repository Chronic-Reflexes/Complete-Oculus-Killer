# de-oculus step 10: build and run the lens measurement tool (needs the Meta Horizon
# Link app running with the Rift S detected; SteamVR must be closed).
#   powershell -ExecutionPolicy Bypass -File ".\10-measure-lens.ps1"
$ErrorActionPreference = 'Stop'
$src = Join-Path $PSScriptRoot 'measure-src'
$bld = Join-Path $src 'build'
cmake -S $src -B $bld -G "Visual Studio 17 2022" -A x64
if ($LASTEXITCODE) { throw "cmake configure failed" }
cmake --build $bld --config Release
if ($LASTEXITCODE) { throw "build failed" }
$exe = Join-Path $PSScriptRoot 'measure\ovr_measure.exe'
Push-Location (Join-Path $PSScriptRoot 'measure')
try { & $exe 2>&1 | Tee-Object -FilePath (Join-Path $PSScriptRoot 'measure\measure-log.txt') } finally { Pop-Location }
