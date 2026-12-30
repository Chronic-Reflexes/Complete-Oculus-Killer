# de-oculus: capture what Meta's compositor (OVRServer) draws, using RenderDoc.
# Prerequisite: OVRServer_x64.exe was launched FROM RenderDoc (File > Launch Application).
# Run this from an ADMIN PowerShell:
#   powershell -ExecutionPolicy Bypass -File ".\scripts\23-capture-meta.ps1"
$ErrorActionPreference = 'Continue'
$src = Join-Path (Split-Path $PSScriptRoot) 'capture-src'
$bld = Join-Path $src 'build'
$out = Join-Path (Split-Path $PSScriptRoot) 'capture-tool'
cmake -S $src -B $bld -G "Visual Studio 17 2022" -A x64 | Out-Null
cmake --build $bld --config Release 2>&1 | Tee-Object -FilePath (Join-Path (Split-Path $PSScriptRoot) 'logs\capture-build-log.txt') | Select-String -Pattern "error" 
if ($LASTEXITCODE) { throw "build failed - see capture-build-log.txt" }
$proc = Get-Process OVRServer_x64 -ErrorAction SilentlyContinue | Select-Object -First 1
if (-not $proc) { throw "OVRServer_x64 is not running - launch it from RenderDoc first" }
Remove-Item (Join-Path $out 'capture-status.txt') -ErrorAction SilentlyContinue
& (Join-Path $out 'inject_capture.exe') $proc.Id (Join-Path $out 'capture_helper.dll')
Start-Sleep 1
Get-Content (Join-Path $out 'capture-status.txt') -ErrorAction SilentlyContinue
Write-Host ""
Write-Host "Now start the measurement tool in another window (measure\ovr_measure.exe, from the measure folder)."
Write-Host "When it says it is on pass 'grad_u', press Enter here to capture."
Read-Host "Press Enter to capture"
New-Item -ItemType File -Path (Join-Path $out 'capture.now') -Force | Out-Null
Start-Sleep 3
Get-Content (Join-Path $out 'capture-status.txt')
