# de-oculus: build Basalt (Monado's fork) as basalt.dll with the VIT tracking API, on Windows.
# Follows basalt\doc\monado\Windows.md (clang + vcpkg + the fork's Windows patches) with the
# 'library' preset, plus an export list so the DLL exposes the VIT functions.
#
#   powershell -ExecutionPolicy Bypass -File ".\scripts\15-build-basalt.ps1"
#
# First run downloads and builds OpenCV, TBB, fmt, Eigen and cereal through vcpkg:
# expect 30-60+ minutes. Everything is logged to basalt-build-log.txt.
param([string]$Vcpkg = "E:\vcpkg")
# native tools (git, cmake) print warnings on stderr; check exit codes explicitly instead
$ErrorActionPreference = 'Continue'
$root = (Split-Path $PSScriptRoot)
Start-Transcript -Path (Join-Path $root 'logs\basalt-build-log.txt') -Force | Out-Null
try {
    # ---- 1. tools ------------------------------------------------------------------
    $clang = "C:\Program Files\LLVM\bin\clang++.exe"
    if (-not (Test-Path $clang)) {
        throw "LLVM/clang not found. Install it with:  winget install -e --id LLVM.LLVM   then run this script again."
    }
    & $clang --version | Select-Object -First 1
    foreach ($t in 'git', 'cmake', 'ninja') { if (-not (Get-Command $t -ErrorAction SilentlyContinue)) { throw "$t not found on PATH" } }

    # Visual Studio developer environment (Windows SDK, link.exe, rc.exe) for x64
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
    $vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    if (-not $vs) { throw "Visual Studio with C++ tools not found" }
    Write-Host "Using Visual Studio at $vs"
    Import-Module (Join-Path $vs 'Common7\Tools\Microsoft.VisualStudio.DevShell.dll')
    Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64' | Out-Null
    $rc = (Get-Command rc.exe -ErrorAction SilentlyContinue).Source
    if (-not $rc) { throw "rc.exe (Windows SDK) not found in the VS environment" }
    Write-Host "rc.exe: $rc"

    # ---- 2. vcpkg ------------------------------------------------------------------
    if (-not (Test-Path (Join-Path $Vcpkg 'vcpkg.exe'))) {
        if (-not (Test-Path $Vcpkg)) { git clone https://github.com/microsoft/vcpkg.git $Vcpkg }
        & (Join-Path $Vcpkg 'bootstrap-vcpkg.bat') -disableMetrics
    }
    Write-Host "vcpkg: $Vcpkg"

    # ---- Basalt's source: Monado's fork at the version this project uses, + our changes (first time only)
    if (-not (Test-Path (Join-Path $root 'basalt\CMakeLists.txt'))) {
        git -c core.autocrlf=false clone --config core.autocrlf=false https://gitlab.freedesktop.org/mateosss/basalt.git (Join-Path $root 'basalt')
        if ($LASTEXITCODE) { throw "could not download Basalt" }
        Push-Location (Join-Path $root 'basalt')
        try {
            git checkout -q df6e970c8da7636eb401a09e3317fbeaaf829b9a
            if ($LASTEXITCODE) { throw "Basalt version not found" }
            git -c core.autocrlf=false submodule update --init --recursive
            if ($LASTEXITCODE) { throw "could not download Basalt's libraries" }
            git apply --whitespace=nowarn (Join-Path $root 'basalt-win\basalt-deoculus.patch')
            if ($LASTEXITCODE) { throw "our Basalt changes do not apply" }
        } finally { Pop-Location }
    }

    # ---- 3. a path without spaces (some build steps break on 'custom apps') ----------
    $drive = 'B:'
    if (Test-Path "$drive\") { subst $drive /D | Out-Null }
    subst $drive $root
    $src = "$drive\basalt"

    # ---- 4. Windows patches from the fork + our DLL export list ---------------------
    Push-Location $src
    function Apply-Patch($dir, $patch) {
        $extra = @()
        if ($dir) { $extra += "--directory=$dir" }
        git apply --check --ignore-whitespace @extra $patch 2>$null
        if ($LASTEXITCODE -eq 0) { git apply --ignore-whitespace @extra $patch; Write-Host "applied $patch" }
        else {
            git apply --check --reverse --ignore-whitespace @extra $patch 2>$null
            if ($LASTEXITCODE -eq 0) { Write-Host "already applied: $patch" } else { throw "patch does not apply: $patch" }
        }
    }
    Apply-Patch 'thirdparty/basalt-headers/' 'scripts/windows-patches/basalt-headers.patch'
    Apply-Patch 'thirdparty/opengv/' 'scripts/windows-patches/opengv.patch'
    Apply-Patch 'thirdparty/ros/ros_comm' 'scripts/windows-patches/ros_comm.patch'
    # The fork's basalt.patch is out of date (dataset_io.cpp gained rosbag2; sophus_utils.hpp moved to
    # basalt-headers, covered by basalt-headers.patch). Do its remaining edit directly: leave the ROS1
    # .bag dataset reader out on Windows. Works with CRLF or LF line endings.
    $dio = 'src\io\dataset_io.cpp'
    $t = [IO.File]::ReadAllText((Resolve-Path $dio))
    if ($t -notmatch 'ROS1 bag reader is not supported on Windows') {
        $t = [regex]::Replace($t, '(#include <basalt/io/dataset_io_rosbag\.h>)(\r?\n)', "#ifndef _WIN32 // ROS1 bag reader is not supported on Windows`$2`$1`$2#endif`$2", 1)
        $t = [regex]::Replace($t, '(\r?\n)(  \} else if \(dataset_type == "bag"\) \{\r?\n    return DatasetIoInterfacePtr\(new RosbagIO\);)', "`$1#ifndef _WIN32`$1`$2`$1#endif", 1)
        [IO.File]::WriteAllText((Resolve-Path $dio), $t)
        Write-Host "edited $dio (ROS1 bag reader off on Windows)"
    } else { Write-Host "already edited: $dio" }
    Copy-Item (Join-Path $root 'basalt-win\vit_exports.def') 'src\vit\vit_exports.def' -Force
    $cm = Get-Content 'CMakeLists.txt' -Raw
    if ($cm -notmatch 'vit_exports\.def') {
        Add-Content 'CMakeLists.txt' "`n# de-oculus: export the VIT API from basalt.dll on Windows`nif(WIN32)`n  target_sources(basalt PRIVATE `${CMAKE_CURRENT_SOURCE_DIR}/src/vit/vit_exports.def)`nendif()`n"
        Write-Host "added VIT export list to CMakeLists.txt"
    }

    # ---- 5. configure + build -------------------------------------------------------
    $tc = (Join-Path $Vcpkg 'scripts\buildsystems\vcpkg.cmake') -replace '\\', '/'
    cmake --preset library `
        -DCMAKE_C_COMPILER="C:/Program Files/LLVM/bin/clang.exe" `
        -DCMAKE_CXX_COMPILER="C:/Program Files/LLVM/bin/clang++.exe" `
        -DCMAKE_RC_COMPILER="$($rc -replace '\\','/')" `
        -DCMAKE_TOOLCHAIN_FILE="$tc" `
        -DVCPKG_TARGET_TRIPLET=x64-windows `
        -DCXX_MARCH=x86-64-v3 `
        -DBASALT_BUILD_VISUALIZATION=OFF `
        -DBASALT_ENABLE_ROSBAG2=OFF `
        -DSKIP_PERFORMANCE_COMPARISON=ON `
        -DBUILD_SANDBOX=OFF `
        -DBUILD_DOC=OFF 2>&1 | ForEach-Object { "$_" } | Tee-Object -FilePath (Join-Path $root 'logs\basalt-configure-log.txt')
    if ($LASTEXITCODE) { throw "cmake configure failed (see basalt-configure-log.txt)" }
    cmake --build build -- -k 0 2>&1 | ForEach-Object { "$_" } | Tee-Object -FilePath (Join-Path $root 'logs\basalt-compile-log.txt')
    if ($LASTEXITCODE) { throw "build failed (see basalt-compile-log.txt)" }

    # ---- 6. collect basalt.dll + its runtime DLLs next to the driver ---------------
    $out = Join-Path $root 'driver\deoculus\bin\win64'
    $dll = Get-ChildItem build -Recurse -Filter '*basalt*.dll' | Select-Object -First 1
    if (-not $dll) { throw "built, but no basalt DLL found under build\" }
    Copy-Item $dll.FullName (Join-Path $out 'basalt.dll') -Force
    Get-ChildItem build -Recurse -Filter '*.dll' | Where-Object { $_.Name -notmatch 'basalt' } | ForEach-Object { Copy-Item $_.FullName $out -Force }
    Write-Host "OK: basalt.dll + dependencies copied to $out"
    dumpbin /exports (Join-Path $out 'basalt.dll') | Select-String 'vit_' | Select-Object -First 25
    Pop-Location
}
finally {
    if (Test-Path 'B:\') { Set-Location $root; subst B: /D | Out-Null }
    Stop-Transcript | Out-Null
}
