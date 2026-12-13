# SPDX-License-Identifier: CC-BY-NC-4.0
# Copyright (c) 2026 Savita Pawar <savitapawar0402@gmail.com>
# Author: Savita Pawar (SVPR94)
# Created: 2026
<#
    Native Windows SITL (built-in RK4 physics, no Gazebo): helpers shared by
    tools\setup_windows_env.ps1 (-NativeSimulator) and tools\run_sitl_windows.ps1.
    Dot-source this file. Works on machines where WSL2 cannot run (e.g. a
    Windows VM without nested virtualization).

    Compiler: a pinned WinLibs MinGW-w64 GCC (UCRT, posix threads) unpacked
    into .tools\mingw64. The SITL is built into build\sitl-windows with the
    same CMake/Ninja as the firmware; executables are linked statically.
#>

$ApxNativeRepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$ApxMinGWDir       = Join-Path $ApxNativeRepoRoot '.tools\mingw64'
$ApxNativeBuildDir = Join-Path $ApxNativeRepoRoot 'build\sitl-windows'

# Pinned compiler (bump deliberately; update the hash with it).
$ApxMinGWRelease = '16.2.0posix-23.1.3-14.0.0-ucrt-r3'
$ApxMinGWZip     = 'winlibs-x86_64-posix-seh-gcc-16.2.0-mingw-w64ucrt-14.0.0-r3.zip'
$ApxMinGWSha256  = '3c69305081e4a647144339a936244fcf7d3d9e558319e1ad7be2cd2886d4b6a1'

function Write-NativeLog([string]$m) { Write-Host "[APX SITL] $m" -ForegroundColor Cyan }

function Get-ApxMinGWBin {
    $bin = Join-Path $ApxMinGWDir 'bin'
    if (Test-Path (Join-Path $bin 'g++.exe')) { return $bin }
    return $null
}

function Install-ApxMinGW([string]$cacheDir) {
    $bin = Get-ApxMinGWBin
    if ($bin) { Write-NativeLog 'MinGW-w64 GCC already installed in .tools\mingw64.'; return $bin }
    if ($env:PROCESSOR_ARCHITECTURE -ne 'AMD64') { throw 'The native SITL compiler download is x86_64 only.' }
    New-Item -ItemType Directory -Force -Path $cacheDir | Out-Null
    $zip = Join-Path $cacheDir $ApxMinGWZip
    if (-not (Test-Path $zip)) {
        Write-NativeLog "Downloading MinGW-w64 GCC ($ApxMinGWRelease, ~260 MB)..."
        $url = "https://github.com/brechtsanders/winlibs_mingw/releases/download/$ApxMinGWRelease/$ApxMinGWZip"
        & curl.exe -fL --retry 3 --retry-delay 2 -o "$zip.part" $url
        if ($LASTEXITCODE -ne 0) { throw "Download failed ($LASTEXITCODE): $url" }
        Move-Item -Force "$zip.part" $zip
    }
    $hash = (Get-FileHash -Algorithm SHA256 $zip).Hash.ToLowerInvariant()
    if ($hash -ne $ApxMinGWSha256) {
        Remove-Item -Force $zip
        throw "MinGW archive checksum mismatch ($hash); download removed, re-run to retry."
    }
    Write-NativeLog 'Extracting MinGW-w64 into .tools\mingw64 ...'
    $tools = Split-Path $ApxMinGWDir
    $tmp = Join-Path $tools '.mingw-extract'
    Remove-Item -Recurse -Force $tmp -ErrorAction SilentlyContinue
    New-Item -ItemType Directory -Force -Path $tmp | Out-Null
    & tar.exe -xf $zip -C $tmp
    if ($LASTEXITCODE -ne 0) { throw "tar failed to extract $zip" }
    Move-Item -Force (Join-Path $tmp 'mingw64') $ApxMinGWDir
    Remove-Item -Recurse -Force $tmp -ErrorAction SilentlyContinue
    return (Get-ApxMinGWBin)
}

function Get-ApxNativeSitlExe {
    $exe = Join-Path $ApxNativeBuildDir 'main\apx_sitl.exe'
    if (Test-Path $exe) { return $exe }
    return $null
}

function Build-ApxNativeSitl {
    # Configures on first use, then builds incrementally. CMake and Ninja come
    # from PATH (.tools\env.ps1); MinGW's bin is appended, not prepended, so its
    # bundled cmake.exe does not replace the project's pinned one.
    $bin = Get-ApxMinGWBin
    if (-not $bin) { throw 'MinGW-w64 is not installed. Run once:  tools\setup_windows_env.cmd -NativeSimulator' }
    $envFile = Join-Path $ApxNativeRepoRoot '.tools\env.ps1'
    if (Test-Path $envFile) { . $envFile }
    if (($env:PATH -split ';') -notcontains $bin) { $env:PATH = "$env:PATH;$bin" }
    foreach ($t in 'cmake.exe', 'ninja.exe') {
        if (-not (Get-Command $t -ErrorAction SilentlyContinue)) { throw "$t not found. Run once:  tools\setup_windows_env.cmd" }
    }
    $gcc = (Join-Path $bin 'gcc.exe') -replace '\\', '/'
    $gxx = (Join-Path $bin 'g++.exe') -replace '\\', '/'
    if (-not (Test-Path (Join-Path $ApxNativeBuildDir 'CMakeCache.txt'))) {
        Write-NativeLog 'Configuring native SITL (build\sitl-windows)...'
        & cmake.exe -S $ApxNativeRepoRoot -B $ApxNativeBuildDir -G Ninja `
            "-DCMAKE_C_COMPILER=$gcc" "-DCMAKE_CXX_COMPILER=$gxx" `
            '-DAPX_BOARD=sitl' '-DCMAKE_BUILD_TYPE=RelWithDebInfo'
        if ($LASTEXITCODE -ne 0) { throw 'CMake configure of the native SITL failed' }
    }
    Write-NativeLog 'Building native SITL...'
    & cmake.exe --build $ApxNativeBuildDir --target apx_sitl apx_sim_physics_runner
    if ($LASTEXITCODE -ne 0) { throw 'Native SITL build failed' }
    if (-not (Get-ApxNativeSitlExe)) { throw "Build finished but $ApxNativeBuildDir\main\apx_sitl.exe is missing" }
}

function Invoke-ApxNativeSitl([string[]]$simArgs) {
    # Runs sitl/sim_vehicle.py in the foreground (Ctrl+C stops everything).
    $py = Join-Path $ApxNativeRepoRoot '.venv\Scripts\python.exe'
    if (-not (Test-Path $py)) { throw 'Python virtualenv missing. Run once:  tools\setup_windows_env.cmd' }
    $env:PYTHONIOENCODING = 'utf-8'
    & $py -u (Join-Path $ApxNativeRepoRoot 'sitl\sim_vehicle.py') '--build-dir' $ApxNativeBuildDir @simArgs
    return $LASTEXITCODE
}
