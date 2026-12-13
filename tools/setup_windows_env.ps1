# SPDX-License-Identifier: CC-BY-NC-4.0
# Copyright (c) 2026 Savita Pawar <savitapawar0402@gmail.com>
# Author: Savita Pawar (SVPR94)
# Created: 2026
<#
.SYNOPSIS
    One-time Windows build environment for APX firmware (counterpart of
    tools/setup_ubuntu_env.sh). No administrator rights needed.

.DESCRIPTION
    Installs, each step skipped when already present:
      1. Python >= 3.12 (python.org per-user install when no suitable
         Python is found) and a project virtualenv in .venv\ with
         requirements.txt (pymavlink).
      2. CMake and Ninja (portable, into .tools\) unless suitable
         versions are already on PATH.
      3. The pinned Arm GNU Toolchain into platforms\stm32h7\toolchain\
         (platforms\stm32h7\setup_toolchain.ps1).
      4. With -WithZephyr: Git (portable, into .tools\ if git is not on
         PATH) and the Zephyr workspace (platforms\zephyr\setup_zephyr.ps1).
      5. .tools\env.ps1 / .tools\env.cmd that put everything on PATH for
         the current shell, and (unless -NoPersist) the tool directories
         on the user PATH so new terminals find them.
      6. With -WithSimulator: SITL + Gazebo Harmonic, which are Linux-only,
         in WSL2: installs WSL (admin, then one restart), imports an
         Ubuntu 22.04 distribution "APX-Ubuntu-22.04", runs the unchanged
         tools/setup_ubuntu_env.sh --with-gazebo in it and builds the "sitl"
         preset (tools\wsl\). Start it with tools\run_sitl_windows.cmd.
      7. With -NativeSimulator: SITL with the built-in physics (no Gazebo)
         as native Windows programs - for PCs where WSL2 cannot run, e.g. a
         Windows VM without nested virtualization. Installs a pinned
         MinGW-w64 GCC into .tools\mingw64 and builds build\sitl-windows
         (tools\windows\). Start it with tools\run_sitl_windows.cmd -Native.

    Everything lands inside the repository (all gitignored), found
    relative to this script, so nothing machine-specific is hard-coded.
    Safe to re-run.

.PARAMETER WithZephyr
    Also set up the Zephyr workspace for the hardware (.apj) firmware.
.PARAMETER WithSimulator
    Also set up SITL + Gazebo in WSL2 (Ubuntu 22.04).
.PARAMETER NativeSimulator
    Also build the native Windows SITL (built-in physics, no WSL/Gazebo).
.PARAMETER ToolchainOnly
    Only install the Arm toolchain.
.PARAMETER NoPersist
    Do not modify the user PATH; use .tools\env.ps1 in each shell instead.

.EXAMPLE
    tools\setup_windows_env.cmd
    tools\setup_windows_env.cmd -WithZephyr
    tools\setup_windows_env.cmd -WithSimulator
    tools\setup_windows_env.cmd -NativeSimulator
    powershell -ExecutionPolicy Bypass -File tools\setup_windows_env.ps1 -NoPersist
#>
[CmdletBinding()]
param(
    [switch]$WithZephyr,
    [switch]$WithSimulator,
    [switch]$NativeSimulator,
    [switch]$ToolchainOnly,
    [switch]$NoPersist
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version 3

# Pinned host tool versions (bump deliberately).
$PythonVersion = '3.12.10'      # Zephyr 4.4 needs Python >= 3.12
$CMakeVersion  = '3.31.10'      # project needs >= 3.22 (Ubuntu 22.04 ships 3.22)
$NinjaVersion  = '1.13.2'
$GitVersion    = '2.56.1.2'     # PortableGit, only when git is missing (Zephyr/west)
$GitTag        = 'v2.56.1.windows.2'
$MinCMake      = [version]'3.22'

$RepoRoot  = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$ToolsDir  = Join-Path $RepoRoot '.tools'
$CacheDir  = Join-Path $ToolsDir 'downloads'
$VenvDir   = Join-Path $RepoRoot '.venv'
$TcSetup   = Join-Path $RepoRoot 'platforms\stm32h7\setup_toolchain.ps1'
$TcEnv     = Join-Path $RepoRoot 'platforms\stm32h7\toolchain\env.ps1'
$ZephyrSetup = Join-Path $RepoRoot 'platforms\zephyr\setup_zephyr.ps1'

function Write-Log([string]$m)  { Write-Host "[APX setup] $m" -ForegroundColor Cyan }
function Write-Warn([string]$m) { Write-Host "[APX setup] WARNING: $m" -ForegroundColor Yellow }

function Invoke-Download([string]$url, [string]$dest) {
    if (Test-Path $dest) { return }
    New-Item -ItemType Directory -Force -Path (Split-Path $dest) | Out-Null
    $part = "$dest.part"
    $curl = Get-Command curl.exe -ErrorAction SilentlyContinue
    if ($curl) {
        & $curl.Source -fL --retry 3 --retry-delay 2 -o $part $url
        if ($LASTEXITCODE -ne 0) { throw "Download failed ($LASTEXITCODE): $url" }
    } else {
        [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
        $old = $ProgressPreference; $ProgressPreference = 'SilentlyContinue'
        try { Invoke-WebRequest -UseBasicParsing -Uri $url -OutFile $part } finally { $ProgressPreference = $old }
    }
    Move-Item -Force $part $dest
}

function Expand-Zip([string]$zip, [string]$dest) {
    New-Item -ItemType Directory -Force -Path $dest | Out-Null
    $tar = Get-Command tar.exe -ErrorAction SilentlyContinue
    if ($tar) {
        & $tar.Source -xf $zip -C $dest
        if ($LASTEXITCODE -ne 0) { throw "tar failed to extract $zip" }
    } else {
        Expand-Archive -Path $zip -DestinationPath $dest -Force
    }
}

function Get-ToolVersion([string]$exe, [string[]]$argv, [string]$pattern) {
    try {
        $out = & $exe @argv 2>$null | Out-String
        if ($LASTEXITCODE -eq 0 -and $out -match $pattern) { return [version]$Matches[1] }
    } catch { }
    return $null
}

# ------------------------------------------------------------------ Python
function Get-PythonVersion([string]$exe, [string[]]$prefix) {
    # The Microsoft Store "python.exe" alias is a stub that exits 9009, so
    # every candidate is actually run, not just located.
    try {
        $v = & $exe @prefix -c "import sys; print('%d.%d.%d' % sys.version_info[:3])" 2>$null
        if ($LASTEXITCODE -eq 0 -and $v -match '^\d+\.\d+\.\d+$') { return [version]$v }
    } catch { }
    return $null
}

function Find-Python([version]$min) {
    $cands = New-Object System.Collections.Generic.List[object]
    $py = Get-Command py.exe -ErrorAction SilentlyContinue
    if ($py) { foreach ($v in '-3.13', '-3.12', '-3') { $cands.Add(@($py.Source, @($v))) } }
    foreach ($n in 'python.exe', 'python3.exe') {
        foreach ($c in @(Get-Command $n -All -ErrorAction SilentlyContinue)) { $cands.Add(@($c.Source, @())) }
    }
    foreach ($hive in 'HKCU:', 'HKLM:') {
        $key = "$hive\Software\Python\PythonCore"
        if (Test-Path $key) {
            foreach ($k in Get-ChildItem $key -ErrorAction SilentlyContinue) {
                $ip = Join-Path $k.PSPath 'InstallPath'
                $exe = (Get-ItemProperty -Path $ip -ErrorAction SilentlyContinue).ExecutablePath
                if ($exe -and (Test-Path $exe)) { $cands.Add(@($exe, @())) }
            }
        }
    }
    foreach ($c in $cands) {
        $ver = Get-PythonVersion $c[0] $c[1]
        if ($ver -and $ver -ge $min) {
            # Resolve to the real interpreter path (py.exe is only a launcher).
            $real = & $c[0] @($c[1]) -c "import sys; print(sys.executable)"
            return @{ Exe = $real.Trim(); Version = $ver }
        }
    }
    return $null
}

function Install-Python {
    $arch = if ($env:PROCESSOR_ARCHITECTURE -eq 'ARM64') { 'arm64' } else { 'amd64' }
    $name = "python-$PythonVersion-$arch.exe"
    $inst = Join-Path $CacheDir $name
    Write-Log "Installing Python $PythonVersion for the current user (no admin)..."
    Invoke-Download "https://www.python.org/ftp/python/$PythonVersion/$name" $inst
    $p = Start-Process -FilePath $inst -Wait -PassThru -ArgumentList @(
        # PrependPath=1: user PATH, ahead of the Microsoft Store python stub.
        '/quiet', 'InstallAllUsers=0', 'PrependPath=1', 'Include_launcher=1',
        'InstallLauncherAllUsers=0', 'Include_test=0', 'Include_tcltk=1', 'Include_pip=1', 'Shortcuts=0')
    if ($p.ExitCode -ne 0) { throw "Python installer failed with exit code $($p.ExitCode)" }
}

# --------------------------------------------------------- CMake / Ninja / Git
function Get-ExistingToolDir($cmd) {
    # A tool found on PATH: return its directory when it is one of ours
    # (inside this repository) so the env files and user PATH keep it;
    # a system-wide install needs no entry.
    $d = Split-Path -Parent $cmd.Source
    if ($d.StartsWith($RepoRoot + '\', [StringComparison]::OrdinalIgnoreCase)) { return $d }
    return $null
}

function Initialize-CMake {
    $c = Get-Command cmake.exe -ErrorAction SilentlyContinue
    if ($c) {
        $v = Get-ToolVersion $c.Source @('--version') 'cmake version (\d+\.\d+(\.\d+)?)'
        if ($v -and $v -ge $MinCMake) { Write-Log "Using CMake $v from PATH."; return (Get-ExistingToolDir $c) }
    }
    $dir = Join-Path $ToolsDir "cmake-$CMakeVersion"
    if (-not (Test-Path (Join-Path $dir 'bin\cmake.exe'))) {
        $arch = if ($env:PROCESSOR_ARCHITECTURE -eq 'ARM64') { 'arm64' } else { 'x86_64' }
        $zipName = "cmake-$CMakeVersion-windows-$arch.zip"
        $zip = Join-Path $CacheDir $zipName
        Write-Log "Installing CMake $CMakeVersion into .tools\ ..."
        Invoke-Download "https://github.com/Kitware/CMake/releases/download/v$CMakeVersion/$zipName" $zip
        $tmp = Join-Path $ToolsDir '.cmake-extract'
        Remove-Item -Recurse -Force $tmp -ErrorAction SilentlyContinue
        Expand-Zip $zip $tmp
        Move-Item -Force (Get-ChildItem $tmp | Select-Object -First 1).FullName $dir
        Remove-Item -Recurse -Force $tmp -ErrorAction SilentlyContinue
    }
    return (Join-Path $dir 'bin')
}

function Initialize-Ninja {
    $n = Get-Command ninja.exe -ErrorAction SilentlyContinue
    if ($n) { Write-Log 'Using Ninja from PATH.'; return (Get-ExistingToolDir $n) }
    $dir = Join-Path $ToolsDir "ninja-$NinjaVersion"
    if (-not (Test-Path (Join-Path $dir 'ninja.exe'))) {
        $zipName = if ($env:PROCESSOR_ARCHITECTURE -eq 'ARM64') { 'ninja-winarm64.zip' } else { 'ninja-win.zip' }
        $zip = Join-Path $CacheDir "ninja-$NinjaVersion-$zipName"
        Write-Log "Installing Ninja $NinjaVersion into .tools\ ..."
        Invoke-Download "https://github.com/ninja-build/ninja/releases/download/v$NinjaVersion/$zipName" $zip
        Expand-Zip $zip $dir
    }
    return $dir
}

function Initialize-Git {
    $g = Get-Command git.exe -ErrorAction SilentlyContinue
    if ($g) { Write-Log 'Using Git from PATH.'; return (Get-ExistingToolDir $g) }
    $dir = Join-Path $ToolsDir 'git'
    if (-not (Test-Path (Join-Path $dir 'cmd\git.exe'))) {
        $name = "PortableGit-$GitVersion-64-bit.7z.exe"
        $sfx = Join-Path $CacheDir $name
        Write-Log "Installing portable Git $GitVersion into .tools\git ..."
        Invoke-Download "https://github.com/git-for-windows/git/releases/download/$GitTag/$name" $sfx
        $p = Start-Process -FilePath $sfx -Wait -PassThru -ArgumentList @("-o`"$dir`"", '-y')
        if ($p.ExitCode -ne 0) { throw "PortableGit extraction failed ($($p.ExitCode))" }
    }
    return (Join-Path $dir 'cmd')
}

# -------------------------------------------------------------- PATH helpers
function Add-SessionPath([string[]]$dirs) {
    $parts = @($env:PATH -split ';' | Where-Object { $_ })
    foreach ($d in ($dirs | Where-Object { $_ })) {
        if ($parts -notcontains $d) { $env:PATH = "$d;$env:PATH"; $parts = @($d) + $parts }
    }
}

function Set-UserPath([string[]]$dirs) {
    # Drop any earlier entries this script added for this repository (e.g.
    # an older CMake version), then append the current ones.
    $cur = [Environment]::GetEnvironmentVariable('Path', 'User')
    $keep = @(($cur -split ';') | Where-Object { $_ -and -not $_.StartsWith($RepoRoot + '\', [StringComparison]::OrdinalIgnoreCase) })
    $new = ($keep + @($dirs | Where-Object { $_ })) -join ';'
    if ($new -ne $cur) {
        [Environment]::SetEnvironmentVariable('Path', $new, 'User')
        Write-Log 'User PATH updated (new terminals pick it up).'
    }
}

function Write-EnvFiles([string[]]$relDirs) {
    # Paths relative to the repository root, resolved at activation time.
    $ps = @('# Generated by tools/setup_windows_env.ps1 - dot-source to build APX in this shell:',
            '#   . .tools\env.ps1',
            '$_apxRoot = Split-Path -Parent $PSScriptRoot')
    $cmd = @('@rem Generated by tools/setup_windows_env.ps1 - call to build APX in this shell:',
             '@rem   call .tools\env.cmd',
             '@set "_APX_ROOT=%~dp0.."')
    foreach ($r in $relDirs) {
        $ps  += "`$_d = Join-Path `$_apxRoot '$r'; if ((Test-Path `$_d) -and ((`$env:PATH -split ';') -notcontains `$_d)) { `$env:PATH = `"`$_d;`$env:PATH`" }"
        $cmd += "@if exist `"%_APX_ROOT%\$r`" set `"PATH=%_APX_ROOT%\$r;%PATH%`""
    }
    $ps  += @("`$_tc = Join-Path `$_apxRoot 'platforms\stm32h7\toolchain\env.ps1'; if (Test-Path `$_tc) { . `$_tc }",
              "if (Test-Path (Join-Path `$_apxRoot '.venv\Scripts\python.exe')) { `$env:VIRTUAL_ENV = Join-Path `$_apxRoot '.venv' }",
              'Remove-Variable _apxRoot, _d, _tc -ErrorAction SilentlyContinue')
    $cmd += @('@if exist "%_APX_ROOT%\platforms\stm32h7\toolchain\env.cmd" call "%_APX_ROOT%\platforms\stm32h7\toolchain\env.cmd"',
              '@if exist "%_APX_ROOT%\.venv\Scripts\python.exe" set "VIRTUAL_ENV=%_APX_ROOT%\.venv"',
              '@set "_APX_ROOT="')
    Set-Content -Encoding ASCII -Path (Join-Path $ToolsDir 'env.ps1') -Value $ps
    Set-Content -Encoding ASCII -Path (Join-Path $ToolsDir 'env.cmd') -Value $cmd
}

function Get-RelPath([string]$abs) {
    if (-not $abs) { return $null }
    return $abs.Substring($RepoRoot.Length).TrimStart('\')
}

# ====================================================================== main
New-Item -ItemType Directory -Force -Path $ToolsDir, $CacheDir | Out-Null
$sessionDirs = @()

if (-not $ToolchainOnly) {
    # ---- 1. Python + venv
    $minPy = [version]'3.12'
    $py = Find-Python $minPy
    if (-not $py) {
        Install-Python
        $py = Find-Python $minPy
        if (-not $py) { throw "Python $PythonVersion was installed but cannot be found. Open a new terminal and re-run." }
    }
    Write-Log "Using Python $($py.Version) [$($py.Exe)]"

    $venvPy = Join-Path $VenvDir 'Scripts\python.exe'
    if (-not (Test-Path $venvPy) -or -not (Get-PythonVersion $venvPy @())) {
        Write-Log "Creating Python virtualenv .venv\ ..."
        Remove-Item -Recurse -Force $VenvDir -ErrorAction SilentlyContinue
        & $py.Exe -m venv $VenvDir
        if ($LASTEXITCODE -ne 0) { throw 'python -m venv failed' }
    }
    & $venvPy -m pip install --quiet --upgrade pip
    $req = Join-Path $RepoRoot 'requirements.txt'
    if ((Test-Path $req) -and (Get-Item $req).Length -gt 0) {
        Write-Log 'Installing Python packages from requirements.txt into .venv ...'
        & $venvPy -m pip install --quiet -r $req
        if ($LASTEXITCODE -ne 0) { throw 'pip install -r requirements.txt failed' }
    }
    $sessionDirs += Join-Path $VenvDir 'Scripts'

    # ---- 2. CMake + Ninja
    $sessionDirs += Initialize-CMake
    $sessionDirs += Initialize-Ninja
}

# ---- 3. Arm toolchain
Write-Log 'Installing the pinned Arm GNU Toolchain (downloads ~280 MB the first time)...'
& $TcSetup
if (-not (Test-Path $TcEnv)) { throw "Toolchain setup did not create $TcEnv" }
. $TcEnv
$sessionDirs += $env:APX_ARM_TOOLCHAIN_BIN

# ---- 4. Zephyr
if ($WithZephyr) {
    $sessionDirs += Initialize-Git
}
$sessionDirs = @($sessionDirs | Where-Object { $_ })
Add-SessionPath $sessionDirs

# ---- 5. env files + persistent PATH
Write-EnvFiles @($sessionDirs | Where-Object { $_.StartsWith($RepoRoot + '\', [StringComparison]::OrdinalIgnoreCase) } |
                 Where-Object { $_ -ne $env:APX_ARM_TOOLCHAIN_BIN } | ForEach-Object { Get-RelPath $_ })
if (-not $NoPersist) {
    # The venv is not put on the user PATH (it would shadow every other
    # Python); .tools\env.ps1 activates it per shell.
    Set-UserPath @($sessionDirs | Where-Object { $_ -ne (Join-Path $VenvDir 'Scripts') })
    [Environment]::SetEnvironmentVariable('APX_ARM_TOOLCHAIN_BIN', $env:APX_ARM_TOOLCHAIN_BIN, 'User')
}

if ($WithZephyr) {
    Write-Log 'Setting up the Zephyr workspace (large download)...'
    & $ZephyrSetup
}

if ($WithSimulator) {
    . (Join-Path $PSScriptRoot 'wsl\apx_wsl.ps1')
    Write-Log 'Setting up SITL + Gazebo in WSL2 (Ubuntu 22.04)...'
    if (-not (Install-WslPlatform)) {
        Write-Warn 'Restart Windows, then re-run this command to continue the simulator setup.'
        exit 3010
    }
    Install-ApxWslDistro $CacheDir
    if ((Invoke-ApxWslSitl 'setup') -ne 0) { throw 'tools/setup_ubuntu_env.sh --with-gazebo failed inside WSL' }
    if ((Invoke-ApxWslSitl 'build') -ne 0) { throw 'SITL build failed inside WSL' }
    Write-Log "SITL built in WSL ($ApxWslDistro). Start it with:  tools\run_sitl_windows.cmd -FlightManager"
}

if ($NativeSimulator) {
    if ($ToolchainOnly) { throw '-NativeSimulator needs CMake/Ninja/Python; drop -ToolchainOnly.' }
    . (Join-Path $PSScriptRoot 'windows\apx_native_sitl.ps1')
    Write-Log 'Setting up the native Windows SITL (built-in physics)...'
    Install-ApxMinGW $CacheDir | Out-Null
    Build-ApxNativeSitl
    Write-Log 'Native SITL built. Start it with:  tools\run_sitl_windows.cmd -Native -FlightManager'
}

# ---- 8. verify
Write-Log 'Installed versions:'
& arm-none-eabi-gcc.exe --version | Select-Object -First 1
if (-not $ToolchainOnly) {
    & cmake.exe --version | Select-Object -First 1
    Write-Host "ninja $(& ninja.exe --version)"
    $venvPy = Join-Path $VenvDir 'Scripts\python.exe'
    & $venvPy -c "import sys, pymavlink; print('python', sys.version.split()[0], '| pymavlink', getattr(pymavlink, '__version__', 'installed'))"
    if ($LASTEXITCODE -ne 0) { Write-Warn 'pymavlink not importable (SITL tests need it).' }
}
Write-Log 'Done. In a new terminal (or after:  . .tools\env.ps1 ) build with e.g.'
Write-Host '    python tools\apx_build.py build stm32h7:apx_h743_v1'
if ($WithZephyr) { Write-Host '    python tools\apx_build.py build zephyr:cube_orange_plus' }
