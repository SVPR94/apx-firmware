# SPDX-License-Identifier: CC-BY-NC-4.0
# Copyright (c) 2026 Savita Pawar <savitapawar0402@gmail.com>
# Author: Savita Pawar (SVPR94)
# Created: 2026
<#
.SYNOPSIS
    Windows counterpart of setup_toolchain.sh: installs the pinned Arm GNU
    Toolchain (arm-none-eabi) into platforms/stm32h7/toolchain/<version>/.

.DESCRIPTION
    Same pinned version and the same on-disk layout as the Linux script
    (toolchain/<version>/bin/arm-none-eabi-gcc.exe), so
    toolchain-arm-none-eabi.cmake and tools/build_tools/env.py find it
    without any configuration. If the expected version is already
    extracted it is reused without re-downloading.

    Writes toolchain/env.ps1 and toolchain/env.cmd (relative to their own
    location, so the repository can be moved) that put arm-none-eabi-* on
    PATH and set APX_ARM_TOOLCHAIN_BIN.

    Set APX_TOOLCHAIN_DIR to install somewhere other than toolchain/.

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File platforms\stm32h7\setup_toolchain.ps1
    . platforms\stm32h7\toolchain\env.ps1
    arm-none-eabi-gcc --version
#>
[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version 3

# Pinned, not "always latest" - keep in step with setup_toolchain.sh.
$ApxArmToolchainVersion = '15.2.rel1'

$ScriptDir   = Split-Path -Parent $MyInvocation.MyCommand.Path
$InstallRoot = if ($env:APX_TOOLCHAIN_DIR) { $env:APX_TOOLCHAIN_DIR } else { Join-Path $ScriptDir 'toolchain' }
$VersionDir  = Join-Path $InstallRoot $ApxArmToolchainVersion

function Write-Log([string]$msg) { Write-Host "[setup_toolchain] $msg" -ForegroundColor Cyan }

function Find-CompilerDir {
    if (-not (Test-Path $VersionDir)) { return $null }
    $gcc = Get-ChildItem -Path $VersionDir -Filter 'arm-none-eabi-gcc.exe' -Recurse -Depth 2 -ErrorAction SilentlyContinue |
        Where-Object { $_.Directory.Name -eq 'bin' } | Select-Object -First 1
    if ($gcc) { return $gcc.Directory.Parent.FullName }
    return $null
}

function Get-HostTriplet {
    $arch = $env:PROCESSOR_ARCHITECTURE
    if ($env:PROCESSOR_ARCHITEW6432) { $arch = $env:PROCESSOR_ARCHITEW6432 }
    switch ($arch) {
        # Arm ships one Windows host build (x86_64); it also runs on
        # Windows-on-Arm through x64 emulation.
        'AMD64' { return 'mingw-w64-x86_64-arm-none-eabi' }
        'ARM64' { return 'mingw-w64-x86_64-arm-none-eabi' }
        default {
            throw "Unsupported Windows host architecture '$arch'. See https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads"
        }
    }
}

function Invoke-Download([string]$url, [string]$dest) {
    # curl.exe ships with Windows 10 1803+ and is much faster than
    # Invoke-WebRequest on Windows PowerShell 5.1.
    $curl = Get-Command curl.exe -ErrorAction SilentlyContinue
    if ($curl) {
        & $curl.Source -fL --retry 3 --retry-delay 2 -o $dest $url
        if ($LASTEXITCODE -ne 0) { throw "Download failed ($LASTEXITCODE): $url" }
    } else {
        [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
        $old = $ProgressPreference; $ProgressPreference = 'SilentlyContinue'
        try { Invoke-WebRequest -UseBasicParsing -Uri $url -OutFile $dest } finally { $ProgressPreference = $old }
    }
}

function Expand-ZipStripTop([string]$zip, [string]$dest) {
    # Extract and drop the archive's single top-level directory, like
    # tar --strip-components=1 in setup_toolchain.sh.
    $tmp = Join-Path $InstallRoot ('.extract-' + [guid]::NewGuid().ToString('N').Substring(0, 8))
    New-Item -ItemType Directory -Force -Path $tmp | Out-Null
    try {
        $tar = Get-Command tar.exe -ErrorAction SilentlyContinue
        if ($tar) {
            & $tar.Source -xf $zip -C $tmp
            if ($LASTEXITCODE -ne 0) { throw "tar failed to extract $zip" }
        } else {
            Expand-Archive -Path $zip -DestinationPath $tmp -Force
        }
        $top = @(Get-ChildItem -Path $tmp -Force)
        $src = if ($top.Count -eq 1 -and $top[0].PSIsContainer) { $top[0].FullName } else { $tmp }
        New-Item -ItemType Directory -Force -Path $dest | Out-Null
        Get-ChildItem -Path $src -Force | Move-Item -Destination $dest -Force
    } finally {
        Remove-Item -Recurse -Force -Path $tmp -ErrorAction SilentlyContinue
    }
}

$installedDir = Find-CompilerDir
if ($installedDir) {
    Write-Log "Arm GNU Toolchain $ApxArmToolchainVersion already installed at:"
    Write-Host "  $installedDir"
} else {
    $triplet = Get-HostTriplet
    $archive = "arm-gnu-toolchain-$ApxArmToolchainVersion-$triplet.zip"
    $url = "https://developer.arm.com/-/media/Files/downloads/gnu/$ApxArmToolchainVersion/binrel/$archive"
    Write-Log "Installing Arm GNU Toolchain $ApxArmToolchainVersion ($triplet)"
    Write-Log "Source: $url"

    New-Item -ItemType Directory -Force -Path $InstallRoot | Out-Null
    $tmpZip = Join-Path ([IO.Path]::GetTempPath()) $archive
    try {
        Invoke-Download $url $tmpZip
        Write-Log 'Extracting (this takes a minute)...'
        Expand-ZipStripTop $tmpZip $VersionDir
    } finally {
        Remove-Item -Force -Path $tmpZip -ErrorAction SilentlyContinue
    }
    $installedDir = Find-CompilerDir
    if (-not $installedDir) {
        throw "Extracted archive but couldn't find bin\arm-none-eabi-gcc.exe under $VersionDir - archive layout may have changed."
    }
}

$binDir = Join-Path $installedDir 'bin'
& (Join-Path $binDir 'arm-none-eabi-gcc.exe') --version | Out-Null
if ($LASTEXITCODE -ne 0) { throw "$binDir\arm-none-eabi-gcc.exe exists but failed to run - install looks broken." }

# Environment files, written relative to their own directory so nothing
# absolute is baked in.
$relBin = $binDir.Substring($InstallRoot.TrimEnd('\', '/').Length).TrimStart('\', '/')
Set-Content -Encoding ASCII -Path (Join-Path $InstallRoot 'env.ps1') -Value @"
# Generated by setup_toolchain.ps1 - dot-source this to put arm-none-eabi-* on PATH.
`$env:APX_ARM_TOOLCHAIN_BIN = Join-Path `$PSScriptRoot '$relBin'
if ((`$env:PATH -split ';') -notcontains `$env:APX_ARM_TOOLCHAIN_BIN) { `$env:PATH = "`$env:APX_ARM_TOOLCHAIN_BIN;`$env:PATH" }
"@
Set-Content -Encoding ASCII -Path (Join-Path $InstallRoot 'env.cmd') -Value @"
@rem Generated by setup_toolchain.ps1 - call this to put arm-none-eabi-* on PATH.
@set "APX_ARM_TOOLCHAIN_BIN=%~dp0$relBin"
@set "PATH=%~dp0$relBin;%PATH%"
"@

Write-Log 'Ready:'
& (Join-Path $binDir 'arm-none-eabi-gcc.exe') --version | Select-Object -First 1
Write-Log "Add it to this shell with:  . `"$(Join-Path $InstallRoot 'env.ps1')`""
