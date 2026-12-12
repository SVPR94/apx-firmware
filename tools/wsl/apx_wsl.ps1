# SPDX-License-Identifier: CC-BY-NC-4.0
# Copyright (c) 2026 Savita Pawar <savitapawar0402@gmail.com>
# Author: Savita Pawar (SVPR94)
# Created: 2026
# WSL2 helpers for running APX SITL + Gazebo from Windows. Dot-sourced by
# tools/setup_windows_env.ps1 (-WithSimulator) and tools/run_sitl_windows.ps1.
#
# The simulator runs in a dedicated WSL2 distribution imported from the
# official Ubuntu 22.04 WSL image (the release the Linux flow is tested on),
# so it never touches a distro you already use. Its disk lives under
# %LOCALAPPDATA%\APX\wsl\. Override the name with APX_WSL_DISTRO.

$ApxWslDistro   = if ($env:APX_WSL_DISTRO) { $env:APX_WSL_DISTRO } else { 'APX-Ubuntu-22.04' }
$ApxWslUser     = 'apx'
$ApxWslImageUrl = 'https://cloud-images.ubuntu.com/wsl/jammy/current'
$ApxWslImage    = 'ubuntu-jammy-wsl-amd64-ubuntu22.04lts.rootfs.tar.gz'
$ApxWslRepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path

function Write-WslLog([string]$m) { Write-Host "[APX WSL] $m" -ForegroundColor Cyan }

function Invoke-Wsl {
    # wsl.exe writes UTF-16 unless WSL_UTF8 is set; strip stray NULs too.
    $old = $env:WSL_UTF8; $env:WSL_UTF8 = '1'
    try {
        $out = & wsl.exe @args 2>&1 | ForEach-Object { "$_" -replace "`0", '' }
        return @{ Code = $LASTEXITCODE; Out = ($out -join "`n") }
    } finally { $env:WSL_UTF8 = $old }
}

function Test-WslReady {
    if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) { return $false }
    return ((Invoke-Wsl --status).Code -eq 0)
}

function Test-ApxWslDistro {
    $r = Invoke-Wsl --list --quiet
    if ($r.Code -ne 0) { return $false }
    return @($r.Out -split "`n" | ForEach-Object { $_.Trim() }) -contains $ApxWslDistro
}

function Assert-NestedVirtualization {
    # Only meaningful before WSL is enabled: once Windows runs its own
    # hypervisor it hides VT-x from this query even on real hardware.
    $cs = Get-CimInstance Win32_ComputerSystem
    $cpu = Get-CimInstance Win32_Processor | Select-Object -First 1
    if ($cs.Manufacturer -match 'innotek' -and -not $cpu.VMMonitorModeExtensions) {
        throw ("This Windows runs in VirtualBox without nested virtualization, which WSL2 needs.`n" +
               "  Power off this VM, then on the host run:  VBoxManage modifyvm `"<VM name>`" --nested-hw-virt on`n" +
               "  (or VirtualBox > Settings > System > Processor > Enable Nested VT-x/AMD-V), start it and re-run.")
    }
}

function Install-WslPlatform {
    if (Test-WslReady) { Write-WslLog 'WSL is installed.'; return $true }
    Assert-NestedVirtualization
    Write-WslLog 'Installing WSL (Windows features + WSL package): approve the Windows administrator prompt.'
    try {
        $p = Start-Process -FilePath (Join-Path ([Environment]::SystemDirectory) 'wsl.exe') -Verb RunAs -Wait -PassThru `
            -ArgumentList @('--install', '--no-distribution', '--web-download')
    } catch {
        throw 'Installing WSL was not approved (the Windows prompt was cancelled). Re-run to be asked again.'
    }
    $rc = $p.ExitCode
    if ($rc -ne 0 -and $rc -ne 3010) { throw "wsl --install failed (exit $rc)" }
    if (Test-WslReady) { return $true }
    Write-WslLog 'WSL was installed. Restart Windows, then run the same command again to continue.'
    return $false
}

function Install-ApxWslDistro([string]$cacheDir) {
    if (Test-ApxWslDistro) { Write-WslLog "WSL distribution $ApxWslDistro exists."; return }
    New-Item -ItemType Directory -Force -Path $cacheDir | Out-Null
    $tar = Join-Path $cacheDir $ApxWslImage
    # Served as application/octet-stream, so fetch it as text with curl.
    $sums = (& curl.exe -fsSL "$ApxWslImageUrl/SHA256SUMS") -join "`n"
    if ($LASTEXITCODE -ne 0) { throw "Cannot download $ApxWslImageUrl/SHA256SUMS" }
    $line = @($sums -split "`n" | Where-Object { $_ -match [regex]::Escape($ApxWslImage) })[0]
    if (-not $line) { throw "$ApxWslImage is not listed in $ApxWslImageUrl/SHA256SUMS" }
    $want = ($line -split '\s+')[0].ToLowerInvariant()
    if (-not ((Test-Path $tar) -and (Get-FileHash -Algorithm SHA256 $tar).Hash.ToLowerInvariant() -eq $want)) {
        Write-WslLog 'Downloading the Ubuntu 22.04 WSL image (~350 MB)...'
        Remove-Item -Force $tar -ErrorAction SilentlyContinue
        & curl.exe -fL --retry 3 -o $tar "$ApxWslImageUrl/$ApxWslImage"
        if ($LASTEXITCODE -ne 0) { throw 'Ubuntu image download failed' }
        if ((Get-FileHash -Algorithm SHA256 $tar).Hash.ToLowerInvariant() -ne $want) {
            Remove-Item -Force $tar; throw 'Ubuntu image checksum mismatch; download removed, re-run to retry.'
        }
    }
    $dir = Join-Path $env:LOCALAPPDATA "APX\wsl\$ApxWslDistro"
    New-Item -ItemType Directory -Force -Path $dir | Out-Null
    Write-WslLog "Importing $ApxWslDistro into $dir ..."
    $r = Invoke-Wsl --import $ApxWslDistro $dir $tar --version 2
    if ($r.Code -ne 0) {
        if ($r.Out -match 'HCS_E_HYPERV_NOT_INSTALLED|0x80370102|virtualization') {
            throw "WSL2 cannot start a VM on this PC: enable virtualization (VT-x/AMD-V) in the BIOS, or nested VT-x if Windows itself is a VM.`n$($r.Out)"
        }
        throw "wsl --import failed:`n$($r.Out)"
    }

    # A normal user with passwordless sudo (setup_ubuntu_env.sh uses sudo
    # for apt), made the default login of this distribution.
    Write-WslLog "Creating user '$ApxWslUser' (passwordless sudo) ..."
    $provision = @(
        "id -u $ApxWslUser >/dev/null 2>&1 || useradd -m -s /bin/bash -G sudo $ApxWslUser",
        "echo '$ApxWslUser ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/90-apx && chmod 440 /etc/sudoers.d/90-apx",
        "printf '[user]\ndefault=$ApxWslUser\n' > /etc/wsl.conf"
    ) -join ' && '
    # '--' quoted: Windows PowerShell would otherwise consume it.
    $r = Invoke-Wsl -d $ApxWslDistro -u root '--' bash -c $provision
    if ($r.Code -ne 0) { throw "Provisioning $ApxWslDistro failed:`n$($r.Out)" }
    Invoke-Wsl --terminate $ApxWslDistro | Out-Null
}

function ConvertTo-WslPath([string]$winPath) {
    $full = (Resolve-Path $winPath).Path
    if ($full -notmatch '^([A-Za-z]):\\(.*)$') { throw "Not a drive path: $full" }
    return '/mnt/' + $Matches[1].ToLowerInvariant() + '/' + ($Matches[2] -replace '\\', '/')
}

function Invoke-ApxWslSitl([string]$command, [string[]]$simArgs = @()) {
    # Runs tools/wsl/sitl_wsl.sh from the Windows checkout inside the distro.
    # The script is piped through sed so a CRLF checkout still runs.
    $src = ConvertTo-WslPath $ApxWslRepoRoot
    if ($src -match "'") { throw "Repository path must not contain a single quote: $src" }
    $quoted = @($simArgs | ForEach-Object { "'" + ($_ -replace "'", "'\''") + "'" }) -join ' '
    $bash = "sed 's/\r`$//' '$src/tools/wsl/sitl_wsl.sh' | bash -s -- '$src' $command $quoted"
    # Interactive (inherits this console) so progress and Ctrl+C pass through.
    # Out-Host: stream to the console instead of into this function's return value.
    & wsl.exe -d $ApxWslDistro -u $ApxWslUser --cd '~' '--' bash -lc $bash | Out-Host
    return $LASTEXITCODE
}
