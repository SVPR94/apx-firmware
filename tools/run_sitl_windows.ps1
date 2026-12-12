# SPDX-License-Identifier: CC-BY-NC-4.0
# Copyright (c) 2026 Savita Pawar <savitapawar0402@gmail.com>
# Author: Savita Pawar (SVPR94)
# Created: 2026
<#
.SYNOPSIS
    Run APX SITL with Gazebo from Windows (in WSL2), optionally together with
    APX Flight Manager. One-time setup: tools\setup_windows_env.cmd -WithSimulator

.DESCRIPTION
    Mirrors this checkout into the WSL distribution, rebuilds SITL
    incrementally and starts sitl/sim_vehicle.py there; the Gazebo window
    opens through WSLg. Stop with Ctrl+C. The ground station connects from
    Windows over TCP 127.0.0.1:5760 (WSL2 forwards localhost).

.PARAMETER Vehicle    quad_x, hex_x, octo_x, ... (sim_vehicle.py --vehicle)
.PARAMETER Sim        gazebo (default) or builtin (RK4 physics, no Gazebo)
.PARAMETER Headless   Gazebo server without its window (VMs without a GPU)
.PARAMETER FlightManager
    Also start APX Flight Manager. Its .exe is taken from -FlightManagerExe,
    then APX_FLIGHT_MANAGER_EXE, then a sibling apx-flight-manager checkout.
.PARAMETER SimArgs    Extra sim_vehicle.py arguments, e.g. -SimArgs '--wind','3,270,1'

.EXAMPLE
    tools\run_sitl_windows.cmd -FlightManager
    tools\run_sitl_windows.cmd -Vehicle quad_x -Sim builtin
#>
[CmdletBinding()]
param(
    [string]$Vehicle = 'hex_x',
    [ValidateSet('gazebo', 'builtin')][string]$Sim = 'gazebo',
    [switch]$Headless,
    [switch]$FlightManager,
    [string]$FlightManagerExe,
    [string[]]$SimArgs = @()
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version 3
. (Join-Path $PSScriptRoot 'wsl\apx_wsl.ps1')

if (-not (Test-WslReady) -or -not (Test-ApxWslDistro)) {
    throw "The WSL simulator is not set up yet. Run once:  tools\setup_windows_env.cmd -WithSimulator"
}

function Find-FlightManagerExe {
    $rel = 'apps\flight_manager\build\windows\x64\runner\Release\apx_flight_manager.exe'
    foreach ($c in @($FlightManagerExe, $env:APX_FLIGHT_MANAGER_EXE,
                     (Join-Path (Split-Path -Parent $ApxWslRepoRoot) "apx-flight-manager\$rel"))) {
        if ($c -and (Test-Path $c)) { return (Resolve-Path $c).Path }
    }
    return $null
}

if ($FlightManager) {
    $exe = Find-FlightManagerExe
    if ($exe) {
        Write-WslLog "Starting APX Flight Manager: $exe"
        Write-WslLog 'In Flight Manager: Connect > TCP > 127.0.0.1 : 5760 > Connect'
        Start-Process -FilePath $exe -WorkingDirectory (Split-Path $exe)
    } else {
        Write-Warning ('APX Flight Manager .exe not found. Build it with apx-flight-manager\tool\setup_windows_env.cmd -Build, ' +
                       'or pass -FlightManagerExe / set APX_FLIGHT_MANAGER_EXE.')
    }
}

$argv = @('--vehicle', $Vehicle, '--sim', $Sim) + $SimArgs
if ($Headless) { $argv += '--headless' }
exit (Invoke-ApxWslSitl 'run' $argv)
