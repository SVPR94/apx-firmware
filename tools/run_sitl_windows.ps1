# SPDX-License-Identifier: CC-BY-NC-4.0
# Copyright (c) 2026 Savita Pawar <savitapawar0402@gmail.com>
# Author: Savita Pawar (SVPR94)
# Created: 2026
<#
.SYNOPSIS
    Run APX SITL from Windows, optionally together with APX Flight Manager.
    Two back ends:
      - WSL2 (Gazebo or built-in physics). Setup: tools\setup_windows_env.cmd -WithSimulator
      - Native Windows (built-in physics only). Setup: tools\setup_windows_env.cmd -NativeSimulator
    Without -Native, WSL2 is used when it is set up, otherwise the native build.

.DESCRIPTION
    Mirrors this checkout into the WSL distribution, rebuilds SITL
    incrementally and starts sitl/sim_vehicle.py there; the Gazebo window
    opens through WSLg. Stop with Ctrl+C. The ground station connects from
    Windows over TCP 127.0.0.1:5760 (WSL2 forwards localhost).
    The native back end rebuilds build\sitl-windows incrementally and runs
    the same sim_vehicle.py with the Windows Python virtualenv.

.PARAMETER Vehicle    quad_x, hex_x, octo_x, ... (sim_vehicle.py --vehicle)
.PARAMETER Sim        gazebo (default) or builtin (RK4 physics, no Gazebo)
.PARAMETER Headless   Gazebo server without its window (VMs without a GPU)
.PARAMETER Native     Run the native Windows SITL (implies -Sim builtin)
.PARAMETER FlightManager
    Also start APX Flight Manager. Its .exe is taken from -FlightManagerExe,
    then APX_FLIGHT_MANAGER_EXE, then a sibling apx-flight-manager checkout.
.PARAMETER SimArgs    Extra sim_vehicle.py arguments, e.g. -SimArgs '--wind','3,270,1'

.EXAMPLE
    tools\run_sitl_windows.cmd -FlightManager
    tools\run_sitl_windows.cmd -Vehicle quad_x -Sim builtin
    tools\run_sitl_windows.cmd -Native -FlightManager
#>
[CmdletBinding()]
param(
    [string]$Vehicle = 'hex_x',
    [ValidateSet('gazebo', 'builtin')][string]$Sim = 'gazebo',
    [switch]$Headless,
    [switch]$Native,
    [switch]$FlightManager,
    [string]$FlightManagerExe,
    [string[]]$SimArgs = @()
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version 3
. (Join-Path $PSScriptRoot 'wsl\apx_wsl.ps1')
. (Join-Path $PSScriptRoot 'windows\apx_native_sitl.ps1')

if (-not $Native) {
    $wslOk = (Test-WslReady) -and (Test-ApxWslDistro)
    if (-not $wslOk) {
        if (-not (Get-ApxMinGWBin)) {
            throw ("No simulator is set up yet. Run once one of:`n" +
                   "  tools\setup_windows_env.cmd -WithSimulator     (WSL2 + Gazebo)`n" +
                   "  tools\setup_windows_env.cmd -NativeSimulator   (native, built-in physics)")
        }
        Write-NativeLog 'WSL simulator not set up; using the native Windows SITL.'
        $Native = $true
    }
}
if ($Native -and $Sim -eq 'gazebo') {
    if ($PSBoundParameters.ContainsKey('Sim')) { Write-Warning 'Gazebo needs the WSL back end; the native SITL uses the built-in physics.' }
    $Sim = 'builtin'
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
        Write-NativeLog "Starting APX Flight Manager: $exe"
        Write-NativeLog 'In Flight Manager: Connect > TCP > 127.0.0.1 : 5760 > Connect'
        Start-Process -FilePath $exe -WorkingDirectory (Split-Path $exe)
    } else {
        Write-Warning ('APX Flight Manager .exe not found. Build it with apx-flight-manager\tool\setup_windows_env.cmd -Build, ' +
                       'or pass -FlightManagerExe / set APX_FLIGHT_MANAGER_EXE.')
    }
}

$argv = @('--vehicle', $Vehicle, '--sim', $Sim) + $SimArgs
if ($Native) {
    Build-ApxNativeSitl
    exit (Invoke-ApxNativeSitl $argv)
}
if ($Headless) { $argv += '--headless' }
exit (Invoke-ApxWslSitl 'run' $argv)
