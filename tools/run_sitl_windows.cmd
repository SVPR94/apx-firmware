@echo off
rem SPDX-License-Identifier: CC-BY-NC-4.0
rem Run APX SITL + Gazebo (in WSL2) from Windows, optionally with APX Flight Manager.
rem   tools\run_sitl_windows.cmd [-FlightManager] [-Vehicle hex_x] [-Sim gazebo|builtin] [-Headless]
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0run_sitl_windows.ps1" %*
exit /b %ERRORLEVEL%
