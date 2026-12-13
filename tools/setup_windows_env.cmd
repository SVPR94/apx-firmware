@echo off
rem SPDX-License-Identifier: CC-BY-NC-4.0
rem Windows build environment for APX firmware. Runs setup_windows_env.ps1
rem without changing the machine's PowerShell execution policy.
rem   tools\setup_windows_env.cmd [-WithZephyr] [-WithSimulator] [-NativeSimulator] [-ToolchainOnly] [-NoPersist]
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup_windows_env.ps1" %*
exit /b %ERRORLEVEL%
