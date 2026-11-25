@echo off
rem Launch Isaac Sim with the EVOVA Demo extension. Pass -ChangePath to pick the Isaac Sim folder again.
powershell -NoProfile -ExecutionPolicy Bypass -STA -File "%~dp0launch_isaac.ps1" %*
if errorlevel 1 pause
