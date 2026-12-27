@echo off
rem Same as make.ps1, for cmd or a double-click.   make build   /   make flash COM25   /   make flash COM22 hub
cd /d "%~dp0"
if "%~1"=="" (
  echo   make build                 build everything
  echo   make flash COM25           flash everything on the P4
  echo   make flash COM22 hub       flash the S3 hub
  echo   make restore COM25         Waveshare's demo back on the P4
  pause
  exit /b
)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0make.ps1" %*
