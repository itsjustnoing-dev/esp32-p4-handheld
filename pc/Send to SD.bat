@echo off
title Send files to the SD card
if "%~1"=="" (echo Drag songs, videos or pictures onto this file: they go to the SD card in the P4 board. & pause & exit /b)
"%USERPROFILE%\.espressif\python_env\idf5.5_py3.12_env\Scripts\python.exe" "%~dp0tools\send.py" COM25 %*
pause
