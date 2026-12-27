@echo off
rem Double-click me: turns the videos in VIDEO-IN into MJPEG videos (NAME.mjpeg + NAME.mp3, in the "videos" folder).
cd /d "%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0convert-videos.ps1" -Old
