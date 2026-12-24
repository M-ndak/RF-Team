@echo off
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0get_datasets.ps1" %*
pause
