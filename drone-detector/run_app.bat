@echo off
setlocal
cd /d "%~dp0"
set "VENV=%LOCALAPPDATA%\drone-detector-venv"
if exist "%VENV%\Scripts\python.exe" goto check
echo First run: setting up Python packages, this takes a few minutes...
py -3 -m venv "%VENV%" 2>nul || python -m venv "%VENV%"
if not exist "%VENV%\Scripts\python.exe" goto nopy
:check
"%VENV%\Scripts\python.exe" -c "import numpy,scipy,h5py,PySide6.QtWidgets,pyqtgraph,serial,bleak" 2>nul && goto run
echo Installing the packages this version needs...
"%VENV%\Scripts\python.exe" -m pip install -r requirements.txt || goto fail
:run
start "" "%VENV%\Scripts\pythonw.exe" app.py %*
exit /b
:nopy
echo Python 3.10 or newer was not found. Install it from https://www.python.org/downloads/ and run this again.
pause
exit /b 1
:fail
echo Installing packages failed. Check your internet connection and run this again.
pause
exit /b 1
