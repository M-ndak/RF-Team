@echo off
setlocal
cd /d "%~dp0"
set "VENV=%LOCALAPPDATA%\drone-detector-venv"
if exist "%VENV%\Scripts\python.exe" goto check
echo First run: setting up Python packages, this takes a minute...
py -3 -m venv "%VENV%" 2>nul || python -m venv "%VENV%"
if not exist "%VENV%\Scripts\python.exe" goto nopy
:check
"%VENV%\Scripts\python.exe" -c "import numpy,scipy,h5py" 2>nul && goto run
"%VENV%\Scripts\python.exe" -m pip install -r requirements.txt || goto fail
:run
"%VENV%\Scripts\python.exe" app.py %*
pause
exit /b
:nopy
echo Python 3.10 or newer was not found. Install it from https://www.python.org/downloads/ and run this again.
pause
exit /b 1
:fail
echo Installing packages failed. Check your internet connection and run this again.
pause
exit /b 1
