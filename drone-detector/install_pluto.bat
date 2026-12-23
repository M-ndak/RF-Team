@echo off
setlocal
cd /d "%~dp0"
set "VENV=%LOCALAPPDATA%\drone-detector-venv"
if not exist "%VENV%\Scripts\python.exe" echo Start run_app.bat once first, then run this again.& pause & exit /b 1
"%VENV%\Scripts\python.exe" -m pip install -r requirements-pluto.txt || goto fail
"%VENV%\Scripts\python.exe" -c "import adi" 2>nul && goto ok
echo.
echo Python part installed, but the libiio library was not found.
echo Install the libiio 0.x Windows setup .exe from https://github.com/analogdevicesinc/libiio/releases
echo and the USB driver from https://github.com/analogdevicesinc/plutosdr-m2k-drivers-win/releases/latest
echo Then run this again to check.
pause
exit /b 1
:ok
echo Pluto software is ready. Start run_app.bat and choose Live Pluto.
pause
exit /b
:fail
echo Installing failed. Check your internet connection and run this again.
pause
exit /b 1
