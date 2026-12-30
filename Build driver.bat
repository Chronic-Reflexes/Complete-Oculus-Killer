@echo off
cd /d "%~dp0"
tasklist | findstr /i "vrserver.exe vrmonitor.exe" >nul && (echo Close SteamVR first, then run this again. & pause & exit /b 1)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\06-build-and-register.ps1"
if errorlevel 1 (echo. & echo The build FAILED. Your old driver is still in place, so SteamVR works as before. & pause & exit /b 1)
echo.
echo Done. Start SteamVR.
pause
