@echo off
cd /d "%~dp0"
if not exist "scripts\install.py" (
  echo Unzip the whole folder first, then run this from the unzipped folder.
  pause
  exit /b 1
)
py -3 --version >nul 2>&1
if errorlevel 1 (
  echo Python 3 is needed. Get it from https://www.python.org/downloads/ and keep the "py launcher" option on.
  pause
  exit /b 1
)
py -3 "scripts\install.py" --uninstall
pause
