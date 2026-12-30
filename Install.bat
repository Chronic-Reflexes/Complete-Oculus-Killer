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
echo == Installing the Python parts
py -3 -m pip install --user --disable-pip-version-check -r "scripts\requirements.txt"
if errorlevel 1 (
  echo Could not install the Python parts. Check your internet connection and run this again.
  pause
  exit /b 1
)
py -3 "scripts\install.py"
pause
