@echo off
cd /d "%~dp0"
py -3 "scripts\30-record-hands.py"
if errorlevel 1 pause
