@echo off
cd /d "%~dp0"
py "scripts\09-lens-tuner.py"
if errorlevel 1 pause
