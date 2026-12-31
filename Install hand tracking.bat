@echo off
cd /d "%~dp0"
set LOG=logs\hand-tracking-install.txt
echo == Installing the hand tracking parts (about 60 MB)
py -3 -c "import cv2, numpy" >nul 2>&1 || py -3 -m pip install --user --disable-pip-version-check numpy opencv-python-headless > "%LOG%" 2>&1
py -3 -m pip install --user --disable-pip-version-check onnxruntime >> "%LOG%" 2>&1
py -3 "driver\deoculus\hands\hand_service.py" --check >> "%LOG%" 2>&1
type "%LOG%"
echo.
echo Turn it on with "Open tuner.bat", Controllers page: Bare hands.
pause
