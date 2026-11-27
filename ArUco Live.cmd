@echo off
setlocal
if not exist "%~dp0.venv\Scripts\pythonw.exe" (
    echo Install the Python environment first. See README.md.
    pause
    exit /b 1
)
start "" "%~dp0.venv\Scripts\pythonw.exe" -B "%~dp0host\camera_view.py"
