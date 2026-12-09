@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
    echo Missing Python environment: .venv\Scripts\python.exe
    pause
    exit /b 1
)
".venv\Scripts\python.exe" -B main.py --offline-replay
if errorlevel 1 (
    pause
    exit /b 1
)
