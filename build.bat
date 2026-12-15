@echo off
rem Builds dist\YStageController.exe (single-file, no Python needed on the target PC).
setlocal
cd /d "%~dp0"
if not exist ".venv-build\Scripts\python.exe" (
    py -3.12 -m venv .venv-build 2>nul || python -m venv .venv-build
)
if not exist ".venv-build\Scripts\python.exe" (
    echo Python 3.12+ not found. Install it or run this in CI.
    exit /b 1
)
".venv-build\Scripts\python.exe" -m pip install -q --disable-pip-version-check -r app\requirements.txt pyinstaller
if errorlevel 1 exit /b 1
".venv-build\Scripts\python.exe" -m PyInstaller --noconfirm --clean --onefile --windowed ^
    --name YStageController --paths app app\main.py
if errorlevel 1 exit /b 1
echo.
echo Built: %~dp0dist\YStageController.exe
