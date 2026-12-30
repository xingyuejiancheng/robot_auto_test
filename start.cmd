@echo off
setlocal
cd /d "%~dp0"
set PYTHONUTF8=1
where py >nul 2>&1
if %errorlevel% equ 0 (
    py -3 -m workbench --port 0
) else (
    python -m workbench --port 0
)
if errorlevel 1 pause
