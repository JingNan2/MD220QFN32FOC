@echo off
setlocal
cd /d "%~dp0"
title JLinkScope Python dependency setup

set "PYCMD="
where py >nul 2>&1
if not errorlevel 1 (
    py -3 -c "import sys" >nul 2>&1
    if not errorlevel 1 set "PYCMD=py -3"
)
if not defined PYCMD (
    where python >nul 2>&1
    if not errorlevel 1 (
        python -c "import sys" >nul 2>&1
        if not errorlevel 1 set "PYCMD=python"
    )
)
if not defined PYCMD (
    echo [ERROR] Python 3 was not found.
    echo Install Python 3.12 x64 from https://www.python.org/downloads/
    echo Enable "Add python.exe to PATH" during installation, then run this file again.
    pause
    exit /b 1
)

echo Using Python launcher: %PYCMD%
%PYCMD% -m pip install --upgrade pip
%PYCMD% -m pip install -r "%~dp0requirements.txt"
if errorlevel 1 (
    echo [ERROR] Dependency installation failed. Check the network and Python installation.
    pause
    exit /b 1
)

echo.
echo [OK] Python dependencies are ready.
echo Next: install Keil MDK5 and SEGGER J-Link, then run start_web_scope.bat.
pause
exit /b 0
