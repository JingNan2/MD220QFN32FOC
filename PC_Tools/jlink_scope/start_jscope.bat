@echo off
setlocal
REM Non-invasive J-Link oscilloscope launcher (Win10 safe, no silent flash-close).
REM Searches a real Python with tkinter + numpy + matplotlib, skipping Store stubs.
cd /d "%~dp0"
title JLinkScope

set "PYEXE="
if not "%PYTHON_EXE%"=="" if exist "%PYTHON_EXE%" set "PYEXE=%PYTHON_EXE%"

if not defined PYEXE (
    call :try_one "C:\Python312\python.exe"
    call :try_one "%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
    call :try_one "%LOCALAPPDATA%\Programs\Python\Python313\python.exe"
    call :try_one "%LOCALAPPDATA%\Programs\Python\Python311\python.exe"
)

if not defined PYEXE (
    where py >nul 2>&1
    if not errorlevel 1 (
        py -3 -c "import tkinter, numpy, matplotlib" >nul 2>&1
        if not errorlevel 1 (
            for /f "usebackq delims=" %%I in (`py -3 -c "import sys; print(sys.executable)"`) do set "PYEXE=%%I"
        )
    )
)

if not defined PYEXE (
    for /f "usebackq delims=" %%I in (`where python 2^>nul`) do (
        if not defined PYEXE call :try_path_one "%%I"
    )
)

if not defined PYEXE (
    echo ============================================================
    echo [ERROR] Cannot find Python with tkinter, numpy and matplotlib.
    echo.
    echo Note: python.exe under WindowsApps is the Microsoft Store stub.
    echo Please install official Python 3.12 x64 from python.org, or run:
    echo   python -m pip install numpy matplotlib
    echo You can also set PYTHON_EXE=C:\path\to\python.exe and retry.
    echo ============================================================
    pause
    exit /b 1
)

echo Python: %PYEXE%
"%PYEXE%" "%~dp0app.py" %*
set "RC=%errorlevel%"
if not "%RC%"=="0" (
    echo.
    echo ============================================================
    echo [ERROR] JLinkScope exited with code %RC%. See error above.
    echo ============================================================
    pause
)
exit /b %RC%

:try_one
if defined PYEXE exit /b 0
if exist "%~1" "%~1" -c "import tkinter, numpy, matplotlib" >nul 2>&1 && set "PYEXE=%~1"
exit /b 0

:try_path_one
echo %~1 | findstr /I /C:"\WindowsApps\" >nul && exit /b 0
"%~1" -c "import tkinter, numpy, matplotlib" >nul 2>&1 && set "PYEXE=%~1"
exit /b 0
