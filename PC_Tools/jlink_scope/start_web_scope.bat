@echo off
setlocal
REM JLinkScope Web launcher (AI AUTO + browser UI). Win10 safe, no silent flash-close.
REM Usage: start_web_scope.bat [--ai-auto] [--lan] [--port 8766]
cd /d "%~dp0"
title JLinkScope Web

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
        py -3 -c "import numpy" >nul 2>&1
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
    echo [ERROR] Cannot find Python with numpy. Set PYTHON_EXE or install Python 3.12 x64.
    pause
    exit /b 1
)

echo Starting JLinkScope Web with Python: %PYEXE%
"%PYEXE%" "%~dp0web_server.py" %*
set "RC=%errorlevel%"
if not "%RC%"=="0" (
    echo.
    echo [ERROR] web_server.py exited with code %RC%.
    pause
)
exit /b %RC%

:try_one
if defined PYEXE exit /b 0
if exist "%~1" "%~1" -c "import numpy" >nul 2>&1 && set "PYEXE=%~1"
exit /b 0

:try_path_one
echo %~1 | findstr /I /C:"\WindowsApps\" >nul && exit /b 0
"%~1" -c "import numpy" >nul 2>&1 && set "PYEXE=%~1"
exit /b 0
