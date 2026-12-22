@echo off
setlocal
if exist "D:\Anaconda3\envs\lk\python.exe" (
    set "PY=D:\Anaconda3\envs\lk\python.exe"
    goto run
)
cd /d "%~dp0"

rem Prefer a working python on PATH; this PC has only the Store stub, so fall back to DSH bundled Python.
python -c "import sys" >nul 2>nul && set "PY=python"
if defined PY goto run
set "PY=%USERPROFILE%\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe"
if exist "%PY%" goto run

echo Python not found. Install Python or edit open_car.bat with its full path.
pause
exit /b 1

:run
"%PY%" -B -X utf8 -u "%~dp0start_car.py" %*
if errorlevel 1 pause
