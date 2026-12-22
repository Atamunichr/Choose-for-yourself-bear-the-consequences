@echo off
setlocal
cd /d "%~dp0app" || exit /b 1
set "PY=D:\Anaconda3\envs\lk\python.exe"
if exist "%PY%" goto run
set "PY=python"
python -c "import sys" >nul 2>nul && goto run
set "PY=%USERPROFILE%\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe"
if exist "%PY%" goto run
echo Python 3.10+ required.
pause
exit /b 1
:run
"%PY%" -B -X utf8 -u launcher.py --auto
if errorlevel 1 pause
